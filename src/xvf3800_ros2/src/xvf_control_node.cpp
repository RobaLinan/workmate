#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <libusb-1.0/libusb.h>
#include <chrono>
#include <cstring>
#include <vector>

class XVF3800ControlNode : public rclcpp::Node {
public:
    XVF3800ControlNode() : Node("xvf3800_control_node"), ctx_(nullptr), dev_handle_(nullptr) {
        // 1. 初始化 libusb 并尽力打开设备（失败不崩溃，定时器里重试）
        if (libusb_init(&ctx_) < 0) throw std::runtime_error("libusb init failed");
        if (!open_device()) {
            RCLCPP_WARN(this->get_logger(), "XVF3800 未就绪，等待设备出现...");
        }

        // 2. 声明参数
        this->declare_parameter("poll_rate_ms", 100);
        // DoA 安装偏移：0° 在 USB 接口一侧，按实际朝向旋转坐标系
        this->declare_parameter("doa_mount_offset_deg", 0.0);
        // VAD 能量阈值：静音恒 0，说话 1e6~1e7
        this->declare_parameter("vad_threshold", 100000.0);

        // 3. 创建发布器
        pub_doa_ = this->create_publisher<std_msgs::msg::Float32>("mic/doa_angle", 10);
        pub_vad_ = this->create_publisher<std_msgs::msg::Bool>("mic/is_speaking", 10);
        pub_energy_ = this->create_publisher<std_msgs::msg::Float32>("mic/beam_energy", 10);

        // 4. 创建订阅器（用于控制 LED）
        sub_led_color_ = this->create_subscription<std_msgs::msg::UInt32>(
            "mic/set_led_color", 10,
            [this](const std_msgs::msg::UInt32::SharedPtr msg) { set_led_color(msg->data); });

        // 5. 启动定时器执行轮询
        mount_offset_deg_ = (float)this->get_parameter("doa_mount_offset_deg").as_double();
        vad_threshold_ = (float)this->get_parameter("vad_threshold").as_double();
        int poll_ms = this->get_parameter("poll_rate_ms").as_int();
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(poll_ms),
            std::bind(&XVF3800ControlNode::timer_callback, this));

        RCLCPP_INFO(this->get_logger(), "XVF3800 智能控制节点已上线！");
    }

    ~XVF3800ControlNode() {
        close_device();
        if (ctx_) libusb_exit(ctx_);
    }

private:
    // --- 设备打开/关闭（支持 USB 重新枚举后重连）---
    bool open_device() {
        if (dev_handle_) return true;
        dev_handle_ = libusb_open_device_with_vid_pid(ctx_, 0x2886, 0x001A);
        if (!dev_handle_) return false;

        if (libusb_kernel_driver_active(dev_handle_, 3) == 1) libusb_detach_kernel_driver(dev_handle_, 3);
        if (libusb_claim_interface(dev_handle_, 3) < 0) {
            libusb_close(dev_handle_);
            dev_handle_ = nullptr;
            return false;
        }

        write_cmd(35, 19, {6, 3});
        set_led_color(0x0000FF);  // 初始蓝光
        set_led_effect(1);
        set_led_speed(1);
        is_currently_speaking_ = false;
        silence_counter_ = 0;
        disconnect_logged_ = false;
        RCLCPP_INFO(this->get_logger(), "XVF3800 已连接");
        return true;
    }

    void close_device() {
        if (!dev_handle_) return;
        set_led_effect(0);  // 退出时关灯
        libusb_release_interface(dev_handle_, 3);
        libusb_attach_kernel_driver(dev_handle_, 3);
        libusb_close(dev_handle_);
        dev_handle_ = nullptr;
    }

    // --- 硬件操作底层 ---
    void write_cmd(uint16_t resid, uint16_t cmdid, const std::vector<uint8_t>& payload) {
        if (!dev_handle_) return;
        libusb_control_transfer(dev_handle_, 0x40, 0, cmdid, resid,
                               const_cast<unsigned char*>(payload.data()), payload.size(), 100);
    }

    std::vector<uint8_t> read_cmd(uint16_t resid, uint16_t cmdid, int len) {
        std::vector<uint8_t> buf(len, 0);
        uint16_t read_cmdid = 0x80 | cmdid; // 预期的包头第二字节
        int retry = 0;

        while (retry < 10) {
            int ret = libusb_control_transfer(dev_handle_, 0xC0, 0, read_cmdid, resid, buf.data(), len, 100);

            if (ret < 0) {
                retry++;
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
                continue;
            }

            // 严格校验包：第0个字节必须是 0 (SUCCESS)
            if (buf[0] == 0) {
                return std::vector<uint8_t>(buf.begin() + 1, buf.end());
            } else if (buf[0] == 64) { // 64 是 RETRY 状态码
                retry++;
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            } else {
                break; // 其他未知错误，退出
            }
        }
        throw std::runtime_error("读取 USB 指令失败或超时");
    }

    void set_led_color(uint32_t hex) {
        std::vector<uint8_t> p = { (uint8_t)(hex & 0xFF), (uint8_t)((hex >> 8) & 0xFF),
                                   (uint8_t)((hex >> 16) & 0xFF), (uint8_t)((hex >> 24) & 0xFF) };
        write_cmd(20, 16, p);
    }

    void set_led_effect(uint8_t mode) { write_cmd(20, 12, {mode}); }
    void set_led_speed(uint8_t speed) { write_cmd(20, 15, {speed}); }

    // --- ROS 回调 ---
    // 数据源（2026-12-04 实测）：
    //   DOA_VALUE (20/18)：uint16 角度 0-359° + uint16 speech flag
    //   - 本机固件 speech flag 恒为 0（死位，说话时也不翻转）；角度静默时保持旧值
    //   - AEC_AZIMUTH_VALUES (33/75) 只是 4 个固定波束方位，与说话人方向无关
    //   - VAD 用波束能量 (33/80)：静音恒 0，说话 1e6~1e7，阈值 vad_threshold
    void timer_callback() {
        if (!dev_handle_) {
            auto now = std::chrono::steady_clock::now();
            if (now - last_reconnect_tp_ < std::chrono::seconds(1)) return;
            last_reconnect_tp_ = now;
            open_device();
            return;
        }

        try {
            // 阈值支持 ros2 param set 在线调整（调参不用重启）
            vad_threshold_ = (float)this->get_parameter("vad_threshold").as_double();

            auto data = read_cmd(20, 18, 5);  // 1 字节状态 + 2+2 字节负载
            if (data.size() < 4) {
                return;
            }
            uint16_t angle_raw = (uint16_t)(data[0] | (data[1] << 8));
            uint16_t speech_flag = (uint16_t)(data[2] | (data[3] << 8));

            auto energy_data = read_cmd(33, 80, 17);
            float energies[4];
            std::memcpy(energies, energy_data.data(), 16);
            float max_energy = 0.0f;
            for (int i = 0; i < 4; ++i) {
                if (energies[i] > max_energy) max_energy = energies[i];
            }

            bool speaking = (speech_flag != 0) || (max_energy > vad_threshold_);

            auto energy_msg = std_msgs::msg::Float32();
            energy_msg.data = max_energy;
            pub_energy_->publish(energy_msg);

            // LED：说话变绿；连续 1 秒静音回待机蓝
            if (speaking) {
                silence_counter_ = 0;
                if (!is_currently_speaking_) {
                    set_led_color(0x00FF00);
                    is_currently_speaking_ = true;
                }
            } else {
                silence_counter_++;
                if (silence_counter_ >= SILENCE_TIMEOUT && is_currently_speaking_) {
                    set_led_color(0x0000FF);
                    is_currently_speaking_ = false;
                }
            }

            // DoA：说话时更新并发布，静默时保持上一次有效值
            if (speaking) {
                float current_deg = (float)angle_raw + mount_offset_deg_;
                while (current_deg < 0.0f) current_deg += 360.0f;
                while (current_deg >= 360.0f) current_deg -= 360.0f;
                smoothed_angle_ = current_deg;
                auto doa_msg = std_msgs::msg::Float32();
                doa_msg.data = smoothed_angle_;
                pub_doa_->publish(doa_msg);
            }

            // VAD：直接发布固件判定（尾音判停交给 recorder 的 1.2s 逻辑）
            auto vad_msg = std_msgs::msg::Bool();
            vad_msg.data = speaking;
            pub_vad_->publish(vad_msg);

        } catch (...) {
            // USB 设备重新枚举后旧句柄会一直失败：丢弃句柄，等定时器重连
            if (!disconnect_logged_) {
                RCLCPP_WARN(this->get_logger(), "USB 通信中断（设备可能重新枚举），等待重连...");
                disconnect_logged_ = true;
            }
            close_device();
        }
    }

    // 成员变量
    libusb_context* ctx_;
    libusb_device_handle* dev_handle_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_doa_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_vad_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_energy_;
    rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr sub_led_color_;
    rclcpp::TimerBase::SharedPtr timer_;
    bool is_currently_speaking_ = false; // 当前记录的说话状态
    int silence_counter_ = 0;            // 静音计数器
    const int SILENCE_TIMEOUT = 10;      // 10 * 100ms = 1秒的防抖挂起时间
    float smoothed_angle_ = -1.0f;       // 最近一次有效 DoA
    float mount_offset_deg_ = 0.0f;      // DoA 安装偏移
    float vad_threshold_ = 100000.0f;    // VAD 波束能量阈值
    bool disconnect_logged_ = false;
    std::chrono::steady_clock::time_point last_reconnect_tp_{};
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<XVF3800ControlNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
