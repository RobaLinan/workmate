#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <libusb-1.0/libusb.h>
#include <vector>

class XVF3800ControlNode : public rclcpp::Node {
public:
    XVF3800ControlNode() : Node("xvf3800_control_node"), dev_handle_(nullptr), ctx_(nullptr) {
        // 1. 初始化硬件
        init_hardware();

        // 2. 声明参数
        this->declare_parameter("poll_rate_ms", 100);
        // DoA 安装偏移：0° 在 USB 接口一侧，按实际朝向旋转坐标系
        this->declare_parameter("doa_mount_offset_deg", 0.0);

        // 3. 创建发布器
        pub_doa_ = this->create_publisher<std_msgs::msg::Float32>("mic/doa_angle", 10);
        pub_vad_ = this->create_publisher<std_msgs::msg::Bool>("mic/is_speaking", 10);

        // 4. 创建订阅器（用于控制 LED）
        sub_led_color_ = this->create_subscription<std_msgs::msg::UInt32>(
            "mic/set_led_color", 10, 
            [this](const std_msgs::msg::UInt32::SharedPtr msg) { set_led_color(msg->data); });

        // 5. 启动定时器执行轮询
        mount_offset_deg_ = (float)this->get_parameter("doa_mount_offset_deg").as_double();
        int poll_ms = this->get_parameter("poll_rate_ms").as_int();
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(poll_ms), 
            std::bind(&XVF3800ControlNode::timer_callback, this));

        RCLCPP_INFO(this->get_logger(), "XVF3800 智能控制节点已上线！");
    }

    ~XVF3800ControlNode() {
        if (dev_handle_) {
            set_led_effect(0); // 退出时关灯
            libusb_release_interface(dev_handle_, 3);
	    libusb_attach_kernel_driver(dev_handle_, 3);
            libusb_close(dev_handle_);
        }
        if (ctx_) libusb_exit(ctx_);
    }

private:
    // --- 硬件操作底层 ---
    void init_hardware() {
        if (libusb_init(&ctx_) < 0) throw std::runtime_error("libusb init failed");
        dev_handle_ = libusb_open_device_with_vid_pid(ctx_, 0x2886, 0x001A);
        if (!dev_handle_) throw std::runtime_error("Device not found! Check udev rules.");
        
        if (libusb_kernel_driver_active(dev_handle_, 3) == 1) libusb_detach_kernel_driver(dev_handle_, 3);
        libusb_claim_interface(dev_handle_, 3);
        
		write_cmd(35, 19, {6, 3});
        set_led_color(0x0000FF); // 初始蓝光
        set_led_effect(1); 
		set_led_speed(1);
    }

    void write_cmd(uint16_t resid, uint16_t cmdid, const std::vector<uint8_t>& payload) {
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
    // 数据源更正（2026-12 实测确认）：
    //   DOA_VALUE (resid 20 / cmdid 18)：uint16 角度 0-359° + uint16 speech flag
    //   - 应用层"说话人方向"与固件 VAD 判定；0° 位于 USB 接口一侧
    //   - 旧的 AEC_AZIMUTH_VALUES (33/75) 是 4 个 AEC 波束方位（固定/粗量化、
    //     无语音门控）；能量命令 (33/80) 阈值 VAD 为魔数自造——均已弃用
    void timer_callback() {
        try {
            auto data = read_cmd(20, 18, 5);  // 1 字节状态 + 2+2 字节负载
            if (data.size() < 4) {
                return;
            }
            uint16_t angle_raw = (uint16_t)(data[0] | (data[1] << 8));
            uint16_t speech_flag = (uint16_t)(data[2] | (data[3] << 8));
            bool speaking = (speech_flag != 0);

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
            RCLCPP_WARN(this->get_logger(), "硬件通信抖动...");
        }
    }

    // 成员变量
    libusb_context* ctx_;
    libusb_device_handle* dev_handle_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_doa_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_vad_;
    rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr sub_led_color_;
    rclcpp::TimerBase::SharedPtr timer_;
    bool is_currently_speaking_ = false; // 当前记录的说话状态
    int silence_counter_ = 0;            // 静音计数器
    const int SILENCE_TIMEOUT = 10;      // 10 * 100ms = 1秒的防抖挂起时间
    float smoothed_angle_ = -1.0f;       // 最近一次有效 DoA
    float mount_offset_deg_ = 0.0f;      // DoA 安装偏移
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<XVF3800ControlNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
