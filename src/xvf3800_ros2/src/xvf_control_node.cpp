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
        this->declare_parameter("vad_threshold", 100000.0);
        this->declare_parameter("poll_rate_ms", 100);

        // 3. 创建发布器
        pub_doa_ = this->create_publisher<std_msgs::msg::Float32>("mic/doa_angle", 10);
        pub_vad_ = this->create_publisher<std_msgs::msg::Bool>("mic/is_speaking", 10);

        // 4. 创建订阅器（用于控制 LED）
        sub_led_color_ = this->create_subscription<std_msgs::msg::UInt32>(
            "mic/set_led_color", 10, 
            [this](const std_msgs::msg::UInt32::SharedPtr msg) { set_led_color(msg->data); });

        // 5. 启动定时器执行轮询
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
    void timer_callback() {
        try {
            // 读取能量
            auto energy_data = read_cmd(33, 80, 17);
            float energies[4];
            std::memcpy(energies, energy_data.data(), 16);

            float max_e = 0;
            for(int i=0; i<4; ++i) if(energies[i] > max_e) max_e = energies[i];

            // 判断这一瞬间是否大于阈值
            bool speaking_instant = (max_e > this->get_parameter("vad_threshold").as_double());

            // 发布 VAD 原始状态给 ROS
            auto vad_msg = std_msgs::msg::Bool();
            vad_msg.data = speaking_instant;
            pub_vad_->publish(vad_msg);

            if (speaking_instant) {
                // 只要一有声音，立刻重置静音计数器
                silence_counter_ = 0;

                // 【单次触发逻辑】如果之前是安静的，现在变成说话了
                if (!is_currently_speaking_) {
                    set_led_color(0x00FF00); // 变绿
                    is_currently_speaking_ = true;
                }

                // 读取 DoA (读取角度不需要做防抖，只要有声音就读)
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
                auto doa_data = read_cmd(33, 75, 17);
                float azimuths[4];
                std::memcpy(azimuths, doa_data.data(), 16);

		// 获取最新计算的角度，并规范化到 0~360
                float current_deg = azimuths[3] * (180.0f / 3.14159265f);
                if (current_deg < 0) current_deg += 360.0f;
		if (current_deg == 0.0f && smoothed_angle_ != -1.0f) {
                    current_deg = smoothed_angle_;
                }

		if (smoothed_angle_ < 0) {
                    smoothed_angle_ = current_deg; // 第一次直接赋值
                } else {
                    // 处理 359度 和 1度 这种越过 0度 边界的跳变
                    float diff = current_deg - smoothed_angle_;
                    if (diff > 180.0f) {
                        current_deg -= 360.0f; // 比如当前是359，上一次是1，把当前当成-1来算
                    } else if (diff < -180.0f) {
                        current_deg += 360.0f; // 比如当前是1，上一次是359，把当前当成361来算
                    }

                    // EMA 滤波公式
                    smoothed_angle_ = (FILTER_ALPHA * current_deg) + ((1.0f - FILTER_ALPHA) * smoothed_angle_);

                    // 算完后再规范化回 0~360
                    if (smoothed_angle_ < 0) smoothed_angle_ += 360.0f;
                    if (smoothed_angle_ >= 360.0f) smoothed_angle_ -= 360.0f;
                }

                auto doa_msg = std_msgs::msg::Float32();
                doa_msg.data = smoothed_angle_;
                pub_doa_->publish(doa_msg);

            } else {
                // 这一瞬间没声音，累加静音计数器
                silence_counter_++;

                // 【防抖逻辑】只有当连续 1 秒 (SILENCE_TIMEOUT) 都没声音，且当前灯还是绿色时
                if (silence_counter_ >= SILENCE_TIMEOUT && is_currently_speaking_) {
                    set_led_color(0x0000FF); // 切回待机蓝光
                    is_currently_speaking_ = false;
                }
            }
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
    float smoothed_angle_ = -1.0f;       // 记录平滑后的角度，-1表示未初始化
    const float FILTER_ALPHA = 0.2f;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<XVF3800ControlNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
