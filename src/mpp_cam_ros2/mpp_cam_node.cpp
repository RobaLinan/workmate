#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <opencv2/opencv.hpp>
#include <thread>
#include <atomic>

namespace mpp_cam {

class MppCamNode : public rclcpp::Node {
public:
    MppCamNode() : Node("mpp_cam_node"), running_(true) {
        this->declare_parameter<std::string>("device", "/dev/video40");
        this->declare_parameter<int>("width", 1280);
        this->declare_parameter<int>("height", 720);
        this->declare_parameter<int>("fps", 30);
        this->declare_parameter<std::string>("topic", "/image_raw");

        std::string device = this->get_parameter("device").as_string();
        int width = this->get_parameter("width").as_int();
        int height = this->get_parameter("height").as_int();
        int fps = this->get_parameter("fps").as_int();
        std::string topic = this->get_parameter("topic").as_string();

        RCLCPP_INFO(this->get_logger(), "========================================");
        RCLCPP_INFO(this->get_logger(), "RK3588 工业级多线程 OpenCV 节点 (BGR直出)");
        RCLCPP_INFO(this->get_logger(), "========================================");

        // 👑 挂载 V4L2 后端
        cap_.open(device, cv::CAP_V4L2);
        if (!cap_.isOpened()) {
            RCLCPP_ERROR(this->get_logger(), "无法打开摄像头！");
            throw std::runtime_error("Camera failed");
        }

        // 强行指定 MJPG 和分辨率
        cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
        cap_.set(cv::CAP_PROP_FRAME_WIDTH, width);
        cap_.set(cv::CAP_PROP_FRAME_HEIGHT, height);
        cap_.set(cv::CAP_PROP_FPS, fps);
        
        // 👑 核心防御：将 OpenCV 的内部缓冲区强制设为 1，只要最新帧，绝不排队！
        cap_.set(cv::CAP_PROP_BUFFERSIZE, 1);

        pub_raw_ = this->create_publisher<sensor_msgs::msg::Image>(topic, 10);
        
        // 👑 废弃定时器，启动独立拉流线程！
        capture_thread_ = std::thread(&MppCamNode::capture_loop, this);
    }

    ~MppCamNode() {
        running_ = false; // 通知线程准备退出
        if (capture_thread_.joinable()) {
            capture_thread_.join(); // 等待线程安全结束
        }
        if (cap_.isOpened()) {
            cap_.release();
        }
    }

private:
    void capture_loop() {
        cv::Mat frame;
        // 独立线程里的死循环，只要 ROS 活着，就疯狂抽水
        while (rclcpp::ok() && running_) {
            cap_ >> frame; // 阻塞等待，摄像头吐一帧就瞬间拿走
            
            if (frame.empty()) {
                continue; // 遇到坏帧直接无视，绝不卡顿
            }

            // 零拷贝组装 ROS 消息
            auto msg = sensor_msgs::msg::Image();
            msg.header.stamp = this->get_clock()->now();
            msg.header.frame_id = "camera_link";
            msg.height = frame.rows;
            msg.width = frame.cols;
            msg.encoding = "bgr8"; 
            msg.is_bigendian = false;
            msg.step = frame.cols * 3;
            msg.data.assign(frame.data, frame.data + frame.total() * frame.channels());

            pub_raw_->publish(msg);
        }
    }

    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_raw_;
    cv::VideoCapture cap_;
    std::atomic<bool> running_; // 线程安全标志位
    std::thread capture_thread_; // 👑 独立拉流线程
};

} // namespace mpp_cam

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<mpp_cam::MppCamNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
