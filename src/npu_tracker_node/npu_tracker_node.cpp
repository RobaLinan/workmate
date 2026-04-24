/*-------------------------------------------
                Includes
-------------------------------------------*/
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <algorithm>

// ROS 2 核心库
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/float32.hpp"
#include "cv_bridge/cv_bridge.h"
#include <ament_index_cpp/get_package_share_directory.hpp>

// RKNN 与 OpenCV
#include "yolov5.h"
#include "postprocess.h"
#include <opencv2/opencv.hpp>

using namespace std::chrono_literals;

class NpuTrackerNode : public rclcpp::Node
{
public:
    NpuTrackerNode() : Node("npu_tracker_node")
    {
        // 1. 初始化发布者
        pub_yaw_ = this->create_publisher<std_msgs::msg::Float32>("/cmd/joint1", 10);
        pub_alt_ = this->create_publisher<std_msgs::msg::Float32>("/target_altitude", 10);

        // 2. 初始化订阅者 (订阅你的 USB 摄像头节点)
        sub_image_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/image_raw", 10, 
            std::bind(&NpuTrackerNode::image_callback, this, std::placeholders::_1));

		this->declare_parameter<double>("Kp_yaw", 0.0008);
        this->declare_parameter<double>("Kp_alt", 0.0001);

        Kp_yaw_ = this->get_parameter("Kp_yaw").as_double();
        Kp_alt_ = this->get_parameter("Kp_alt").as_double();

        // 注册参数变动监听器
        param_callback_handle_ = this->add_on_set_parameters_callback(
            std::bind(&NpuTrackerNode::param_callback, this, std::placeholders::_1));

        // 3. 初始化控制状态
        current_yaw_ = 0.0;
        current_alt_ = 0.10; // 高度限制 0~0.19，默认停在中间
        last_cmd_time_ = this->now();

        // 4. 加载 RKNN 模型
        std::string pkg_share_dir = ament_index_cpp::get_package_share_directory("npu_tracker_node");
        std::string model_path_str = pkg_share_dir + "/yolov5s_relu.rknn";
        
        memset(&rknn_app_ctx_, 0, sizeof(rknn_app_context_t));
        init_post_process();

		RCLCPP_INFO(this->get_logger(), "model path = %s", model_path_str.c_str());
        int ret = init_yolov5_model(model_path_str.c_str(), &rknn_app_ctx_);
        if (ret != 0) {
            RCLCPP_ERROR(this->get_logger(), "初始化 RKNN 模型失败! ret=%d", ret);
            exit(-1);
        }

        // 5. 分配 NPU 输入内存 (严格 640x640 RGB888)
        model_width_ = 640;
        model_height_ = 640;
        memset(&dst_image_, 0, sizeof(image_buffer_t));
        dst_image_.width = model_width_;
        dst_image_.height = model_height_;
        dst_image_.format = IMAGE_FORMAT_RGB888;
        dst_image_.size = model_width_ * model_height_ * 3;
        dst_image_.virt_addr = (unsigned char *)malloc(dst_image_.size);

        RCLCPP_INFO(this->get_logger(), "🚀 RKNN 视觉追踪大脑已启动！监听 /image_raw 中...");
    }

    ~NpuTrackerNode()
    {
        free(dst_image_.virt_addr);
        deinit_post_process();
        release_yolov5_model(&rknn_app_ctx_);
    }

private:
    void image_callback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        // --- 1. 获取图像并转换为 OpenCV 格式 (BGR) ---
        cv_bridge::CvImagePtr cv_ptr;
        try {
            cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        } catch (cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge 异常: %s", e.what());
            return;
        }

        cv::Mat img_640x480 = cv_ptr->image;
		cv::flip(img_640x480, img_640x480, 0);
		cv::Mat img_480x480;

        // --- 2. 图像预处理 (BGR -> RGB, 640x480 -> 640x640) ---
        cv::Mat rgb_img, resized_img;
        cv::cvtColor(img_640x480, rgb_img, cv::COLOR_BGR2RGB);
        cv::resize(rgb_img, resized_img, cv::Size(model_width_, model_height_));

        // 拷贝给 NPU 内存
        memcpy(dst_image_.virt_addr, resized_img.data, dst_image_.size);

        // --- 3. NPU 零拷贝推理 ---
        object_detect_result_list od_results;
        int ret = inference_yolov5_model(&rknn_app_ctx_, &dst_image_, &od_results);
        if (ret != 0) {
            RCLCPP_WARN(this->get_logger(), "NPU 推理失败");
            return;
        }

        // --- 4. 坐标映射与追踪逻辑 ---
        int target_cx = -1;
        int target_cy = -1;
        
        // 缩放比例 (640x480 画面 / 640x640 模型)
        float scale_w = 640.0f / model_width_;
        float scale_h = 480.0f / model_height_;

        for (int i = 0; i < od_results.count; i++) {
            object_detect_result *det_result = &(od_results.results[i]);
            
            // cls_id == 0 代表 "person"
            // cls_id == 41 代表 "cup"
            if (det_result->cls_id == 41) {
                int x1 = (int)(det_result->box.left * scale_w);
                int y1 = (int)(det_result->box.top * scale_h);
                int x2 = (int)(det_result->box.right * scale_w);
                int y2 = (int)(det_result->box.bottom * scale_h);

                target_cx = (x1 + x2) / 2;
                target_cy = (y1 + y2) / 2;

                // 可视化画框
                cv::rectangle(img_640x480, cv::Point(x1, y1), cv::Point(x2, y2), cv::Scalar(0, 255, 0), 2);
                cv::circle(img_640x480, cv::Point(target_cx, target_cy), 5, cv::Scalar(0, 0, 255), -1);
                break; // 只看第一个人
            }
        }

        // --- 5. 闭环控制 (发给 /cmd/joint1 和 /target_altitude) ---
        auto now = this->now();
        // 限制发送频率：至少间隔 1000ms 发送一次 (1Hz 控制)
        if (target_cx != -1 && (now - last_cmd_time_).seconds() > 2) {
            
            // 画面 640x480 的中心点是 (320, 240)
            double error_x = target_cx - 320.0;
            double error_y = 240.0 - target_cy; 

            // 死区过滤：偏离中心大于 30 像素才动作
            if (abs(error_x) > 30 || abs(error_y) > 30) {
                
                // 累加误差
                current_yaw_ += error_x * Kp_yaw_;  // 方向不对就改正负号
                current_alt_ += error_y * Kp_alt_;  // 方向不对就改正负号

                // 极限保护
                current_yaw_ = std::max(std::min(current_yaw_, 1.57), -1.57);
                current_alt_ = std::max(std::min(current_alt_, 0.19), 0.0);

                // 发送偏航指令
                std_msgs::msg::Float32 yaw_msg;
                yaw_msg.data = current_yaw_;
                pub_yaw_->publish(yaw_msg);

                // 发送高度指令
                std_msgs::msg::Float32 alt_msg;
                alt_msg.data = current_alt_;
                pub_alt_->publish(alt_msg);

                last_cmd_time_ = now;
                // RCLCPP_INFO(this->get_logger(), "Yaw: %.2f, Alt: %.3f", current_yaw_, current_alt_);
            }
        }

        // 显示画面
		cv::resize(img_640x480, img_480x480, cv::Size(480, 480));
        cv::imshow("NPU Vision Tracker", img_480x480);
        cv::waitKey(1);
    }

    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_yaw_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_alt_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;

    rknn_app_context_t rknn_app_ctx_;
    image_buffer_t dst_image_;
    int model_width_;
    int model_height_;

    double current_yaw_;
    double current_alt_;
    rclcpp::Time last_cmd_time_;

	double Kp_yaw_;
    double Kp_alt_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;

    // 👑 新增：动态参数监听回调函数
    rcl_interfaces::msg::SetParametersResult param_callback(const std::vector<rclcpp::Parameter> &parameters)
    {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        result.reason = "success";

        for (const auto &param : parameters) {
            if (param.get_name() == "Kp_yaw") {
                Kp_yaw_ = param.as_double();
                RCLCPP_INFO(this->get_logger(), "✅ Kp_yaw 实时更新为: %.6f", Kp_yaw_);
            } else if (param.get_name() == "Kp_alt") {
                Kp_alt_ = param.as_double();
                RCLCPP_INFO(this->get_logger(), "✅ Kp_alt 实时更新为: %.6f", Kp_alt_);
            }
        }
        return result;
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<NpuTrackerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
