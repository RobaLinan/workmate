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
#include "std_msgs/msg/bool.hpp"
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
		
        pub_movetime_ = this->create_publisher<std_msgs::msg::Float32>("/cmd/movetime", 10);
        pub_yaw_ = this->create_publisher<std_msgs::msg::Float32>("/cmd/joint1", 10);
        pub_alt_ = this->create_publisher<std_msgs::msg::Float32>("/target_altitude", 10);

        // 2. 初始化订阅者 (订阅你的 USB 摄像头节点)
        sub_image_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/image_raw", rclcpp::SensorDataQoS(), 
            std::bind(&NpuTrackerNode::image_callback, this, std::placeholders::_1));

		sub_start_track_ = this->create_subscription<std_msgs::msg::Bool>(
				"/robot/is_tracking_person",
				10,
				std::bind(&NpuTrackerNode::cmd_callback, this, std::placeholders::_1)
				);

		this->declare_parameter<double>("Kp_yaw", 0.004);
        this->declare_parameter<double>("Kp_alt", 0.0005);
		//this->declare_parameter<double>("Kd_yaw", 0.00005);
        //this->declare_parameter<double>("Kd_alt", 0.00001);
        this->declare_parameter<double>("Move_time", 30.0);

        Kp_yaw_ = this->get_parameter("Kp_yaw").as_double();
        Kp_alt_ = this->get_parameter("Kp_alt").as_double();
		//Kd_yaw_ = this->get_parameter("Kd_yaw").as_double();
        //Kd_alt_ = this->get_parameter("Kd_alt").as_double();
        Move_time_ = this->get_parameter("Move_time").as_double();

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
	void cmd_callback(const std_msgs::msg::Bool::SharedPtr msg)
	{
		start_tracking_ = msg->data;
		if (!start_tracking_)
		{
			std_msgs::msg::Float32 yaw_msg;
			yaw_msg.data = 0.0;
			pub_yaw_->publish(yaw_msg);

			std_msgs::msg::Float32 alt_msg;
			alt_msg.data = 0.0;
			pub_alt_->publish(alt_msg);
		}
	}

	void image_callback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
		if (!start_tracking_)
			return;

        auto now = this->now();

        // 1. 限制处理频率 (保护 NPU，时间没到直接丢弃历史排队图像)
        // if ((now - last_cmd_time_).nanoseconds() < Move_time_ * 1000000) {
        if ((now - last_cmd_time_).nanoseconds() < 1000 * 1000000) {
            return;
        }

        // 2. 计算真实的两帧处理时间差 (dt)
        double dt = (now - last_cmd_time_).seconds();
        if (dt <= 0.0) dt = 0.001; // 防止除以 0 的极小概率事件

        // 🌟 无论是否在死区，无论是否找到人，只要处理了这帧图像，就必须更新时间戳！
        last_cmd_time_ = now;

        // --- 3. 获取图像并转换为 OpenCV 格式 (BGR) ---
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

        // --- 4. 图像预处理 (BGR -> RGB, 640x480 -> 640x640) ---
        cv::Mat rgb_img, resized_img;
        cv::cvtColor(img_640x480, rgb_img, cv::COLOR_BGR2RGB);
        cv::resize(rgb_img, resized_img, cv::Size(model_width_, model_height_));

        memcpy(dst_image_.virt_addr, resized_img.data, dst_image_.size);

        // --- 5. NPU 零拷贝推理 ---
        object_detect_result_list od_results;
        int ret = inference_yolov5_model(&rknn_app_ctx_, &dst_image_, &od_results);
        if (ret != 0) {
            RCLCPP_WARN(this->get_logger(), "NPU 推理失败");
            return;
        }

        // --- 6. 坐标映射与追踪逻辑 ---
        int target_cx = -1;
        int target_cy = -1;

        float scale_w = 640.0f / model_width_;
        float scale_h = 480.0f / model_height_;

        int max_area = 0;
        int best_x1 = 0, best_y1 = 0, best_x2 = 0, best_y2 = 0;

        for (int i = 0; i < od_results.count; i++) {
            object_detect_result *det_result = &(od_results.results[i]);

            if (det_result->cls_id == 0) { // Person
                int x1 = (int)(det_result->box.left * scale_w);
                int y1 = (int)(det_result->box.top * scale_h);
                int x2 = (int)(det_result->box.right * scale_w);
                int y2 = (int)(det_result->box.bottom * scale_h);

                int area = (x2 - x1) * (y2 - y1);

                if (area > max_area) {
                    max_area = area;
                    best_x1 = x1;
                    best_y1 = y1;
                    best_x2 = x2;
                    best_y2 = y2;

                    target_cx = (x1 + x2) / 2;
					target_cy = y1 + (int)((y2 - y1) * 0.30);
                }
            }
        }
		if (target_cx != -1) {
            cv::rectangle(img_640x480, cv::Point(best_x1, best_y1), cv::Point(best_x2, best_y2), cv::Scalar(0, 255, 0), 2);
            cv::circle(img_640x480, cv::Point(target_cx, target_cy), 5, cv::Scalar(0, 0, 255), -1);
        } else {
            // 🌟 没找到人时，打断 D 项计算的链条
            is_tracking_ = false;
            goto SHOW_IMAGE;
        }

        // --- 7. 闭环控制 ---
        {
            double error_x = target_cx - 320.0;
            double error_y = 240.0 - target_cy;

            double d_error_x = 0.0;
            double d_error_y = 0.0;

			/*
            // 🌟 只有连续两帧都看到目标，才计算微分（防止第一帧或刚出死区时的闪现爆炸）
            if (is_tracking_) {
                d_error_x = (error_x - last_error_x_) / dt;
                d_error_y = (error_y - last_error_y_) / dt;
            }

            // 🌟 核心修复：无论是否在死区，永远记录真实的上一帧误差！
            last_error_x_ = error_x;
            last_error_y_ = error_y;
			*/

            is_tracking_ = true;

            // 🌟 死区解耦：分别判断 Yaw 和 Alt 是否越界，不再一刀切
            bool move_yaw = abs(error_x) > 30;
            bool move_alt = abs(error_y) > 10;

            if (move_yaw || move_alt) {

                if (move_yaw) {
                    double delta_yaw = (error_x * Kp_yaw_) + (d_error_x * Kd_yaw_);
                    current_yaw_ += delta_yaw;
                    current_yaw_ = std::max(std::min(current_yaw_, 1.57), -1.57);
                }

                if (move_alt) {
                    double delta_alt = (error_y * Kp_alt_) + (d_error_y * Kd_alt_);
                    current_alt_ += delta_alt;
					//current_alt_ -= 0.03;
                    current_alt_ = std::max(std::min(current_alt_, 0.19), 0.0);
                }

                std_msgs::msg::Float32 move_time;
                move_time.data = Move_time_;
                pub_movetime_->publish(move_time);

                std_msgs::msg::Float32 yaw_msg;
                yaw_msg.data = current_yaw_;
                pub_yaw_->publish(yaw_msg);

                std_msgs::msg::Float32 alt_msg;
                alt_msg.data = current_alt_;
                pub_alt_->publish(alt_msg);
            }
        }


SHOW_IMAGE:
		/*
        // 显示画面：现在变量作用域正确了，随时可以解除注释
        cv::resize(img_640x480, img_480x480, cv::Size(480, 480));
        cv::imshow("NPU Vision Tracker", img_480x480);
        cv::waitKey(1);
		*/
        return;
    }

    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_yaw_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_alt_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_movetime_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;
	rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_start_track_;

	//开始跟踪开关
	bool start_tracking_ = false;

    rknn_app_context_t rknn_app_ctx_;
    image_buffer_t dst_image_;
    int model_width_;
    int model_height_;

    double current_yaw_;
    double current_alt_;
    rclcpp::Time last_cmd_time_;

	double Kp_yaw_;
    double Kp_alt_;
	double Move_time_;
	double Kd_yaw_;
    double Kd_alt_;

    // 用于记录上一次的误差，计算微分 (D项)
    double last_error_x_ = 0.0;
    double last_error_y_ = 0.0;

	bool is_tracking_ = false;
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
            } else if (param.get_name() == "Move_time") {
                Move_time_ = param.as_double();
                RCLCPP_INFO(this->get_logger(), "✅ Move_time 实时更新为: %.6f", Move_time_);
			/*
			} else if (param.get_name() == "Kd_yaw") {
                Kd_yaw_ = param.as_double();
                RCLCPP_INFO(this->get_logger(), "✅ Kd_yaw 实时更新为: %.6f", Kd_yaw_);
            } else if (param.get_name() == "Kd_alt") {
                Kd_alt_ = param.as_double();
                RCLCPP_INFO(this->get_logger(), "✅ Kd_alt 实时更新为: %.6f", Kd_alt_);
			*/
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
