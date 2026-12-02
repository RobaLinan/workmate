/*-------------------------------------------
                检测节点（只发 2D 检测，不发控制指令）
 发布: /person_detection_2d (geometry_msgs/PointStamped)
       x = 检测框中心 x [px], y = 上 30% 处的目标点 y [px], z = 检测框高 [px]
 控制权归 workmate_rl 策略节点（run_gaze.py --detect 消费本话题）
-------------------------------------------*/
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <algorithm>

// ROS 2 核心库
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "cv_bridge/cv_bridge.h"
#include <ament_index_cpp/get_package_share_directory.hpp>

// RKNN 与 OpenCV
#include "yolov5.h"
#include "postprocess.h"
#include <opencv2/opencv.hpp>

using namespace std::chrono_literals;

class NpuTrackDetectorNode : public rclcpp::Node
{
public:
    NpuTrackDetectorNode() : Node("npu_tracker_node")
    {
        pub_detect_ = this->create_publisher<geometry_msgs::msg::PointStamped>("/person_detection_2d", 10);

        sub_image_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/image_raw", rclcpp::SensorDataQoS(),
            std::bind(&NpuTrackDetectorNode::image_callback, this, std::placeholders::_1));

        // 检测限频（NPU 保护）；100ms ≈ 10Hz，供上层追踪用
        this->declare_parameter<double>("detect_period_ms", 100.0);
        detect_period_ms_ = this->get_parameter("detect_period_ms").as_double();

        last_detect_time_ = this->now();

        // 加载 RKNN 模型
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

        // NPU 输入内存 (640x640 RGB888)
        model_width_ = 640;
        model_height_ = 640;
        memset(&dst_image_, 0, sizeof(image_buffer_t));
        dst_image_.width = model_width_;
        dst_image_.height = model_height_;
        dst_image_.format = IMAGE_FORMAT_RGB888;
        dst_image_.size = model_width_ * model_height_ * 3;
        dst_image_.virt_addr = (unsigned char *)malloc(dst_image_.size);

        RCLCPP_INFO(this->get_logger(), "🚀 检测节点已启动（仅发布 /person_detection_2d），监听 /image_raw ...");
    }

    ~NpuTrackDetectorNode()
    {
        free(dst_image_.virt_addr);
        deinit_post_process();
        release_yolov5_model(&rknn_app_ctx_);
    }

private:
    void image_callback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        auto now = this->now();
        if ((now - last_detect_time_).nanoseconds() < (int64_t)(detect_period_ms_ * 1000000.0)) {
            return;
        }
        last_detect_time_ = now;

        cv_bridge::CvImagePtr cv_ptr;
        try {
            cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        } catch (cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge 异常: %s", e.what());
            return;
        }

        cv::Mat img_640x480 = cv_ptr->image;
        cv::flip(img_640x480, img_640x480, 0);  // 相机倒装

        cv::Mat rgb_img, resized_img;
        cv::cvtColor(img_640x480, rgb_img, cv::COLOR_BGR2RGB);
        cv::resize(rgb_img, resized_img, cv::Size(model_width_, model_height_));
        memcpy(dst_image_.virt_addr, resized_img.data, dst_image_.size);

        object_detect_result_list od_results;
        int ret = inference_yolov5_model(&rknn_app_ctx_, &dst_image_, &od_results);
        if (ret != 0) {
            RCLCPP_WARN(this->get_logger(), "NPU 推理失败");
            return;
        }

        float scale_w = 640.0f / model_width_;
        float scale_h = 480.0f / model_height_;

        int max_area = 0;
        int target_cx = -1, target_cy = -1, box_h = 0;

        for (int i = 0; i < od_results.count; i++) {
            object_detect_result *det_result = &(od_results.results[i]);
            if (det_result->cls_id != 0) continue;  // Person

            int x1 = (int)(det_result->box.left * scale_w);
            int y1 = (int)(det_result->box.top * scale_h);
            int x2 = (int)(det_result->box.right * scale_w);
            int y2 = (int)(det_result->box.bottom * scale_h);

            int area = (x2 - x1) * (y2 - y1);
            if (area > max_area) {
                max_area = area;
                target_cx = (x1 + x2) / 2;
                target_cy = y1 + (int)((y2 - y1) * 0.30);  // 偏上：脸部/胸口
                box_h = y2 - y1;
            }
        }

        if (target_cx < 0) {
            return;  // 未检测到人：不发布，上层按超时回退
        }

        geometry_msgs::msg::PointStamped out;
        out.header.stamp = msg->header.stamp;
        out.header.frame_id = msg->header.frame_id;
        out.point.x = (double)target_cx;
        out.point.y = (double)target_cy;
        out.point.z = (double)box_h;
        pub_detect_->publish(out);
    }

    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr pub_detect_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;

    rknn_app_context_t rknn_app_ctx_;
    image_buffer_t dst_image_;
    int model_width_;
    int model_height_;

    double detect_period_ms_;
    rclcpp::Time last_detect_time_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<NpuTrackDetectorNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
