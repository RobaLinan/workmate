/*-------------------------------------------
                检测节点（只发 2D 检测，不发控制指令）
 发布: output_topic (geometry_msgs/PointStamped，默认 /cat_detection_2d)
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
        // 目标类别与输出话题可配：默认找猫(COCO 15)，发 /cat_detection_2d；
        // 找人体时 -p target_class_id:=0 -p output_topic:=/person_detection_2d
        this->declare_parameter<double>("target_class_id", 15.0);  // COCO: 15=cat, 0=person
        target_class_id_ = (int)this->get_parameter("target_class_id").as_double();
        this->declare_parameter<std::string>("output_topic", "/cat_detection_2d");
        output_topic_ = this->get_parameter("output_topic").as_string();

        pub_detect_ = this->create_publisher<geometry_msgs::msg::PointStamped>(output_topic_, 10);

        sub_image_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/image_raw", rclcpp::SensorDataQoS(),
            std::bind(&NpuTrackDetectorNode::image_callback, this, std::placeholders::_1));

        // 检测限频（NPU/CPU 保护）；默认 5Hz；支持 ros2 param set 运行时调整
        this->declare_parameter<double>("detect_period_ms", 200.0);
        detect_period_ms_ = this->get_parameter("detect_period_ms").as_double();
        param_cb_handle_ = this->add_on_set_parameters_callback(
            std::bind(&NpuTrackDetectorNode::on_param, this, std::placeholders::_1));
        // 调试显示开关：true 时在本地 X（HDMI）弹出检测画面
        this->declare_parameter<bool>("show_image", false);
        show_image_ = this->get_parameter("show_image").as_bool();
        // 检测框内取点比例：0=框顶(额头)，1=框底。人贴近时框被裁切、头部占满
        // 上半幅，0.30 会落在额头；0.40 更接近脸/胸口
        this->declare_parameter<double>("target_point_ratio", 0.40);
        target_point_ratio_ = this->get_parameter("target_point_ratio").as_double();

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

        RCLCPP_INFO(this->get_logger(), "🚀 检测节点已启动：class=%d topic=%s，监听 /image_raw ...",
                    target_class_id_, output_topic_.c_str());
    }

    ~NpuTrackDetectorNode()
    {
        free(dst_image_.virt_addr);
        deinit_post_process();
        release_yolov5_model(&rknn_app_ctx_);
    }

private:
    rcl_interfaces::msg::SetParametersResult on_param(const std::vector<rclcpp::Parameter>& params)
    {
        rcl_interfaces::msg::SetParametersResult res;
        res.successful = true;
        for (const auto& p : params) {
            if (p.get_name() == "detect_period_ms") {
                detect_period_ms_ = p.as_double();
                RCLCPP_INFO(this->get_logger(), "detect_period_ms -> %.0f", detect_period_ms_);
            }
        }
        return res;
    }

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
        int target_cx = -1, target_cy = -1, box_h = 0, box_w = 0;
        int best_x1 = -1, best_y1 = -1, best_x2 = -1, best_y2 = -1;

        for (int i = 0; i < od_results.count; i++) {
            object_detect_result *det_result = &(od_results.results[i]);
            if (det_result->cls_id != target_class_id_) continue;  // 目标类别（默认 15=cat）

            int x1 = (int)(det_result->box.left * scale_w);
            int y1 = (int)(det_result->box.top * scale_h);
            int x2 = (int)(det_result->box.right * scale_w);
            int y2 = (int)(det_result->box.bottom * scale_h);

            int area = (x2 - x1) * (y2 - y1);
            if (area > max_area) {
                max_area = area;
                target_cx = (x1 + x2) / 2;
                target_cy = y1 + (int)((y2 - y1) * target_point_ratio_);
                box_h = y2 - y1;
                box_w = x2 - x1;
                best_x1 = x1;
                best_y1 = y1;
                best_x2 = x2;
                best_y2 = y2;
            }
        }

        if (target_cx < 0) {
            if (show_image_) {
                draw_and_show(img_640x480, -1, -1, -1, -1, -1, -1, -1);
            }
            return;  // 未检测到人：不发布，上层按超时回退
        }

        if (show_image_) {
            draw_and_show(img_640x480, best_x1, best_y1, best_x2, best_y2, target_cx, target_cy, box_h);
        }

        geometry_msgs::msg::PointStamped out;
        out.header.stamp = msg->header.stamp;
        out.header.frame_id = msg->header.frame_id;
        out.point.x = (double)target_cx;
        out.point.y = (double)target_cy;
        out.point.z = (double)box_w;
        pub_detect_->publish(out);
    }

    // 调试显示：640x480 → 480x480；灰十字=画面中心（死区参考）；绿框=检测框；红点=目标点
    void draw_and_show(const cv::Mat &img, int x1, int y1, int x2, int y2, int u, int v, int h)
    {
        static bool window_init = false;
        if (!window_init) {
            cv::namedWindow("NPU Vision Tracker", cv::WINDOW_NORMAL);
            cv::resizeWindow("NPU Vision Tracker", 480, 480);
            window_init = true;
        }
        cv::resize(img, vis_buf_, cv::Size(480, 480));
        cv::line(vis_buf_, cv::Point(240, 0), cv::Point(240, 480), cv::Scalar(80, 80, 80), 1);
        cv::line(vis_buf_, cv::Point(0, 240), cv::Point(480, 240), cv::Scalar(80, 80, 80), 1);
        if (x1 >= 0) {
            cv::Rect r(x1 * 480 / 640, y1, (x2 - x1) * 480 / 640, y2 - y1);
            cv::rectangle(vis_buf_, r, cv::Scalar(0, 255, 0), 2);
        }
        if (u >= 0) {
            cv::circle(vis_buf_, cv::Point(u * 480 / 640, v), 5, cv::Scalar(0, 0, 255), -1);
            cv::putText(vis_buf_, cv::format("u=%d v=%d h=%d", u, v, h), cv::Point(8, 24),
                        cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 255), 2);
        } else {
            cv::putText(vis_buf_, "NO PERSON", cv::Point(150, 250), cv::FONT_HERSHEY_SIMPLEX, 1.0,
                        cv::Scalar(0, 0, 255), 2);
        }
        cv::imshow("NPU Vision Tracker", vis_buf_);
        cv::waitKey(1);
    }

    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr pub_detect_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;

    rknn_app_context_t rknn_app_ctx_;
    image_buffer_t dst_image_;
    int model_width_;
    int model_height_;

    double detect_period_ms_;
    rclcpp::Time last_detect_time_;
    bool show_image_;
    double target_point_ratio_;
    int target_class_id_;
    std::string output_topic_;
    cv::Mat vis_buf_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<NpuTrackDetectorNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
