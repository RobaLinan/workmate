/*-------------------------------------------
               人脸检测节点（YuNet，CPU）
 与 npu_tracker_node 输出同一话题/格式，二选一运行：
 - npu_tracker_node      YOLOv5s RKNN（人/猫等 COCO 类，NPU）
 - face_detector_node    YuNet 人脸检测（CPU，OpenCV 4.5.4 FaceDetectorYN）

 发布: /person_detection_2d (geometry_msgs/PointStamped)
       x = 人脸框中心 x [px], y = 人脸框中心 y [px], z = 人脸框宽 [px]
       （z 供上层做框宽估深度；脸宽≈0.15m，常数性好）
-------------------------------------------*/
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "cv_bridge/cv_bridge.h"
#include <ament_index_cpp/get_package_share_directory.hpp>

#include <opencv2/opencv.hpp>
#include <opencv2/objdetect/face.hpp>

class FaceDetectorNode : public rclcpp::Node
{
public:
    FaceDetectorNode() : Node("face_detector_node")
    {
        pub_detect_ = this->create_publisher<geometry_msgs::msg::PointStamped>("/person_detection_2d", 10);

        sub_image_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/image_raw", rclcpp::SensorDataQoS(),
            std::bind(&FaceDetectorNode::image_callback, this, std::placeholders::_1));

        // CPU 保护：YuNet(OpenCV dnn) 在 RK3588 上较吃 CPU，默认 5Hz
        this->declare_parameter<double>("detect_period_ms", 200.0);
        detect_period_ms_ = this->get_parameter("detect_period_ms").as_double();
        this->declare_parameter<double>("score_threshold", 0.6);
        score_threshold_ = this->get_parameter("score_threshold").as_double();
        this->declare_parameter<double>("nms_threshold", 0.3);
        nms_threshold_ = this->get_parameter("nms_threshold").as_double();
        this->declare_parameter<bool>("show_image", false);
        show_image_ = this->get_parameter("show_image").as_bool();
        // detect_period_ms 支持运行时 ros2 param set，无需重启
        param_cb_handle_ = this->add_on_set_parameters_callback(
            std::bind(&FaceDetectorNode::on_param, this, std::placeholders::_1));

        // 限制 OpenCV 线程池：5Hz 推理用 2 线程足够，避免 dnn 默认吃满多核
        cv::setNumThreads(2);

        std::string model_path = ament_index_cpp::get_package_share_directory("npu_tracker_node") +
                                 "/model/face_detection_yunet_2022mar.onnx";
        detector_ = cv::FaceDetectorYN::create(
            model_path, "", cv::Size(320, 320), (float)score_threshold_, (float)nms_threshold_, 5000);
        if (!detector_) {
            RCLCPP_ERROR(this->get_logger(), "YuNet 模型加载失败: %s", model_path.c_str());
            exit(-1);
        }

        last_detect_time_ = this->now();
        RCLCPP_INFO(this->get_logger(), "🚀 人脸检测节点已启动（YuNet CPU），监听 /image_raw ...");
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

        cv::Mat img = cv_ptr->image;
        cv::flip(img, img, 0);  // 相机倒装

        // 固定输入尺寸模型：每帧告知实际图像尺寸，detect() 内部缩放并把坐标映射回原图
        detector_->setInputSize(cv::Size(img.cols, img.rows));
        cv::Mat faces;
        detector_->detect(img, faces);

        int best = -1;
        float best_area = 0.0f, bx = 0, by = 0, bw = 0, bh = 0, best_score = 0.0f;
        for (int i = 0; i < faces.rows; i++) {
            const float* f = faces.ptr<float>(i);
            float w = f[2], h = f[3], score = f[14];
            float area = w * h;
            if (area > best_area) {
                best = i;
                best_area = area;
                bx = f[0];
                by = f[1];
                bw = w;
                bh = h;
                best_score = score;
            }
        }

        if (show_image_) {
            draw_and_show(img, best >= 0, bx, by, bw, bh, best_score);
        }

        if (best < 0) {
            return;  // 未检测到人脸：不发布，上层按超时驻留
        }

        geometry_msgs::msg::PointStamped out;
        out.header.stamp = msg->header.stamp;
        out.header.frame_id = msg->header.frame_id;
        out.point.x = (double)(bx + bw / 2.0f);
        out.point.y = (double)(by + bh / 2.0f);
        out.point.z = (double)bw;  // 脸宽像素，供上层估深度
        pub_detect_->publish(out);
    }

    void draw_and_show(const cv::Mat& img, bool found, float x, float y, float w, float h, float score)
    {
        static bool window_init = false;
        if (!window_init) {
            cv::namedWindow("Face Detector (YuNet)", cv::WINDOW_NORMAL);
            cv::resizeWindow("Face Detector (YuNet)", 480, 480);
            window_init = true;
        }
        cv::Mat vis;
        cv::resize(img, vis, cv::Size(480, 480));
        cv::line(vis, cv::Point(240, 0), cv::Point(240, 480), cv::Scalar(80, 80, 80), 1);
        cv::line(vis, cv::Point(0, 240), cv::Point(480, 240), cv::Scalar(80, 80, 80), 1);
        if (found) {
            float sx = 480.0f / img.cols, sy = 480.0f / img.rows;
            cv::Rect r((int)(x * sx), (int)(y * sy), (int)(w * sx), (int)(h * sy));
            cv::rectangle(vis, r, cv::Scalar(0, 255, 0), 2);
            cv::circle(vis, cv::Point(r.x + r.width / 2, r.y + r.height / 2), 5, cv::Scalar(0, 0, 255), -1);
            // 圆形屏可见区是以 (240,240) 为心、半径 240 的内切圆：文字放在圆内上方
            cv::putText(vis, cv::format("w=%.0f s=%.2f", w, score), cv::Point(130, 60),
                        cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 255, 255), 2);
        } else {
            cv::putText(vis, "NO FACE", cv::Point(160, 250), cv::FONT_HERSHEY_SIMPLEX, 1.0,
                        cv::Scalar(0, 0, 255), 2);
        }
        cv::imshow("Face Detector (YuNet)", vis);
        cv::waitKey(1);
    }

    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr pub_detect_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;
    cv::Ptr<cv::FaceDetectorYN> detector_;
    int model_w_ = 640;
    int model_h_ = 480;
    double detect_period_ms_;
    double score_threshold_;
    double nms_threshold_;
    bool show_image_;
    rclcpp::Time last_detect_time_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<FaceDetectorNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
