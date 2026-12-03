/*-------------------------------------------
               人脸检测节点（RetinaFace，NPU）
 与 face_detector_node（YuNet/CPU）输出同一话题/格式，二选一：
 - face_detector_node   YuNet CPU（OpenCV dnn）
 - face_retina_node     RetinaFace RKNN（NPU，带 5 点关键点）

 发布: output_topic (geometry_msgs/PointStamped，默认 /person_detection_2d)
       x = 人脸框中心 x [px], y = 人脸框中心 y [px], z = 瞳距 [px]
       （瞳距≈0.063m 常数，比脸宽更适合估深度）
-------------------------------------------*/
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "cv_bridge/cv_bridge.h"
#include <ament_index_cpp/get_package_share_directory.hpp>

#include <opencv2/opencv.hpp>

#include "face_retina/retinaface.h"
#include "image_utils.h"

class FaceRetinaNode : public rclcpp::Node
{
public:
    FaceRetinaNode() : Node("face_retina_node")
    {
        this->declare_parameter<std::string>("output_topic", "/person_detection_2d");
        output_topic_ = this->get_parameter("output_topic").as_string();
        // NPU 推理，CPU 占用低；默认 5Hz 与 YuNet 版一致
        this->declare_parameter<double>("detect_period_ms", 200.0);
        detect_period_ms_ = this->get_parameter("detect_period_ms").as_double();
        this->declare_parameter<bool>("show_image", false);
        show_image_ = this->get_parameter("show_image").as_bool();
        param_cb_handle_ = this->add_on_set_parameters_callback(
            std::bind(&FaceRetinaNode::on_param, this, std::placeholders::_1));

        pub_detect_ = this->create_publisher<geometry_msgs::msg::PointStamped>(output_topic_, 10);
        sub_image_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/image_raw", rclcpp::SensorDataQoS(),
            std::bind(&FaceRetinaNode::image_callback, this, std::placeholders::_1));

        std::string model_path = ament_index_cpp::get_package_share_directory("npu_tracker_node") +
                                 "/model/RetinaFace_mobile320.rknn";
        memset(&app_ctx_, 0, sizeof(rknn_app_context_t));
        int ret = init_retinaface_model(model_path.c_str(), &app_ctx_);
        if (ret != 0) {
            RCLCPP_ERROR(this->get_logger(), "RetinaFace 模型加载失败: %s (ret=%d)", model_path.c_str(), ret);
            exit(-1);
        }

        last_detect_time_ = this->now();
        RCLCPP_INFO(this->get_logger(), "🚀 人脸检测节点已启动（RetinaFace NPU）topic=%s in=%dx%d",
                    output_topic_.c_str(), app_ctx_.model_width, app_ctx_.model_height);
    }

    ~FaceRetinaNode()
    {
        release_retinaface_model(&app_ctx_);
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

        image_buffer_t src;
        memset(&src, 0, sizeof(src));
        src.width = img.cols;
        src.height = img.rows;
        src.format = IMAGE_FORMAT_RGB888;
        src.size = get_image_size(&src);
        src.virt_addr = (unsigned char*)malloc(src.size);
        if (!src.virt_addr) {
            RCLCPP_ERROR(this->get_logger(), "malloc 失败");
            return;
        }
        cv::Mat rgb;
        cv::cvtColor(img, rgb, cv::COLOR_BGR2RGB);
        memcpy(src.virt_addr, rgb.data, src.size);

        retinaface_result result;
        int ret = inference_retinaface_model(&app_ctx_, &src, &result);
        free(src.virt_addr);
        if (ret != 0) {
            RCLCPP_WARN(this->get_logger(), "RetinaFace 推理失败 ret=%d", ret);
            return;
        }

        // 选面积最大的人脸
        int best = -1;
        int best_area = 0;
        for (int i = 0; i < result.count; i++) {
            int w = result.object[i].box.right - result.object[i].box.left;
            int h = result.object[i].box.bottom - result.object[i].box.top;
            int area = w * h;
            if (area > best_area) {
                best_area = area;
                best = i;
            }
        }

        if (show_image_) {
            draw_and_show(img, result, best);
        }

        if (best < 0) {
            return;  // 未检测到人脸：不发布，上层按超时驻留
        }

        const retinaface_object_t& f = result.object[best];
        double eye_dx = f.ponit[0].x - f.ponit[1].x;
        double eye_dy = f.ponit[0].y - f.ponit[1].y;
        double eye_dist = std::sqrt(eye_dx * eye_dx + eye_dy * eye_dy);

        geometry_msgs::msg::PointStamped out;
        out.header.stamp = msg->header.stamp;
        out.header.frame_id = msg->header.frame_id;
        out.point.x = (f.box.left + f.box.right) / 2.0;
        out.point.y = (f.box.top + f.box.bottom) / 2.0;
        out.point.z = eye_dist;  // 瞳距像素，供上层估深度
        pub_detect_->publish(out);
    }

    void draw_and_show(const cv::Mat& img, const retinaface_result& result, int best)
    {
        static bool window_init = false;
        if (!window_init) {
            cv::namedWindow("Face RetinaFace (NPU)", cv::WINDOW_NORMAL);
            cv::resizeWindow("Face RetinaFace (NPU)", 480, 480);
            window_init = true;
        }
        cv::Mat vis;
        cv::resize(img, vis, cv::Size(480, 480));
        float sx = 480.0f / img.cols, sy = 480.0f / img.rows;
        cv::line(vis, cv::Point(240, 0), cv::Point(240, 480), cv::Scalar(80, 80, 80), 1);
        cv::line(vis, cv::Point(0, 240), cv::Point(480, 240), cv::Scalar(80, 80, 80), 1);
        for (int i = 0; i < result.count; i++) {
            const retinaface_object_t& f = result.object[i];
            cv::Rect r((int)(f.box.left * sx), (int)(f.box.top * sy),
                       (int)((f.box.right - f.box.left) * sx), (int)((f.box.bottom - f.box.top) * sy));
            cv::Scalar color = (i == best) ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 160, 0);
            cv::rectangle(vis, r, color, 2);
            for (int j = 0; j < 5; j++) {
                cv::circle(vis, cv::Point((int)(f.ponit[j].x * sx), (int)(f.ponit[j].y * sy)), 3,
                           cv::Scalar(0, 165, 255), -1);
            }
        }
        if (best >= 0) {
            const retinaface_object_t& f = result.object[best];
            double dx = f.ponit[0].x - f.ponit[1].x, dy = f.ponit[0].y - f.ponit[1].y;
            double ed = std::sqrt(dx * dx + dy * dy);
            cv::putText(vis, cv::format("eye=%.0f s=%.2f", ed, f.score), cv::Point(130, 60),
                        cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 255, 255), 2);
        } else {
            cv::putText(vis, "NO FACE", cv::Point(160, 250), cv::FONT_HERSHEY_SIMPLEX, 1.0,
                        cv::Scalar(0, 0, 255), 2);
        }
        cv::imshow("Face RetinaFace (NPU)", vis);
        cv::waitKey(1);
    }

    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr pub_detect_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;
    rknn_app_context_t app_ctx_;
    std::string output_topic_;
    double detect_period_ms_;
    bool show_image_;
    rclcpp::Time last_detect_time_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<FaceRetinaNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
