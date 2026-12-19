/*-------------------------------------------
               人脸检测 + 识别节点（RetinaFace + ArcFace，NPU）
 输出话题：
 1) output_topic (/person_detection_2d)  geometry_msgs/PointStamped
       x = 人脸框中心 x [px], y = 人脸框中心 y [px], z = 瞳距 [px]
       （瞳距≈0.063m 常数，比脸宽更适合估深度）——供凝视策略使用，行为不变
 2) face_topic (/face_recognition)  npu_tracker_node/FaceRecognition
       人脸框 + 5 点关键点 + 身份（known/name/similarity）
       RetinaFace 检测后，用 5 点对齐 112x112，ArcFace(w600k_mbf) RKNN 提特征，
       与本地人脸库做余弦相似度比对（带多帧投票）
 3) 人脸库维护话题（std_msgs/String）：
       enroll_topic (/face_id/enroll): data=姓名，采集 enroll_samples 帧特征并入库保存
       forget_topic (/face_id/forget): data=姓名，从人脸库删除
       assign_topic (/face_id/assign): data="<id> <姓名>"，把待认领的陌生人脸入库
       dismiss_topic (/face_id/dismiss): data="<id>"，忽略某个待认领面孔

 陌生人拍照（待认领，网页认领流程）：
   遇到不认识的人（连续 capture_min_frames 帧未匹配、脸够大）→ 保存对齐缩略图
   <faces_dir>/pending/p<id>.jpg，并按特征相似度聚类成待认领条目（pending.yml）；
   同时把 {"gallery":[...], "pending":[...]} 写入 <faces_dir>/state.json 供网页读取。
   网页端通过 workmate_control/face_id_web.py 访问。

 数据目录默认 ~/.workmate_faces/（可用参数 faces_dir 修改）：
   gallery.yml  已登记人脸库（OpenCV YAML，可存每人多条特征）
   pending.yml  待认领聚类
   state.json   网页展示用状态（原子写入）
   pending/     待认领缩略图
-------------------------------------------*/
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <algorithm>
#include <chrono>
#include <deque>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "std_msgs/msg/string.hpp"
#include "cv_bridge/cv_bridge.h"
#include <ament_index_cpp/get_package_share_directory.hpp>

#include <opencv2/opencv.hpp>

#include "face_retina/retinaface.h"
#include "face_retina/arcface.h"
#include "face_retina/face_align.h"
#include "face_retina/face_gallery.h"
#include "face_retina/face_pending.h"
#include "face_retina/face_events.h"
#include "npu_tracker_node/msg/face_recognition.hpp"
#include "image_utils.h"

static std::string expand_home(const std::string &p) {
    if (!p.empty() && p[0] == '~') {
        const char *home = getenv("HOME");
        if (home != nullptr) return std::string(home) + p.substr(1);
    }
    return p;
}

static std::string trim_str(const std::string &s) {
    size_t b = s.find_first_not_of(" \t\r\n");
    if (b == std::string::npos) return "";
    size_t e = s.find_last_not_of(" \t\r\n");
    return s.substr(b, e - b + 1);
}

static double unix_now() {
    return std::chrono::duration<double>(
               std::chrono::system_clock::now().time_since_epoch())
        .count();
}

static std::string json_escape(const std::string &s) {
    std::string o;
    o.reserve(s.size() + 8);
    for (unsigned char c : s) {
        switch (c) {
            case '"': o += "\\\""; break;
            case '\\': o += "\\\\"; break;
            case '\n': o += "\\n"; break;
            case '\r': o += "\\r"; break;
            case '\t': o += "\\t"; break;
            default:
                if (c < 0x20) {
                    char buf[8];
                    snprintf(buf, sizeof(buf), "\\u%04x", c);
                    o += buf;
                } else {
                    o += (char)c;
                }
        }
    }
    return o;
}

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

        // ---- 数据目录 / 人脸库 ----
        this->declare_parameter<std::string>("faces_dir", "~/.workmate_faces");
        faces_dir_ = expand_home(this->get_parameter("faces_dir").as_string());
        this->declare_parameter<std::string>("gallery_file", "");
        std::string gallery_param = this->get_parameter("gallery_file").as_string();
        gallery_file_ = gallery_param.empty() ? (faces_dir_ + "/gallery.yml")
                                              : expand_home(gallery_param);
        pending_dir_ = faces_dir_ + "/pending";
        pending_file_ = faces_dir_ + "/pending.yml";
        people_dir_ = faces_dir_ + "/people";
        events_file_ = faces_dir_ + "/events.yml";
        state_file_ = faces_dir_ + "/state.json";
        {
            std::error_code ec;
            std::filesystem::create_directories(pending_dir_, ec);
            std::filesystem::create_directories(people_dir_, ec);
            if (ec) {
                RCLCPP_WARN(this->get_logger(), "创建数据目录失败: %s (%s)",
                            pending_dir_.c_str(), ec.message().c_str());
            }
        }

        // ---- 人脸识别参数 ----
        this->declare_parameter<std::string>("face_topic", "/face_recognition");
        face_topic_ = this->get_parameter("face_topic").as_string();
        this->declare_parameter<bool>("enable_face_id", true);
        enable_face_id_ = this->get_parameter("enable_face_id").as_bool();
        this->declare_parameter<std::string>("arcface_model_path", "");
        arcface_model_path_ = this->get_parameter("arcface_model_path").as_string();
        this->declare_parameter<double>("face_threshold", 0.35);
        face_threshold_ = (float)this->get_parameter("face_threshold").as_double();
        // 回退阈值：确认身份后只要相似度不低于此值就保持，避免在阈值附近抖动导致反复切换
        this->declare_parameter<double>("face_threshold_exit", 0.25);
        face_threshold_exit_ = (float)this->get_parameter("face_threshold_exit").as_double();
        if (face_threshold_exit_ > face_threshold_) face_threshold_exit_ = face_threshold_;
        this->declare_parameter<std::string>("enroll_topic", "/face_id/enroll");
        enroll_topic_ = this->get_parameter("enroll_topic").as_string();
        this->declare_parameter<std::string>("forget_topic", "/face_id/forget");
        forget_topic_ = this->get_parameter("forget_topic").as_string();
        this->declare_parameter<std::string>("assign_topic", "/face_id/assign");
        assign_topic_ = this->get_parameter("assign_topic").as_string();
        this->declare_parameter<std::string>("dismiss_topic", "/face_id/dismiss");
        dismiss_topic_ = this->get_parameter("dismiss_topic").as_string();
        this->declare_parameter<std::string>("rename_topic", "/face_id/rename");
        rename_topic_ = this->get_parameter("rename_topic").as_string();
        this->declare_parameter<std::string>("event_topic", "/face_id/event");
        event_topic_ = this->get_parameter("event_topic").as_string();
        this->declare_parameter<std::string>("enroll_photo_topic", "/face_id/enroll_photo");
        enroll_photo_topic_ = this->get_parameter("enroll_photo_topic").as_string();
        this->declare_parameter<std::string>("enroll_result_topic", "/face_id/enroll_result");
        enroll_result_topic_ = this->get_parameter("enroll_result_topic").as_string();
        this->declare_parameter<int>("enroll_samples", 6);
        enroll_samples_ = std::max(1, (int)this->get_parameter("enroll_samples").as_int());
        this->declare_parameter<int>("vote_window", 3);
        vote_window_ = std::max(1, (int)this->get_parameter("vote_window").as_int());
        this->declare_parameter<int>("vote_min", 2);
        vote_min_ = std::max(1, (int)this->get_parameter("vote_min").as_int());
        // 稳定/防抖参数：
        // known_hold_s: 已确认身份后，相似度跌到下回退阈值仍保留这么久（秒）
        // unknown_greet_delay_s: 陌生人需连续保持未知这么久才视为“出现”（播报/拍待认领）
        // greet_cooldown_s: 同一个身份（含 unknown）两次问候事件的最小间隔
        this->declare_parameter<double>("known_hold_s", 1.0);
        known_hold_s_ = std::max(0.0, this->get_parameter("known_hold_s").as_double());
        this->declare_parameter<double>("unknown_greet_delay_s", 1.0);
        unknown_greet_delay_s_ = std::max(0.0, this->get_parameter("unknown_greet_delay_s").as_double());
        this->declare_parameter<double>("greet_cooldown_s", 8.0);
        greet_cooldown_s_ = std::max(0.0, this->get_parameter("greet_cooldown_s").as_double());

        // ---- 陌生人拍照 / 待认领参数 ----
        this->declare_parameter<bool>("unknown_capture", true);
        unknown_capture_ = this->get_parameter("unknown_capture").as_bool();
        this->declare_parameter<int>("capture_min_frames", 2);
        capture_min_frames_ = std::max(1, (int)this->get_parameter("capture_min_frames").as_int());
        this->declare_parameter<double>("capture_min_eye", 20.0);
        capture_min_eye_ = this->get_parameter("capture_min_eye").as_double();
        this->declare_parameter<double>("pending_threshold", 0.45);
        pending_threshold_ = (float)this->get_parameter("pending_threshold").as_double();
        this->declare_parameter<int>("max_pending", 30);
        max_pending_ = std::max(1, (int)this->get_parameter("max_pending").as_int());
        this->declare_parameter<int>("max_pending_embeddings", 8);
        max_pending_embeddings_ =
            std::max(1, (int)this->get_parameter("max_pending_embeddings").as_int());

        param_cb_handle_ = this->add_on_set_parameters_callback(
            std::bind(&FaceRetinaNode::on_param, this, std::placeholders::_1));

        pub_detect_ = this->create_publisher<geometry_msgs::msg::PointStamped>(output_topic_, 10);
        pub_face_ = this->create_publisher<npu_tracker_node::msg::FaceRecognition>(face_topic_, 10);
        pub_event_ = this->create_publisher<std_msgs::msg::String>(event_topic_, 10);
        pub_enroll_result_ = this->create_publisher<std_msgs::msg::String>(enroll_result_topic_, 10);
        sub_enroll_photo_ = this->create_subscription<sensor_msgs::msg::CompressedImage>(
            enroll_photo_topic_, 10, std::bind(&FaceRetinaNode::on_enroll_photo, this, std::placeholders::_1));
        sub_image_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/image_raw", rclcpp::SensorDataQoS(),
            std::bind(&FaceRetinaNode::image_callback, this, std::placeholders::_1));

        std::string share_dir = ament_index_cpp::get_package_share_directory("npu_tracker_node");
        std::string model_path = share_dir + "/model/RetinaFace_mobile320.rknn";
        memset(&app_ctx_, 0, sizeof(rknn_app_context_t));
        int ret = init_retinaface_model(model_path.c_str(), &app_ctx_);
        if (ret != 0) {
            RCLCPP_ERROR(this->get_logger(), "RetinaFace 模型加载失败: %s (ret=%d)", model_path.c_str(), ret);
            exit(-1);
        }

        // ---- 人脸库 / 待认领库 / 出现记录加载 ----
        gallery_.load(gallery_file_);
        pending_.load(pending_file_);
        events_.load(events_file_);
        RCLCPP_INFO(this->get_logger(), "👥 人脸库 %s: %zu 人 / %zu 条特征；待认领 %zu 个；出现记录 %zu 条",
                    gallery_file_.c_str(), gallery_.num_people(), gallery_.num_embeddings(),
                    pending_.items.size(), events_.items.size());

        // ---- ArcFace 模型加载 ----
        memset(&arc_ctx_, 0, sizeof(arcface_context_t));
        arc_ready_ = false;
        arcface_dim_ = 0;
        if (enable_face_id_) {
            if (arcface_model_path_.empty()) {
                arcface_model_path_ = share_dir + "/model/ArcFace_w600k_mbf.rknn";
            }
            if (init_arcface_model(arcface_model_path_.c_str(), &arc_ctx_) == 0) {
                arc_ready_ = true;
                arcface_dim_ = arc_ctx_.emb_dim;
                RCLCPP_INFO(this->get_logger(), "🧠 ArcFace 已加载: %s (dim=%d, enter=%.2f exit=%.2f, hold=%.1fs, unknown_delay=%.1fs, cooldown=%.1fs)",
                            arcface_model_path_.c_str(), arcface_dim_, face_threshold_, face_threshold_exit_,
                            known_hold_s_, unknown_greet_delay_s_, greet_cooldown_s_);
            } else {
                RCLCPP_ERROR(this->get_logger(),
                             "ArcFace 模型加载失败: %s；继续只发检测框（known=false）",
                             arcface_model_path_.c_str());
            }
        } else {
            RCLCPP_INFO(this->get_logger(), "enable_face_id=false：不启用识别，仅发布检测信息");
        }

        sub_enroll_ = this->create_subscription<std_msgs::msg::String>(
            enroll_topic_, 10, std::bind(&FaceRetinaNode::on_enroll, this, std::placeholders::_1));
        sub_forget_ = this->create_subscription<std_msgs::msg::String>(
            forget_topic_, 10, std::bind(&FaceRetinaNode::on_forget, this, std::placeholders::_1));
        sub_assign_ = this->create_subscription<std_msgs::msg::String>(
            assign_topic_, 10, std::bind(&FaceRetinaNode::on_assign, this, std::placeholders::_1));
        sub_dismiss_ = this->create_subscription<std_msgs::msg::String>(
            dismiss_topic_, 10, std::bind(&FaceRetinaNode::on_dismiss, this, std::placeholders::_1));
        sub_rename_ = this->create_subscription<std_msgs::msg::String>(
            rename_topic_, 10, std::bind(&FaceRetinaNode::on_rename, this, std::placeholders::_1));

        write_state();  // 刷新网页状态文件

        last_detect_time_ = this->now();
        RCLCPP_INFO(this->get_logger(), "🚀 人脸检测节点已启动（RetinaFace NPU）topic=%s face_topic=%s in=%dx%d",
                    output_topic_.c_str(), face_topic_.c_str(),
                    app_ctx_.model_width, app_ctx_.model_height);
    }

    ~FaceRetinaNode()
    {
        if (pending_dirty_) {
            pending_.save(pending_file_);
        }
        release_retinaface_model(&app_ctx_);
        if (arc_ready_) {
            release_arcface_model(&arc_ctx_);
        }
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
            } else if (p.get_name() == "face_threshold") {
                face_threshold_ = (float)p.as_double();
                if (face_threshold_exit_ > face_threshold_) face_threshold_exit_ = face_threshold_;
                RCLCPP_INFO(this->get_logger(), "face_threshold -> %.2f", face_threshold_);
            } else if (p.get_name() == "face_threshold_exit") {
                face_threshold_exit_ = (float)p.as_double();
                if (face_threshold_exit_ > face_threshold_) face_threshold_exit_ = face_threshold_;
                RCLCPP_INFO(this->get_logger(), "face_threshold_exit -> %.2f", face_threshold_exit_);
            } else if (p.get_name() == "known_hold_s") {
                known_hold_s_ = std::max(0.0, p.as_double());
                RCLCPP_INFO(this->get_logger(), "known_hold_s -> %.2f", known_hold_s_);
            } else if (p.get_name() == "unknown_greet_delay_s") {
                unknown_greet_delay_s_ = std::max(0.0, p.as_double());
                RCLCPP_INFO(this->get_logger(), "unknown_greet_delay_s -> %.2f", unknown_greet_delay_s_);
            } else if (p.get_name() == "greet_cooldown_s") {
                greet_cooldown_s_ = std::max(0.0, p.as_double());
                RCLCPP_INFO(this->get_logger(), "greet_cooldown_s -> %.2f", greet_cooldown_s_);
            } else if (p.get_name() == "vote_min") {
                vote_min_ = std::max(1, (int)p.as_int());
                RCLCPP_INFO(this->get_logger(), "vote_min -> %d", vote_min_);
            } else if (p.get_name() == "vote_window") {
                vote_window_ = std::max(1, (int)p.as_int());
                RCLCPP_INFO(this->get_logger(), "vote_window -> %d", vote_window_);
            } else if (p.get_name() == "pending_threshold") {
                pending_threshold_ = (float)p.as_double();
                RCLCPP_INFO(this->get_logger(), "pending_threshold -> %.2f", pending_threshold_);
            }
        }
        return res;
    }

    // ---------- 人脸库维护话题 ----------
    void on_enroll(const std_msgs::msg::String::SharedPtr msg)
    {
        std::string name = trim_str(msg->data);
        if (name.empty()) return;
        if (!arc_ready_) {
            RCLCPP_WARN(this->get_logger(), "收到录入 [%s] 但 ArcFace 未启用/加载失败，忽略", name.c_str());
            return;
        }
        enrolling_name_ = name;
        enroll_embs_.clear();
        enroll_thumb_crop_.release();
        enroll_start_ = this->now();
        RCLCPP_INFO(this->get_logger(), "📝 开始录入 [%s]：请正对摄像头，需要 %d 帧",
                    name.c_str(), enroll_samples_);
    }

    void on_forget(const std_msgs::msg::String::SharedPtr msg)
    {
        std::string name = trim_str(msg->data);
        if (name.empty()) return;
        std::string thumb = gallery_.thumb_of(name);
        if (gallery_.forget(name)) {
            bool ok = gallery_.save(gallery_file_);
            if (!thumb.empty()) remove_people_thumb(thumb);
            RCLCPP_INFO(this->get_logger(), "🗑️ 已删除 [%s]（保存%s），剩余 %zu 人",
                        name.c_str(), ok ? "成功" : "失败", gallery_.num_people());
            votes_.clear();
            if (presence_label_ == name) presence_label_.clear();
            if (stable_name_ == name) {
                stable_name_.clear();
                stable_sim_ = 0.0f;
                last_good_ts_ = 0.0;
            }
            greet_last_ts_.erase(name);
            write_state();
        } else {
            RCLCPP_WARN(this->get_logger(), "删除 [%s] 失败：库中没有此人", name.c_str());
        }
    }

    void on_assign(const std_msgs::msg::String::SharedPtr msg)
    {
        std::string data = trim_str(msg->data);
        if (data.empty()) return;
        size_t sp = data.find_first_of(" \t");
        if (sp == std::string::npos) {
            RCLCPP_WARN(this->get_logger(), "认领格式应为 '<id> <姓名>'，收到: %s", data.c_str());
            return;
        }
        int id = 0;
        try {
            id = std::stoi(data.substr(0, sp));
        } catch (...) {
            RCLCPP_WARN(this->get_logger(), "认领 id 非法: %s", data.c_str());
            return;
        }
        std::string name = trim_str(data.substr(sp + 1));
        if (name.empty()) {
            RCLCPP_WARN(this->get_logger(), "认领姓名为空（id=%d）", id);
            return;
        }
        for (size_t i = 0; i < pending_.items.size(); ++i) {
            if (pending_.items[i].id != id) continue;
            std::vector<std::vector<float>> embs = pending_.items[i].embeddings;
            if (embs.empty()) {
                RCLCPP_WARN(this->get_logger(), "待认领 #%d 没有特征，无法入库", id);
                return;
            }
            std::string thumb;
            FaceGalleryPerson *existing = gallery_.find(name);
            if (existing == nullptr || existing->thumb.empty()) {
                thumb = copy_pending_thumb_to_people(pending_.items[i].thumb);
            }
            gallery_.enroll(name, embs, 30, thumb);
            if (!thumb.empty()) {
                FaceGalleryPerson *after = gallery_.find(name);
                if (after == nullptr || after->thumb != thumb) remove_people_thumb(thumb);
            }
            bool ok = gallery_.save(gallery_file_);
            remove_pending_at(i);
            save_pending_now();
            write_state();
            votes_.clear();
            unknown_streak_ = 0;
            RCLCPP_INFO(this->get_logger(),
                        "✅ 已认领 #%d -> [%s]（%zu 条特征，共 %zu 人；保存%s）",
                        id, name.c_str(), embs.size(), gallery_.num_people(),
                        ok ? "成功" : "失败");
            return;
        }
        RCLCPP_WARN(this->get_logger(), "认领失败：待认领 #%d 不存在（可能已被处理）", id);
    }

    void on_dismiss(const std_msgs::msg::String::SharedPtr msg)
    {
        std::string data = trim_str(msg->data);
        if (data.empty()) return;
        int id = -1;
        try {
            id = std::stoi(data);
        } catch (...) {
            return;
        }
        for (size_t i = 0; i < pending_.items.size(); ++i) {
            if (pending_.items[i].id == id) {
                remove_pending_at(i);
                save_pending_now();
                write_state();
                RCLCPP_INFO(this->get_logger(), "🗑️ 已忽略待认领 #%d（剩余 %zu 个）",
                            id, pending_.items.size());
                return;
            }
        }
        RCLCPP_WARN(this->get_logger(), "忽略失败：待认领 #%d 不存在", id);
    }

    // ---------- 上传照片登记（网页端上传照片）----------
    // 话题类型 sensor_msgs/CompressedImage：
    //   header.frame_id = "<request_id>\t<姓名>"（无 \t 时整串当作姓名，request_id 为空）
    //   format = "jpeg"（内容由 cv::imdecode 自动识别），data = 图片字节
    // 处理结果发到 enroll_result_topic："<request_id>\t<ok|err>\t<消息>"
    void on_enroll_photo(const sensor_msgs::msg::CompressedImage::SharedPtr msg)
    {
        std::string meta = msg ? msg->header.frame_id : "";
        std::string req_id, name;
        size_t tab = meta.find('\t');
        if (tab == std::string::npos) {
            name = trim_str(meta);
        } else {
            req_id = meta.substr(0, tab);
            name = trim_str(meta.substr(tab + 1));
        }
        auto reply = [this, &req_id](const std::string &status, const std::string &text) {
            std_msgs::msg::String r;
            r.data = req_id + "\t" + status + "\t" + text;
            pub_enroll_result_->publish(r);
        };
        if (name.empty()) { reply("err", "姓名为空"); return; }
        if (!arc_ready_) { reply("err", "ArcFace 未启用或加载失败"); return; }
        if (!msg || msg->data.empty()) { reply("err", "图片为空"); return; }

        cv::Mat encoded(1, (int)msg->data.size(), CV_8UC1,
                        const_cast<unsigned char *>(msg->data.data()));
        cv::Mat decoded;
        try {
            decoded = cv::imdecode(encoded, cv::IMREAD_COLOR);
        } catch (const cv::Exception &e) {
            RCLCPP_WARN(this->get_logger(), "上传图片解码异常: %s", e.what());
        }
        if (decoded.empty()) { reply("err", "图片解码失败（请用 JPG/PNG）"); return; }

        // RetinaFace 输入 RGB888（不翻转：上传照片本身就是正向的）
        cv::Mat rgb;
        cv::cvtColor(decoded, rgb, cv::COLOR_BGR2RGB);
        if (!rgb.isContinuous()) rgb = rgb.clone();
        image_buffer_t src;
        memset(&src, 0, sizeof(src));
        src.width = rgb.cols;
        src.height = rgb.rows;
        src.format = IMAGE_FORMAT_RGB888;
        src.size = get_image_size(&src);
        src.virt_addr = rgb.data;

        retinaface_result result;
        int ret = inference_retinaface_model(&app_ctx_, &src, &result);
        if (ret != 0) { reply("err", "人脸检测失败"); return; }
        if (result.count <= 0) { reply("err", "未检测到人脸，请换一张正脸清晰的照片"); return; }

        int best = -1, best_area = 0;
        for (int i = 0; i < result.count; ++i) {
            int w = result.object[i].box.right - result.object[i].box.left;
            int h = result.object[i].box.bottom - result.object[i].box.top;
            if (w * h > best_area) { best_area = w * h; best = i; }
        }
        const retinaface_object_t &f = result.object[best];
        double edx = f.ponit[0].x - f.ponit[1].x, edy = f.ponit[0].y - f.ponit[1].y;
        double eye_dist = std::sqrt(edx * edx + edy * edy);
        if (eye_dist < 15.0) { reply("err", "人脸太小，请换更清晰/更近的照片"); return; }

        cv::Mat crop = align_face_arcface(decoded, f.ponit, 112);
        cv::Mat crop_rgb;
        cv::cvtColor(crop, crop_rgb, cv::COLOR_BGR2RGB);
        if (!crop_rgb.isContinuous()) crop_rgb = crop_rgb.clone();
        std::vector<float> emb((size_t)arcface_dim_, 0.0f);
        int dim = inference_arcface_model(&arc_ctx_, crop_rgb.data, emb.data(), (int)emb.size());
        if (dim <= 0) { reply("err", "特征提取失败"); return; }
        emb.resize((size_t)dim);

        FaceGalleryPerson *ex = gallery_.find(name);
        bool had_thumb = (ex != nullptr && !ex->thumb.empty());
        std::string thumb = save_person_thumb_from_crop(crop);
        gallery_.enroll(name, {emb}, 30, thumb);
        if (had_thumb && !thumb.empty()) remove_people_thumb(thumb);
        if (!gallery_.save(gallery_file_)) { reply("err", "保存人脸库失败"); return; }
        write_state();
        FaceGalleryPerson *after = gallery_.find(name);
        size_t n_embs = after ? after->embeddings.size() : 0;
        std::string msg_text = "已登记「" + name + "」，共 " + std::to_string(n_embs) + " 条特征";
        if (result.count > 1) msg_text += "（检测到多张脸，已取最大的一张）";
        reply("ok", msg_text);
        RCLCPP_INFO(this->get_logger(), "🖼️ 上传照片登记 [%s]: %s (原图 %dx%d, %d 张脸)",
                    name.c_str(), msg_text.c_str(), decoded.cols, decoded.rows, result.count);
    }

    void on_rename(const std_msgs::msg::String::SharedPtr msg)
    {
        std::string data(msg->data);
        size_t tab = data.find('\t');
        if (tab == std::string::npos) {
            RCLCPP_WARN(this->get_logger(), "改名格式应为 '<旧名>\\t<新名>'");
            return;
        }
        std::string old_name = trim_str(data.substr(0, tab));
        std::string new_name = trim_str(data.substr(tab + 1));
        if (old_name.empty() || new_name.empty() || old_name == new_name) return;
        if (gallery_.find(old_name) == nullptr) {
            RCLCPP_WARN(this->get_logger(), "改名失败：[%s] 不在人脸库", old_name.c_str());
            return;
        }
        bool merged = (gallery_.find(new_name) != nullptr);
        std::string orphan;
        if (!gallery_.rename(old_name, new_name, &orphan)) return;
        bool ok = gallery_.save(gallery_file_);
        if (!orphan.empty()) remove_people_thumb(orphan);
        events_.rename_person(old_name, new_name);
        events_.save(events_file_);
        if (presence_label_ == old_name) presence_label_ = new_name;
        if (stable_name_ == old_name) stable_name_ = new_name;
        {
            auto git = greet_last_ts_.find(old_name);
            if (git != greet_last_ts_.end()) {
                if (greet_last_ts_.find(new_name) == greet_last_ts_.end()) {
                    greet_last_ts_[new_name] = git->second;
                }
                greet_last_ts_.erase(git);
            }
        }
        votes_.clear();
        write_state();
        RCLCPP_INFO(this->get_logger(), "✏️ 已改名 [%s] -> [%s]%s（共 %zu 人；保存%s）",
                    old_name.c_str(), new_name.c_str(), merged ? "（已合并）" : "",
                    gallery_.num_people(), ok ? "成功" : "失败");
    }

    // ---------- 头像文件 / 待认领存储 / 网页状态 ----------
    std::string new_thumb_name(const char *prefix)
    {
        long long ms = (long long)(unix_now() * 1000.0);
        char buf[80];
        snprintf(buf, sizeof(buf), "%s_%lld_%d.jpg", prefix, ms, thumb_seq_++);
        return buf;
    }

    std::string save_person_thumb_from_crop(const cv::Mat &crop_bgr)
    {
        if (crop_bgr.empty()) return "";
        std::string name = new_thumb_name("t");
        cv::Mat big;
        cv::resize(crop_bgr, big, cv::Size(224, 224), 0, 0, cv::INTER_CUBIC);
        std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, 90};
        std::string path = people_dir_ + "/" + name;
        if (!cv::imwrite(path, big, params)) {
            RCLCPP_WARN(this->get_logger(), "保存头像失败: %s", path.c_str());
            return "";
        }
        return name;
    }

    std::string copy_pending_thumb_to_people(const std::string &pending_thumb)
    {
        if (pending_thumb.empty()) return "";
        std::string src = pending_dir_ + "/" + pending_thumb;
        std::ifstream ifs(src, std::ios::binary);
        if (!ifs) return "";
        std::string name = new_thumb_name("p");
        std::string dst = people_dir_ + "/" + name;
        std::ofstream ofs(dst, std::ios::binary | std::ios::trunc);
        if (!ofs) return "";
        ofs << ifs.rdbuf();
        if (!ofs.good()) return "";
        return name;
    }

    void remove_people_thumb(const std::string &thumb)
    {
        if (thumb.empty()) return;
        std::remove((people_dir_ + "/" + thumb).c_str());
    }

    void save_pending_now()
    {
        if (!pending_.save(pending_file_)) {
            RCLCPP_WARN(this->get_logger(), "保存 %s 失败", pending_file_.c_str());
        }
        pending_dirty_ = false;
        last_pending_save_ = unix_now();
    }

    void remove_pending_at(size_t idx)
    {
        if (idx >= pending_.items.size()) return;
        const std::string thumb = pending_.items[idx].thumb;
        if (!thumb.empty()) {
            std::remove((pending_dir_ + "/" + thumb).c_str());
        }
        pending_.items.erase(pending_.items.begin() + (long)idx);
    }

    void write_state()
    {
        double now_s = unix_now();
        std::string tmp = state_file_ + ".tmp";
        {
            std::ofstream ofs(tmp, std::ios::trunc);
            if (!ofs) {
                RCLCPP_WARN(this->get_logger(), "写状态文件失败: %s", state_file_.c_str());
                return;
            }
            ofs << "{\"updated\":" << now_s << ",\"gallery\":[";
            const auto &persons = gallery_.persons();
            for (size_t i = 0; i < persons.size(); ++i) {
                if (i) ofs << ",";
                ofs << "{\"name\":\"" << json_escape(persons[i].name)
                    << "\",\"embeddings\":" << persons[i].embeddings.size()
                    << ",\"thumb\":\"" << json_escape(persons[i].thumb) << "\"}";
            }
            ofs << "],\"pending\":[";
            std::vector<size_t> order(pending_.items.size());
            for (size_t i = 0; i < order.size(); ++i) order[i] = i;
            std::sort(order.begin(), order.end(), [this](size_t a, size_t b) {
                return pending_.items[a].last_seen > pending_.items[b].last_seen;
            });
            for (size_t k = 0; k < order.size(); ++k) {
                const PendingFace &p = pending_.items[order[k]];
                if (k) ofs << ",";
                ofs << "{\"id\":" << p.id << ",\"thumb\":\"" << json_escape(p.thumb)
                    << "\",\"count\":" << p.count << ",\"first_seen\":" << p.first_seen
                    << ",\"last_seen\":" << p.last_seen << "}";
            }
            ofs << "],\"events\":[";
            // 识别记录：最新在前
            for (size_t k = 0; k < events_.items.size(); ++k) {
                const SeenEvent &e = events_.items[events_.items.size() - 1 - k];
                if (k) ofs << ",";
                ofs << "{\"name\":\"" << json_escape(e.name)
                    << "\",\"similarity\":" << e.similarity << ",\"ts\":" << e.ts
                    << ",\"thumb\":\"" << json_escape(gallery_.thumb_of(e.name)) << "\"}";
            }
            ofs << "]}";
        }
        std::rename(tmp.c_str(), state_file_.c_str());
        last_state_write_ = now_s;
    }

    /* 抓到一次陌生人脸：按特征并入已有待认领聚类，否则新建并保存缩略图 */
    void capture_unknown(const std::vector<float> &emb, const cv::Mat &crop_bgr)
    {
        double now_s = unix_now();
        int idx = pending_.find_similar(emb, pending_threshold_);
        if (idx >= 0) {
            PendingFace &p = pending_.items[idx];
            p.count++;
            p.last_seen = now_s;
            if ((int)p.embeddings.size() < max_pending_embeddings_) {
                // 只补充与已有样本差异较大的特征（多角度），避免重复堆同一张脸
                float max_sim = -1.0f;
                for (const auto &e : p.embeddings) {
                    if (e.size() != emb.size()) continue;
                    double dot = 0.0;
                    for (size_t i = 0; i < e.size(); ++i) dot += (double)e[i] * emb[i];
                    if ((float)dot > max_sim) max_sim = (float)dot;
                }
                if (max_sim < 0.90f) p.embeddings.push_back(emb);
            }
            pending_dirty_ = true;
            if (now_s - last_pending_save_ >= 2.0) save_pending_now();
            if (now_s - last_state_write_ >= 1.0) write_state();
            return;
        }

        // 新聚类：超过上限先淘汰最久没见到的
        while ((int)pending_.items.size() >= max_pending_) {
            size_t oldest = 0;
            for (size_t i = 1; i < pending_.items.size(); ++i) {
                if (pending_.items[i].last_seen < pending_.items[oldest].last_seen) oldest = i;
            }
            remove_pending_at(oldest);
        }

        PendingFace p;
        p.id = pending_.next_id++;
        p.count = 1;
        p.first_seen = now_s;
        p.last_seen = now_s;
        char fname[64];
        snprintf(fname, sizeof(fname), "p%d.jpg", p.id);
        p.thumb = fname;
        p.embeddings.push_back(emb);

        std::string thumb_path = pending_dir_ + "/" + p.thumb;
        cv::Mat big;
        cv::resize(crop_bgr, big, cv::Size(224, 224), 0, 0, cv::INTER_CUBIC);
        std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, 90};
        if (!cv::imwrite(thumb_path, big, params)) {
            RCLCPP_WARN(this->get_logger(), "保存缩略图失败: %s", thumb_path.c_str());
        }
        pending_.items.push_back(std::move(p));
        save_pending_now();
        write_state();
        RCLCPP_INFO(this->get_logger(), "📸 发现陌生人 #%d，已拍照待认领（待认领 %zu 个）",
                    pending_.items.back().id, pending_.items.size());
    }

    // ---------- 检测主循环 ----------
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

        if (best < 0) {
            votes_.clear();         // 人脸丢失：清空投票，避免残留标签
            unknown_streak_ = 0;    // 陌生人连续帧计数清零
            double now_s = unix_now();
            if (now_s - last_face_ts_ > 3.0) {
                // 离开画面超过 3 秒：清空出现状态，下次出现重新触发事件
                if (!presence_label_.empty() || !stable_name_.empty()) {
                    presence_label_.clear();
                    stable_name_.clear();
                    stable_sim_ = 0.0f;
                    last_good_ts_ = 0.0;
                    unknown_since_ = 0.0;
                }
            }
            if (show_image_) {
                draw_and_show(img, result, best, "");
            }
            return;  // 未检测到人脸：不发布，上层按超时驻留
        }

        const retinaface_object_t& f = result.object[best];
        double eye_dx = f.ponit[0].x - f.ponit[1].x;
        double eye_dy = f.ponit[0].y - f.ponit[1].y;
        double eye_dist = std::sqrt(eye_dx * eye_dx + eye_dy * eye_dy);

        // 1) 原有检测话题（行为不变）
        geometry_msgs::msg::PointStamped out;
        out.header.stamp = msg->header.stamp;
        out.header.frame_id = msg->header.frame_id;
        out.point.x = (f.box.left + f.box.right) / 2.0;
        out.point.y = (f.box.top + f.box.bottom) / 2.0;
        out.point.z = eye_dist;  // 瞳距像素，供上层估深度
        pub_detect_->publish(out);

        // 2) 新话题：检测框 + 关键点 + 身份
        npu_tracker_node::msg::FaceRecognition face_msg;
        face_msg.header = out.header;
        face_msg.x1 = f.box.left;
        face_msg.y1 = f.box.top;
        face_msg.x2 = f.box.right;
        face_msg.y2 = f.box.bottom;
        face_msg.score = f.score;
        for (int j = 0; j < 5; ++j) {
            face_msg.landmarks[2 * j] = (float)f.ponit[j].x;
            face_msg.landmarks[2 * j + 1] = (float)f.ponit[j].y;
        }
        face_msg.known = false;
        face_msg.name = "";
        face_msg.similarity = 0.0f;

        if (arc_ready_) {
            cv::Mat crop = align_face_arcface(img, f.ponit, 112);  // BGR 112x112
            cv::Mat crop_rgb;
            cv::cvtColor(crop, crop_rgb, cv::COLOR_BGR2RGB);
            if (!crop_rgb.isContinuous()) crop_rgb = crop_rgb.clone();

            std::vector<float> emb((size_t)arcface_dim_, 0.0f);
            int dim = inference_arcface_model(&arc_ctx_, crop_rgb.data, emb.data(), (int)emb.size());
            if (dim > 0) {
                emb.resize((size_t)dim);
                double now_s = unix_now();

                // ---- 录入采样（话题 /face_id/enroll，兼容旧流程）----
                if (!enrolling_name_.empty()) {
                    if (f.score >= 0.6f) {
                        enroll_embs_.push_back(emb);
                        if (enroll_thumb_crop_.empty()) enroll_thumb_crop_ = crop.clone();
                        RCLCPP_INFO(this->get_logger(), "📝 录入 [%s]: %zu/%d 帧",
                                    enrolling_name_.c_str(), enroll_embs_.size(), enroll_samples_);
                    }
                    if ((int)enroll_embs_.size() >= enroll_samples_) {
                        std::string thumb = save_person_thumb_from_crop(enroll_thumb_crop_);
                        FaceGalleryPerson *ex = gallery_.find(enrolling_name_);
                        bool had_thumb = (ex != nullptr && !ex->thumb.empty());
                        gallery_.enroll(enrolling_name_, enroll_embs_, 30, thumb);
                        if (had_thumb && !thumb.empty()) remove_people_thumb(thumb);
                        bool ok = gallery_.save(gallery_file_);
                        RCLCPP_INFO(this->get_logger(),
                                    "✅ 已录入 [%s]（共 %zu 人 / %zu 条特征，保存%s）",
                                    enrolling_name_.c_str(), gallery_.num_people(),
                                    gallery_.num_embeddings(), ok ? "成功" : "失败");
                        enrolling_name_.clear();
                        enroll_embs_.clear();
                        enroll_thumb_crop_.release();
                        votes_.clear();
                        write_state();
                    } else if ((this->now() - enroll_start_).seconds() > 8.0) {
                        RCLCPP_WARN(this->get_logger(),
                                    "⚠️ 录入 [%s] 超时（仅有 %zu/%d 帧），已取消",
                                    enrolling_name_.c_str(), enroll_embs_.size(), enroll_samples_);
                        enrolling_name_.clear();
                        enroll_embs_.clear();
                        enroll_thumb_crop_.release();
                    }
                }

                // ---- 识别比对 + 滞回稳定（防阈值附近抖动）----
                // 进入阈值 face_threshold_（需投票确认），确认后只要相似度不低于
                // face_threshold_exit_ 就保持身份；低于后超过 known_hold_s 才清空。
                bool raw_unknown = true;  // 本帧是否达到“进入阈值”命中（用于抓拍防抖）
                bool stable_unknown = true;
                if (!gallery_.empty()) {
                    float sim = 0.0f;
                    std::string best = gallery_.match(emb, face_threshold_exit_, &sim);
                    raw_unknown = best.empty() || (sim < face_threshold_);
                    if (!best.empty() && sim >= face_threshold_) {
                        votes_.push_back({best, sim});
                    } else {
                        votes_.push_back({"", sim});
                    }
                    while ((int)votes_.size() > vote_window_) votes_.pop_front();

                    // 已确认身份的保留判断（滞回）
                    if (!stable_name_.empty()) {
                        if (best == stable_name_ && sim >= face_threshold_exit_) {
                            last_good_ts_ = now_s;
                            stable_sim_ = sim;
                        } else if (now_s - last_good_ts_ > known_hold_s_) {
                            stable_name_.clear();
                            stable_sim_ = 0.0f;
                        }
                    }

                    // 投票确认新身份 / 切换身份
                    std::map<std::string, int> cnt;
                    for (const auto& v : votes_) {
                        if (!v.name.empty()) cnt[v.name]++;
                    }
                    std::string win_name;
                    int win_cnt = 0;
                    for (const auto& kv : cnt) {
                        if (kv.second > win_cnt) {
                            win_cnt = kv.second;
                            win_name = kv.first;
                        }
                    }
                    if (win_cnt >= vote_min_ && win_name != stable_name_) {
                        stable_name_ = win_name;
                        last_good_ts_ = now_s;
                        float win_sim = 0.0f;
                        for (const auto& v : votes_) {
                            if (v.name == win_name && v.sim > win_sim) win_sim = v.sim;
                        }
                        stable_sim_ = win_sim;
                    }

                    if (!stable_name_.empty()) {
                        face_msg.known = true;
                        face_msg.name = stable_name_;
                        face_msg.similarity = stable_sim_;
                    } else {
                        face_msg.known = false;
                        face_msg.name = "";
                        face_msg.similarity = sim;
                    }
                    stable_unknown = stable_name_.empty();
                } else {
                    face_msg.similarity = 0.0f;
                }

                // ---- 陌生人拍照 / 待认领聚类（仅稳定判定为“不认识”且本帧未命中时抓拍）----
                if (unknown_capture_ && enrolling_name_.empty() && f.score >= 0.6f &&
                    eye_dist >= capture_min_eye_ && stable_unknown && raw_unknown) {
                    unknown_streak_++;
                    if (unknown_streak_ >= capture_min_frames_) {
                        capture_unknown(emb, crop);
                        unknown_streak_ = 0;
                    }
                } else {
                    unknown_streak_ = 0;
                }

                // ---- 出现事件（语音问好/陌生人提问 + 已登记人物留痕）----
                {
                    last_face_ts_ = now_s;
                    std::string label;
                    bool definite = false;
                    if (face_msg.known) {
                        label = face_msg.name;
                        definite = true;
                        unknown_since_ = 0.0;
                    } else if (enrolling_name_.empty() && f.score >= 0.6f &&
                               eye_dist >= capture_min_eye_) {
                        // 陌生人要连续保持未知超过 unknown_greet_delay_s 才算“出现”，
                        // 避免在阈值附近抖动时立刻改口播报
                        if (unknown_since_ <= 0.0) unknown_since_ = now_s;
                        if (now_s - unknown_since_ >= unknown_greet_delay_s_) {
                            label = "__unknown__";
                            definite = true;
                        }
                    } else {
                        unknown_since_ = 0.0;
                    }
                    if (definite && presence_label_ != label) {
                        presence_label_ = label;
                        // 同一身份冷却：避免反复问候/记录刷屏（历史记录也在冷却内不重复写）
                        auto it = greet_last_ts_.find(label);
                        bool cooldown = (it != greet_last_ts_.end() &&
                                         (now_s - it->second) < greet_cooldown_s_);
                        if (!cooldown) {
                            greet_last_ts_[label] = now_s;
                            std_msgs::msg::String ev;
                            if (label == "__unknown__") {
                                ev.data = "unknown";
                                pub_event_->publish(ev);
                            } else {
                                ev.data = "known:" + label;
                                pub_event_->publish(ev);
                                events_.add(label, face_msg.similarity, now_s, 200);
                                if (!events_.save(events_file_)) {
                                    RCLCPP_WARN(this->get_logger(), "保存出现记录失败");
                                }
                                write_state();
                            }
                        }
                    }
                }
            } else {
                unknown_streak_ = 0;
                unknown_since_ = 0.0;
            }
        }

        pub_face_->publish(face_msg);

        if (show_image_) {
            std::string label;
            if (!enrolling_name_.empty()) {
                label = "ENROLL " + enrolling_name_ + " " +
                        std::to_string(enroll_embs_.size()) + "/" + std::to_string(enroll_samples_);
            } else if (face_msg.known) {
                char buf[64];
                snprintf(buf, sizeof(buf), "%s %.2f", face_msg.name.c_str(), face_msg.similarity);
                label = buf;
            } else if (!gallery_.empty()) {
                char buf[64];
                snprintf(buf, sizeof(buf), "unknown %.2f", face_msg.similarity);
                label = buf;
            }
            draw_and_show(img, result, best, label);
        }
    }

    void draw_and_show(const cv::Mat& img, const retinaface_result& result, int best,
                       const std::string& label)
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
            if (!label.empty()) {
                cv::putText(vis, label, cv::Point(10, 460), cv::FONT_HERSHEY_SIMPLEX, 0.9,
                            cv::Scalar(0, 255, 0), 2);
            }
        } else {
            cv::putText(vis, "NO FACE", cv::Point(160, 250), cv::FONT_HERSHEY_SIMPLEX, 1.0,
                        cv::Scalar(0, 0, 255), 2);
        }
        cv::imshow("Face RetinaFace (NPU)", vis);
        cv::waitKey(1);
    }

    // ---- 原有参数成员 ----
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr pub_detect_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;
    rknn_app_context_t app_ctx_;
    std::string output_topic_;
    double detect_period_ms_;
    bool show_image_;
    rclcpp::Time last_detect_time_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

    // ---- 人脸识别成员 ----
    rclcpp::Publisher<npu_tracker_node::msg::FaceRecognition>::SharedPtr pub_face_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_event_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_enroll_result_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_enroll_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_forget_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_assign_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_dismiss_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_rename_;
    rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr sub_enroll_photo_;
    std::string face_topic_;
    std::string enroll_topic_;
    std::string forget_topic_;
    std::string assign_topic_;
    std::string dismiss_topic_;
    std::string rename_topic_;
    std::string event_topic_;
    std::string enroll_photo_topic_;
    std::string enroll_result_topic_;
    std::string arcface_model_path_;
    std::string faces_dir_;
    std::string gallery_file_;
    std::string pending_dir_;
    std::string pending_file_;
    std::string people_dir_;
    std::string events_file_;
    std::string state_file_;
    bool enable_face_id_;
    float face_threshold_;
    float face_threshold_exit_;
    double known_hold_s_;
    double unknown_greet_delay_s_;
    double greet_cooldown_s_;
    int enroll_samples_;
    int vote_window_;
    int vote_min_;
    // 陌生人拍照
    bool unknown_capture_;
    int capture_min_frames_;
    double capture_min_eye_;
    float pending_threshold_;
    int max_pending_;
    int max_pending_embeddings_;
    int unknown_streak_ = 0;
    PendingStore pending_;
    bool pending_dirty_ = false;
    double last_pending_save_ = 0.0;
    double last_state_write_ = 0.0;

    arcface_context_t arc_ctx_;
    bool arc_ready_;
    int arcface_dim_;
    FaceGallery gallery_;
    SeenLog events_;
    cv::Mat enroll_thumb_crop_;
    int thumb_seq_ = 0;

    // 出现事件/语音问好状态（C++ 只发事件，语音由 face_greeter 节点负责）
    std::string presence_label_;
    double last_face_ts_ = 0.0;
    // 识别稳定（滞回）：已确认身份与最近一次达标时间
    std::string stable_name_;
    float stable_sim_ = 0.0f;
    double last_good_ts_ = 0.0;
    // 陌生人持续未知计时；各事件 key 最近一次触发时间（冷却用）
    double unknown_since_ = 0.0;
    std::map<std::string, double> greet_last_ts_;

    struct VoteItem {
        std::string name;
        float sim;
    };
    std::deque<VoteItem> votes_;
    std::string enrolling_name_;
    std::vector<std::vector<float>> enroll_embs_;
    rclcpp::Time enroll_start_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<FaceRetinaNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
