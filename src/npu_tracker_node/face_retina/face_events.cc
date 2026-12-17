#include <opencv2/opencv.hpp>
#include "face_events.h"

bool SeenLog::load(const std::string &path) {
    items.clear();
    cv::FileStorage fs(path, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        return true;  // 还没有记录文件
    }
    int n = 0;
    fs["count"] >> n;
    for (int i = 0; i < n; ++i) {
        cv::FileNode node = fs["event_" + std::to_string(i)];
        if (node.empty()) continue;
        SeenEvent e;
        node["name"] >> e.name;
        node["similarity"] >> e.similarity;
        node["ts"] >> e.ts;
        if (!e.name.empty()) items.push_back(std::move(e));
    }
    fs.release();
    return true;
}

bool SeenLog::save(const std::string &path) const {
    cv::FileStorage fs(path, cv::FileStorage::WRITE);
    if (!fs.isOpened()) {
        return false;
    }
    fs << "format_version" << 1;
    fs << "count" << (int)items.size();
    for (size_t i = 0; i < items.size(); ++i) {
        const SeenEvent &e = items[i];
        fs << ("event_" + std::to_string(i)) << "{";
        fs << "name" << e.name;
        fs << "similarity" << e.similarity;
        fs << "ts" << e.ts;
        fs << "}";
    }
    fs.release();
    return true;
}

void SeenLog::add(const std::string &name, float similarity, double ts, size_t max_events) {
    if (name.empty()) return;
    SeenEvent e;
    e.name = name;
    e.similarity = similarity;
    e.ts = ts;
    items.push_back(std::move(e));
    if (items.size() > max_events) {
        items.erase(items.begin(), items.begin() + (long)(items.size() - max_events));
    }
}

void SeenLog::rename_person(const std::string &old_name, const std::string &new_name) {
    if (old_name.empty() || new_name.empty() || old_name == new_name) return;
    for (auto &e : items) {
        if (e.name == old_name) e.name = new_name;
    }
}
