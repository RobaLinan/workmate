#include <cmath>
#include <cstring>
#include <opencv2/opencv.hpp>
#include "face_pending.h"

static float pending_cosine(const std::vector<float> &a, const std::vector<float> &b) {
    if (a.size() != b.size() || a.empty()) return -1.0f;
    double dot = 0.0, na = 0.0, nb = 0.0;
    for (size_t i = 0; i < a.size(); ++i) {
        dot += (double)a[i] * (double)b[i];
        na += (double)a[i] * (double)a[i];
        nb += (double)b[i] * (double)b[i];
    }
    if (na < 1e-12 || nb < 1e-12) return -1.0f;
    return (float)(dot / (std::sqrt(na) * std::sqrt(nb)));
}

bool PendingStore::load(const std::string &path) {
    items.clear();
    next_id = 1;
    cv::FileStorage fs(path, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        return true;  // 还没有待认领文件
    }
    int n = 0;
    fs["count"] >> n;
    fs["next_id"] >> next_id;
    if (next_id < 1) next_id = 1;
    for (int i = 0; i < n; ++i) {
        cv::FileNode node = fs["cluster_" + std::to_string(i)];
        if (node.empty()) continue;
        PendingFace p;
        node["id"] >> p.id;
        node["count"] >> p.count;
        node["first_seen"] >> p.first_seen;
        node["last_seen"] >> p.last_seen;
        node["thumb"] >> p.thumb;
        cv::Mat m;
        node["embeddings"] >> m;
        if (!m.empty() && m.type() == CV_32F && m.rows > 0) {
            if (m.dims > 2) m = m.reshape(1, m.size[0]);
            for (int r = 0; r < m.rows; ++r) {
                const float *row = m.ptr<float>(r);
                p.embeddings.emplace_back(row, row + m.cols);
            }
        }
        if (p.id > 0) {
            if (p.id >= next_id) next_id = p.id + 1;
            items.push_back(std::move(p));
        }
    }
    fs.release();
    return true;
}

bool PendingStore::save(const std::string &path) const {
    cv::FileStorage fs(path, cv::FileStorage::WRITE);
    if (!fs.isOpened()) {
        return false;
    }
    fs << "format_version" << 1;
    fs << "next_id" << next_id;
    fs << "count" << (int)items.size();
    for (size_t i = 0; i < items.size(); ++i) {
        const PendingFace &p = items[i];
        fs << ("cluster_" + std::to_string(i)) << "{";
        fs << "id" << p.id;
        fs << "count" << p.count;
        fs << "first_seen" << p.first_seen;
        fs << "last_seen" << p.last_seen;
        fs << "thumb" << p.thumb;
        int n = (int)p.embeddings.size();
        int dim = n > 0 ? (int)p.embeddings[0].size() : 0;
        cv::Mat m = cv::Mat::zeros(n, dim, CV_32F);
        for (int r = 0; r < n; ++r) {
            if ((int)p.embeddings[r].size() != dim) continue;
            memcpy(m.ptr<float>(r), p.embeddings[r].data(), sizeof(float) * dim);
        }
        fs << "embeddings" << m;
        fs << "}";
    }
    fs.release();
    return true;
}

int PendingStore::find_similar(const std::vector<float> &emb, float threshold,
                               float *best_sim) const {
    int best_i = -1;
    float best = -1.0f;
    for (size_t i = 0; i < items.size(); ++i) {
        for (const auto &e : items[i].embeddings) {
            float s = pending_cosine(emb, e);
            if (s > best) {
                best = s;
                best_i = (int)i;
            }
        }
    }
    if (best_sim) *best_sim = best < 0.0f ? 0.0f : best;
    if (best >= threshold) return best_i;
    return -1;
}
