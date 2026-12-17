#include <cmath>
#include <cstring>
#include <opencv2/opencv.hpp>
#include "face_gallery.h"

static const size_t kMaxEmbeddingsPerPerson = 30;

static float cosine_sim(const std::vector<float> &a, const std::vector<float> &b) {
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

bool FaceGallery::load(const std::string &path) {
    persons_.clear();
    cv::FileStorage fs(path, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        return true;  // 还没有库文件：空库
    }
    int n = 0;
    fs["persons"] >> n;
    for (int i = 0; i < n; ++i) {
        cv::FileNode node = fs["person_" + std::to_string(i)];
        if (node.empty()) continue;
        FaceGalleryPerson p;
        node["name"] >> p.name;
        if (!node["thumb"].empty()) node["thumb"] >> p.thumb;
        cv::Mat m;
        node["embeddings"] >> m;
        if (!m.empty() && m.type() == CV_32F && m.rows > 0) {
            int dim = m.cols;
            if (m.dims > 2) {
                m = m.reshape(1, m.size[0]);
                dim = m.cols;
            }
            for (int r = 0; r < m.rows; ++r) {
                const float *row = m.ptr<float>(r);
                std::vector<float> e(row, row + dim);
                p.embeddings.push_back(std::move(e));
            }
        }
        if (!p.name.empty() && !p.embeddings.empty()) {
            persons_.push_back(std::move(p));
        }
    }
    fs.release();
    return true;
}

bool FaceGallery::save(const std::string &path) const {
    cv::FileStorage fs(path, cv::FileStorage::WRITE);
    if (!fs.isOpened()) {
        return false;
    }
    fs << "format_version" << 2;
    fs << "persons" << (int)persons_.size();
    for (size_t i = 0; i < persons_.size(); ++i) {
        const FaceGalleryPerson &p = persons_[i];
        fs << ("person_" + std::to_string(i)) << "{";
        fs << "name" << p.name;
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

FaceGalleryPerson *FaceGallery::find(const std::string &name) {
    for (auto &p : persons_) {
        if (p.name == name) return &p;
    }
    return nullptr;
}

void FaceGallery::enroll(const std::string &name,
                         const std::vector<std::vector<float>> &embs,
                         size_t max_embeddings, const std::string &thumb) {
    if (name.empty() || embs.empty()) return;
    for (auto &p : persons_) {
        if (p.name == name) {
            p.embeddings.insert(p.embeddings.end(), embs.begin(), embs.end());
            if (p.embeddings.size() > max_embeddings) {
                p.embeddings.erase(p.embeddings.begin(),
                                   p.embeddings.begin() + (p.embeddings.size() - max_embeddings));
            }
            if (p.thumb.empty() && !thumb.empty()) p.thumb = thumb;
            return;
        }
    }
    FaceGalleryPerson p;
    p.name = name;
    p.thumb = thumb;
    p.embeddings = embs;
    if (p.embeddings.size() > max_embeddings) {
        p.embeddings.erase(p.embeddings.begin(),
                           p.embeddings.begin() + (p.embeddings.size() - max_embeddings));
    }
    persons_.push_back(std::move(p));
}

bool FaceGallery::rename(const std::string &old_name, const std::string &new_name,
                         std::string *orphan_thumb) {
    if (orphan_thumb) orphan_thumb->clear();
    if (old_name.empty() || new_name.empty() || old_name == new_name) return false;

    size_t old_idx = persons_.size();
    for (size_t i = 0; i < persons_.size(); ++i) {
        if (persons_[i].name == old_name) {
            old_idx = i;
            break;
        }
    }
    if (old_idx == persons_.size()) return false;

    size_t new_idx = persons_.size();
    for (size_t i = 0; i < persons_.size(); ++i) {
        if (i != old_idx && persons_[i].name == new_name) {
            new_idx = i;
            break;
        }
    }
    if (new_idx < persons_.size()) {
        // 新名字已存在：合并到已有的人
        FaceGalleryPerson &src = persons_[old_idx];
        FaceGalleryPerson &dst = persons_[new_idx];
        dst.embeddings.insert(dst.embeddings.end(), src.embeddings.begin(), src.embeddings.end());
        if (dst.embeddings.size() > kMaxEmbeddingsPerPerson) {
            dst.embeddings.erase(dst.embeddings.begin(),
                                 dst.embeddings.begin() + (dst.embeddings.size() - kMaxEmbeddingsPerPerson));
        }
        if (dst.thumb.empty() && !src.thumb.empty()) {
            dst.thumb = src.thumb;
            src.thumb.clear();
        }
        if (!src.thumb.empty() && orphan_thumb) *orphan_thumb = src.thumb;
        persons_.erase(persons_.begin() + (long)old_idx);
    } else {
        persons_[old_idx].name = new_name;
    }
    return true;
}

bool FaceGallery::forget(const std::string &name) {
    for (size_t i = 0; i < persons_.size(); ++i) {
        if (persons_[i].name == name) {
            persons_.erase(persons_.begin() + i);
            return true;
        }
    }
    return false;
}

std::string FaceGallery::match(const std::vector<float> &emb, float threshold,
                               float *best_sim) const {
    float best = -1.0f;
    std::string best_name;
    for (const auto &p : persons_) {
        for (const auto &e : p.embeddings) {
            float s = cosine_sim(emb, e);
            if (s > best) {
                best = s;
                best_name = p.name;
            }
        }
    }
    if (best_sim) *best_sim = best < 0.0f ? 0.0f : best;
    if (best >= threshold) return best_name;
    return std::string();
}

std::string FaceGallery::thumb_of(const std::string &name) const {
    for (const auto &p : persons_) {
        if (p.name == name) return p.thumb;
    }
    return "";
}

size_t FaceGallery::num_embeddings() const {
    size_t n = 0;
    for (const auto &p : persons_) n += p.embeddings.size();
    return n;
}
