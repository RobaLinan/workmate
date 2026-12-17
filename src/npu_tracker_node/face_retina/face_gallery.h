#ifndef _FACE_GALLERY_H_
#define _FACE_GALLERY_H_

#include <string>
#include <vector>

/* 本地人脸库（YAML via cv::FileStorage）
 * 每人可存多条 L2 归一化特征向量（多次录入/多帧采样）
 */
struct FaceGalleryPerson {
    std::string name;
    std::vector<std::vector<float>> embeddings;
};

class FaceGallery {
public:
    /* 读取人脸库文件；文件不存在返回 true 且人脸库为空（便于首次使用） */
    bool load(const std::string &path);

    bool save(const std::string &path) const;

    /* 录入/追加：同名则在原有人基础上追加特征（最多保留 max_embeddings 条，超出丢最旧） */
    void enroll(const std::string &name, const std::vector<std::vector<float>> &embs,
                size_t max_embeddings = 30);

    /* 删除某人；返回是否找到并删除 */
    bool forget(const std::string &name);

    /* 余弦相似度比对；返回匹配到的名字，未达阈值返回 ""；best_sim 返回最佳相似度 */
    std::string match(const std::vector<float> &emb, float threshold,
                      float *best_sim = nullptr) const;

    bool empty() const { return persons_.empty(); }
    size_t num_people() const { return persons_.size(); }
    size_t num_embeddings() const;
    const std::vector<FaceGalleryPerson> &persons() const { return persons_; }

private:
    std::vector<FaceGalleryPerson> persons_;
};

#endif  // _FACE_GALLERY_H_
