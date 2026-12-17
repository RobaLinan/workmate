#ifndef _FACE_GALLERY_H_
#define _FACE_GALLERY_H_

#include <string>
#include <vector>

/* 本地人脸库（YAML via cv::FileStorage）
 * 每人可存多条 L2 归一化特征向量（多次录入/多帧采样）+ 一张头像缩略图文件名
 * thumb 为 <faces_dir>/people/ 下的文件名（可为空）
 */
struct FaceGalleryPerson {
    std::string name;
    std::string thumb;
    std::vector<std::vector<float>> embeddings;
};

class FaceGallery {
public:
    /* 读取人脸库文件；文件不存在返回 true 且人脸库为空（便于首次使用） */
    bool load(const std::string &path);

    bool save(const std::string &path) const;

    /* 按名字查找（可修改）；找不到返回 nullptr */
    FaceGalleryPerson *find(const std::string &name);

    /* 录入/追加：同名则在原有人基础上追加特征（最多保留 max_embeddings 条，超出丢最旧）
     * thumb 非空时：新人物直接使用；已有人物仅在原来没有头像时才使用
     */
    void enroll(const std::string &name, const std::vector<std::vector<float>> &embs,
                size_t max_embeddings = 30, const std::string &thumb = "");

    /* 改名；若 new_name 已存在则把 old 的特征合并进 new（头像：new 没有则继承 old 的）
     * orphan_thumb 返回不再使用、应由调用方删除的旧头像文件名（可能为空）
     * 返回是否成功（old 不存在或名字非法返回 false）
     */
    bool rename(const std::string &old_name, const std::string &new_name,
                std::string *orphan_thumb = nullptr);

    /* 删除某人；返回是否找到并删除（调用方可用 find 先拿 thumb 再删文件） */
    bool forget(const std::string &name);

    /* 余弦相似度比对；返回匹配到的名字，未达阈值返回 ""；best_sim 返回最佳相似度 */
    std::string match(const std::vector<float> &emb, float threshold,
                      float *best_sim = nullptr) const;

    bool empty() const { return persons_.empty(); }
    size_t num_people() const { return persons_.size(); }
    size_t num_embeddings() const;
    const std::vector<FaceGalleryPerson> &persons() const { return persons_; }

    /* 按名字查头像文件名；找不到返回 "" */
    std::string thumb_of(const std::string &name) const;

private:
    std::vector<FaceGalleryPerson> persons_;
};

#endif  // _FACE_GALLERY_H_
