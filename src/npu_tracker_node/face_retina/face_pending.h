#ifndef _FACE_PENDING_H_
#define _FACE_PENDING_H_

#include <string>
#include <vector>

/* 待认领的陌生人脸聚类
 * face_retina_node 遇到不认识的人时会自动抓拍并对齐缩略图，
 * 按特征相似度把同一个人归到一个 cluster；网页端输入姓名后认领入库。
 */
struct PendingFace {
    int id = 0;
    int count = 0;                                // 累计抓拍次数
    double first_seen = 0.0;                      // unix 时间戳 [s]
    double last_seen = 0.0;
    std::string thumb;                            // 缩略图文件名（<faces_dir>/pending/ 下）
    std::vector<std::vector<float>> embeddings;   // 若干条 L2 归一化特征（供认领入库）
};

class PendingStore {
public:
    /* 读取待认领库；文件不存在返回 true 且为空 */
    bool load(const std::string &path);

    bool save(const std::string &path) const;

    /* 找到与 emb 最相似的 cluster 索引（相似度 >= threshold），找不到返回 -1 */
    int find_similar(const std::vector<float> &emb, float threshold,
                     float *best_sim = nullptr) const;

    int next_id = 1;
    std::vector<PendingFace> items;
};

#endif  // _FACE_PENDING_H_
