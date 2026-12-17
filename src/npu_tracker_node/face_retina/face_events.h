#ifndef _FACE_EVENTS_H_
#define _FACE_EVENTS_H_

#include <string>
#include <vector>

/* 已登记人物的“出现记录”（网页端展示最近识别历史）
 * 持久化到 <faces_dir>/events.yml
 */
struct SeenEvent {
    std::string name;
    float similarity = 0.0f;
    double ts = 0.0;  // unix 时间戳 [s]
};

class SeenLog {
public:
    /* 读取记录；文件不存在返回 true 且为空 */
    bool load(const std::string &path);

    bool save(const std::string &path) const;

    /* 追加一条记录，超过 max_events 丢最旧 */
    void add(const std::string &name, float similarity, double ts, size_t max_events = 200);

    /* 某人改名后同步历史记录里的名字 */
    void rename_person(const std::string &old_name, const std::string &new_name);

    /* 按时间顺序保存（旧 -> 新） */
    std::vector<SeenEvent> items;
};

#endif  // _FACE_EVENTS_H_
