#ifndef SERVO_DRIVER_H
#define SERVO_DRIVER_H

#include <Arduino.h>
#include <HardwareSerial.h>
#include "config.h"

// 总线舵机指令定义
namespace BusServoCmd {
    const uint8_t HEADER1 = 0x55;
    const uint8_t HEADER2 = 0x55;
    
    // 指令码
    const uint8_t CMD_MOVE_TIME_WRITE = 0x01;      // 位置控制
    const uint8_t CMD_MOVE_TIME_READ = 0x02;       // 读取位置
    const uint8_t CMD_ID_READ = 0x0E;              // 读取ID
    
    // 广播ID
    const uint8_t BROADCAST_ID = 0xFE;
}

// 舵机状态结构体
struct ServoStatus {
    int id;                     // 舵机ID
    float position;             // 当前位置 (ROS角度，弧度)
    float velocity;             // 当前速度 (ROS速度，弧度/秒)
    float effort;               // 当前力 (ROS力，Nm)
    uint16_t raw_position;      // 原始位置值 (0-1000)
    bool is_connected;          // 是否连接
    unsigned long last_update;  // 最后更新时间
};

// 总线舵机驱动类
class BusServoDriver {
public:
    /**
     * @brief 构造函数
     */
    BusServoDriver();
    
    /**
     * @brief 析构函数
     */
    ~BusServoDriver();
    
    /**
     * @brief 初始化总线舵机
     * @return true 初始化成功，false 初始化失败
     */
    bool init();
    
    /**
     * @brief 关闭总线舵机
     */
    void shutdown();
    
    /**
     * @brief 设置舵机角度
     * @param servo_id 舵机ID (1-4)
     * @param ros_angle ROS角度 (弧度，-π到π)
     * @param move_time 转动时间 (ms，默认500ms)
     * @return true 发送成功，false 发送失败
     */
    bool setServoAngle(int servo_id, float ros_angle, int move_time = BUS_SERVO_MOVE_TIME_MS);
    
    /**
     * @brief 设置所有舵机角度
     * @param ros_angles ROS角度数组 (4个元素，弧度)
     * @param move_time 转动时间 (ms，默认500ms)
     * @return true 所有舵机发送成功，false 有舵机发送失败
     */
    bool setAllServoAngles(const float ros_angles[4], int move_time = BUS_SERVO_MOVE_TIME_MS);
    
    /**
     * @brief 读取舵机当前位置
     * @param servo_id 舵机ID (1-4)
     * @return 当前位置 (ROS角度，弧度)，读取失败返回NAN
     */
    float readServoPosition(int servo_id);
    
    /**
     * @brief 读取所有舵机当前位置
     * @param positions 输出数组，存储4个舵机的位置 (ROS角度，弧度)
     * @return 成功读取的舵机数量
     */
    int readAllServoPositions(float positions[4]);
    
    /**
     * @brief 更新舵机状态 (定期调用)
     */
    void updateStatus();
    
    /**
     * @brief 获取舵机状态
     * @param servo_id 舵机ID (1-4)
     * @return 舵机状态结构体引用
     */
    const ServoStatus& getServoStatus(int servo_id) const;
    
    /**
     * @brief 获取所有舵机状态
     * @return 舵机状态数组指针
     */
    const ServoStatus* getAllServoStatus() const;
    
    /**
     * @brief 检查舵机是否连接
     * @param servo_id 舵机ID (1-4)
     * @return true 连接正常，false 连接异常
     */
    bool isServoConnected(int servo_id) const;
    
    /**
     * @brief 检查所有舵机是否连接
     * @return true 所有舵机连接正常，false 有舵机连接异常
     */
    bool areAllServosConnected() const;
    
    /**
     * @brief 获取错误信息
     * @return 错误信息字符串
     */
    const char* getErrorString() const;
    
    /**
     * @brief 清除错误状态
     */
    void clearError();
    
private:
    /**
     * @brief 计算校验和
     * @param data 数据部分 (不含帧头和校验和)
     * @param length 数据长度
     * @return 校验和字节
     */
    uint8_t calculateChecksum(const uint8_t* data, size_t length);
    
    /**
     * @brief 发送数据包
     * @param servo_id 舵机ID
     * @param cmd 指令码
     * @param params 参数字节
     * @param param_len 参数长度
     * @return true 发送成功，false 发送失败
     */
    bool sendPacket(uint8_t servo_id, uint8_t cmd, const uint8_t* params = nullptr, size_t param_len = 0);
    
    /**
     * @brief 接收数据包
     * @param timeout_ms 超时时间 (ms)
     * @param buffer 输出缓冲区
     * @param buffer_size 缓冲区大小
     * @return 接收到的数据包长度，0表示超时或错误
     */
    size_t receivePacket(uint32_t timeout_ms, uint8_t* buffer, size_t buffer_size);
    
    /**
     * @brief ROS角度转换为舵机原始值
     * @param ros_angle ROS角度 (弧度)
     * @return 舵机原始值 (0-1000)
     */
    uint16_t rosAngleToRaw(float ros_angle) const;
    
    /**
     * @brief 舵机原始值转换为ROS角度
     * @param raw_value 舵机原始值 (0-1000)
     * @return ROS角度 (弧度)
     */
    float rawToRosAngle(uint16_t raw_value) const;
    
    /**
     * @brief 验证舵机ID
     * @param servo_id 舵机ID
     * @return true ID有效，false ID无效
     */
    bool validateServoId(int servo_id) const;
    
    /**
     * @brief 获取舵机索引
     * @param servo_id 舵机ID
     * @return 数组索引 (0-3)，无效返回-1
     */
    int getServoIndex(int servo_id) const;
    
    /**
     * @brief 释放所有舵机扭矩 (掉电/拖动示教)
     */
    void unloadAllServos();
    
    /**
     * @brief 恢复所有舵机扭矩
     */
    void loadAllServos();
    
private:
    HardwareSerial* serial_;            // 串口对象
    ServoStatus servo_status_[4];       // 4个舵机状态
    unsigned long last_cmd_time_ = 0;
    char error_string_[128];            // 错误信息
    bool initialized_;                  // 是否已初始化
    unsigned long last_update_time_;    // 最后更新时间
    float last_ros_angles_[4] = {-999, -999, -999, -999};
};

// 全局舵机驱动实例
extern BusServoDriver busServoDriver;

// 兼容旧接口的函数
void initServo();

#endif // SERVO_DRIVER_H