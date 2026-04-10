#ifndef ROBOT_DATA_H
#define ROBOT_DATA_H

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

// 共享数据结构 - 简化版本
struct SharedData {
    // 舵机状态
    float joint_positions[4] = {0.0, 0.0, 0.0, 0.0};  // 4个关节的当前位置 (弧度)
    float joint_velocities[4] = {0.0, 0.0, 0.0, 0.0}; // 4个关节的当前速度 (弧度/秒)
    float joint_efforts[4] = {0.0, 0.0, 0.0, 0.0};    // 4个关节的当前力 (Nm)
    
    // 目标关节位置
    float target_joint_positions[4] = {0.0, 0.0, 0.0, 0.0};
    
    // LED状态
    int led_mode = 0;  // LED模式指示
};

// 全局变量声明
extern SharedData robotData;
extern SemaphoreHandle_t dataMutex;

// micro-ROS 状态枚举
enum UrosState {
    WAITING_AGENT,
    AGENT_AVAILABLE,
    AGENT_CONNECTED,
    AGENT_DISCONNECTED
};

extern UrosState uros_state;

#endif // ROBOT_DATA_H