#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// ================= 传输层配置 =================
// false = 使用 WiFi 传数据, true = 使用 USB串口 传数据
// 注意：即使设为 true，WiFi 依然会启动用于 OTA
#define USE_SERIAL_TRANSPORT true

#define UART_NUM_1 1
#define UART_NUM_2 2

// =====UART_NUM_1== LED 配置 =================
#define LED_PIN 8          // ESP32-S3 DevKit 自带灯珠通常是 48 或 38，外接请改这里
#define LED_COUNT 7         // 灯珠数量，如果是灯环改为 8, 12, 16 等
#define BRIGHTNESS 50       // 亮度 (0-255)

// ================= WiFi 配置 =================
// WiFi 配置 (OTA 和 micro-ROS 共用)
extern char* SSID;
extern char* PASS;
extern char* AGENT_IP;      // 电脑/树莓派 IP (仅 WiFi 模式需要)
extern size_t AGENT_PORT;

// ================= 总线舵机配置 =================
// 总线舵机协议配置
extern const int BUS_SERVO_UART_NUM;      // UART端口号 (UART_NUM_1 或 UART_NUM_2)
extern const int BUS_SERVO_TX_PIN;        // 发送引脚
extern const int BUS_SERVO_RX_PIN;        // 接收引脚
extern const int BUS_SERVO_BAUD_RATE;     // 波特率 (115200)
extern const int BUS_SERVO_NUM;           // 舵机数量 (4个)

// 舵机ID分配
extern const int BUS_SERVO_ID_JOINT1;     // joint1 = ID1
extern const int BUS_SERVO_ID_JOINT2;     // joint2 = ID2
extern const int BUS_SERVO_ID_JOINT3;     // joint3 = ID3
extern const int BUS_SERVO_ID_JOINT4;     // joint4 = ID4

// 角度映射配置
extern const float BUS_SERVO_ANGLE_MIN;   // 舵机最小角度 (0)
extern const float BUS_SERVO_ANGLE_MAX;   // 舵机最大角度 (1000对应240°)
extern const float BUS_SERVO_ANGLE_RANGE; // 舵机角度范围 (1000)
extern const float BUS_SERVO_DEG_PER_UNIT; // 每单位对应的度数 (240°/1000 = 0.24°/单位)

// ROS角度映射
extern const float ROS_ANGLE_MIN;         // ROS最小角度 (-π弧度)
extern const float ROS_ANGLE_MAX;         // ROS最大角度 (π弧度)
extern const float ROS_ANGLE_RANGE;       // ROS角度范围 (2π弧度)

// 控制参数
extern const int BUS_SERVO_MOVE_TIME_MS;  // 默认转动时间 (ms)
extern const float BUS_SERVO_TIME_UNIT_MS; // 总线协议时间参数单位 (ms/单位)，需实测校准
extern const int BUS_SERVO_READ_TIMEOUT_MS; // 读取超时时间 (ms)
extern const int BUS_SERVO_RETRY_COUNT;   // 重试次数

#endif // CONFIG_H