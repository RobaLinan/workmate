#include "config.h"

// ================= WiFi 配置 =================
//char* SSID = "YOUR_WIFI_SSID";
char* SSID = "YOUR_WIFI_SSID";
char* PASS = "YOUR_WIFI_PASSWORD";
char* AGENT_IP = "192.168.1.100";
size_t AGENT_PORT = 8888;

// ================= 总线舵机配置 =================
// UART配置
const int BUS_SERVO_UART_NUM = UART_NUM_1;      // 使用UART1
const int BUS_SERVO_TX_PIN = 4;                 // GPIO4作为TX (原舵机引脚)
const int BUS_SERVO_RX_PIN = 5;                 // GPIO5作为RX
const int BUS_SERVO_BAUD_RATE = 115200;         // 总线舵机标准波特率
const int BUS_SERVO_NUM = 4;                    // 4个舵机

// 舵机ID分配
const int BUS_SERVO_ID_JOINT1 = 1;              // joint1 = ID1
const int BUS_SERVO_ID_JOINT2 = 2;              // joint2 = ID2
const int BUS_SERVO_ID_JOINT3 = 3;              // joint3 = ID3
const int BUS_SERVO_ID_JOINT4 = 4;              // joint4 = ID4

// 角度映射配置
const float BUS_SERVO_ANGLE_MIN = 0.0f;         // 舵机最小角度 (0)
const float BUS_SERVO_ANGLE_MAX = 1000.0f;      // 舵机最大角度 (1000对应240°)
const float BUS_SERVO_ANGLE_RANGE = 1000.0f;    // 舵机角度范围 (1000)
const float BUS_SERVO_DEG_PER_UNIT = 0.24f;     // 每单位对应的度数 (240°/1000 = 0.24°/单位)

// ROS角度映射
const float ROS_ANGLE_MIN = -PI;                // ROS最小角度 (-π弧度)
const float ROS_ANGLE_MAX = PI;                 // ROS最大角度 (π弧度)
const float ROS_ANGLE_RANGE = 2.0f * PI;        // ROS角度范围 (2π弧度)

// 控制参数
const int BUS_SERVO_MOVE_TIME_MS = 35;         // 默认转动时间 (ms)
// 总线协议时间参数的单位：单位值 x unit = 毫秒。幻尔总线舵机常见 20ms/单位；
// 实机动作明显过慢或过快时，按比例修改此值即可。
const float BUS_SERVO_TIME_UNIT_MS = 20.0f;
const int BUS_SERVO_READ_TIMEOUT_MS = 100;      // 读取超时时间 (ms)
const int BUS_SERVO_RETRY_COUNT = 3;            // 重试次数