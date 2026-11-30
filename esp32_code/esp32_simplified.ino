/**
 * @file esp32_simplified.ino
 * @brief ESP32-S3 Micro-ROS 简化版本 - 4轴总线舵机控制器
 * 
 * 功能：
 * 1. 4个总线舵机控制（4轴机器人关节）
 * 2. LED灯带状态指示
 * 3. ROS接口（joint_commands订阅/joint_states发布）
 * 4. 基础框架（状态机、看门狗、OTA）
 * 
 * 移除的功能：
 * 1. 电机驱动
 * 2. 编码器相关代码
 * 3. IMU传感器
 * 4. 车灯控制
 * 5. 里程计计算
 * 6. 所有与电机/移动相关的ROS话题
 */

#include <Arduino.h>
#include <micro_ros_arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>

// 项目头文件
#include "config.h"
#include "robot_data.h"
#include "ros_interface.h"
//#include "led_status.h"
#include "servo_driver.h"

// 软件看门狗时间戳
static unsigned long last_watchdog_feed = 0;
static const unsigned long WATCHDOG_TIMEOUT_MS = 10000;  // 30秒超时

// 状态机日志打印间隔
static unsigned long last_state_log = 0;
static const unsigned long STATE_LOG_INTERVAL_MS = 5000;  // 5秒打印一次状态
static int ping_fail_count = 0;

void setup() {
  Serial.begin(460800);

  delay(500);

  Serial.println("\n\n========================================");
  Serial.println("ESP32-S3 4轴舵机控制器 - 简化版本");
  Serial.println("========================================\n");

  // 1. 创建数据互斥锁
  dataMutex = xSemaphoreCreateMutex();
  if (dataMutex == NULL) {
    while (1) delay(100);  // 死循环等待重启
  }

  // 2. 初始化总线舵机
  initServo();

  // 检查舵机连接状态
  if (busServoDriver.areAllServosConnected()) {
    ;
  } else {
    ;
  }

  // 3. 启动 WiFi 和 OTA
  WiFi.begin(SSID, PASS);
  //while (WiFi.status() != WL_CONNECTED) {
  delay(1500);
  //}
  ArduinoOTA.setHostname("ESP32-S3-Servo");
  ArduinoOTA.begin();
  Serial.println("WiFi\n");

  // 4. 配置 micro-ROS 传输层
  if (USE_SERIAL_TRANSPORT) {
    set_microros_transports();
  } else {
    set_microros_wifi_transports(SSID, PASS, AGENT_IP, AGENT_PORT);
  }

  // 5. LED 初始化
  //initLED();

  // 初始化状态
  uros_state = WAITING_AGENT;
  last_watchdog_feed = millis();
}

void loop() {
  unsigned long now = millis();

  // ===== 1. 必须时刻处理 OTA =====
  ArduinoOTA.handle();

  // ===== 2. 更新 LED 状态 =====
  //update_led_status(uros_state);

  // ===== 3. 软件看门狗 =====
  // 如果3秒内没有喂狗，说明状态机卡死，自动重启
  if (now - last_watchdog_feed > WATCHDOG_TIMEOUT_MS) {
    delay(100);
    ESP.restart();
  }

  // ===== 4. WiFi 模式断线检查 =====
  if (!USE_SERIAL_TRANSPORT && WiFi.status() != WL_CONNECTED) {
    //strip.fill(strip.Color(128, 0, 128));  // 紫色表示WiFi断线
    //strip.show();
    delay(100);
    return;
  }

  // ===== 5. Micro-ROS 状态机 =====
  switch (uros_state) {
    case WAITING_AGENT:
    {
      //last_watchdog_feed = now;
      // 尝试 Ping Agent
      if (rmw_uros_ping_agent(100, 1) == RCL_RET_OK) {
        uros_state = AGENT_AVAILABLE;
      } else {
        // 每5秒打印一次等待日志
        if (now - last_state_log > STATE_LOG_INTERVAL_MS) {
          last_state_log = now;
        }
        delay(250);
      }
      break;
    }

    case AGENT_AVAILABLE:
      //last_watchdog_feed = now;
      // Agent 在线，尝试创建实体
      if (create_entities()) {
        uros_state = AGENT_CONNECTED;
      } else {
        destroy_entities();
        uros_state = WAITING_AGENT;
        delay(1000);
      }
      break;

    case AGENT_CONNECTED:
      {
        // 正常运行 - 喂狗
        last_watchdog_feed = now;

        // 检查Agent是否还在
        rcl_ret_t rc = rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
        if (rc != RCL_RET_OK && rc != RCL_RET_TIMEOUT) {
          uros_state = AGENT_DISCONNECTED;
        }

        // 2. 降级查岗频率：每 2000 毫秒 (2秒) 确认一次 Agent 存活即可
        static unsigned long last_ping_time = 0;
        if (now - last_ping_time > 2000) {
          if (rmw_uros_ping_agent(100, 1) != RCL_RET_OK) {
            ping_fail_count++;
            if (ping_fail_count >= 3) {
              uros_state = AGENT_DISCONNECTED;
              ping_fail_count = 0;
            }
          } else {
            ping_fail_count = 0;  // 成功一次就清零
          }
          last_ping_time = now;
        }
        break;
      }

    case AGENT_DISCONNECTED:
      // 断连处理
      //strip.fill(strip.Color(255, 0, 0));  // 亮起常亮红灯
      //strip.show();
      destroy_entities();
      uros_state = WAITING_AGENT;

      // 喂一口狗，因为我们已经处理了异常，不需要它物理自尽
      last_watchdog_feed = now;

      delay(1000);  // 稍微冷静一下再重连
      break;

    default:
      uros_state = AGENT_DISCONNECTED;
      break;
  }
}
