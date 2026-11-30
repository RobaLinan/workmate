#include "servo_driver.h"
#include "config.h"
#include <Arduino.h>

// ================= 幻尔官方隐藏指令定义 =================
const uint8_t CMD_MOVE_TIME_WAIT_WRITE = 0x07; // 预加载不执行
const uint8_t CMD_MOVE_START           = 0x0B; // 11: 同步执行
const uint8_t CMD_LOAD_UNLOAD_WRITE    = 0x1F; // 31: 扭矩开关
const uint8_t BROADCAST_ID             = 0xFE; // 254: 全局广播
// ======================================================

// 全局舵机驱动实例
BusServoDriver busServoDriver;

// ================= BusServoDriver 实现 =================

BusServoDriver::BusServoDriver()
  : serial_(nullptr), initialized_(false), last_update_time_(0) {

  error_string_[0] = '\0';

  const int servo_ids[4] = {
    BUS_SERVO_ID_JOINT1,
    BUS_SERVO_ID_JOINT2,
    BUS_SERVO_ID_JOINT3,
    BUS_SERVO_ID_JOINT4
  };

  for (int i = 0; i < 4; i++) {
    servo_status_[i].id = servo_ids[i];
    servo_status_[i].position = 0.0f;
    servo_status_[i].velocity = 0.0f;
    servo_status_[i].effort = 0.0f;
    servo_status_[i].raw_position = 500;  
    servo_status_[i].is_connected = false;
    servo_status_[i].last_update = 0;
  }
}

BusServoDriver::~BusServoDriver() {
  shutdown();
}

bool BusServoDriver::init() {
  if (initialized_) {
    return true;
  }

  if (BUS_SERVO_UART_NUM == UART_NUM_1) {
    serial_ = &Serial1;
  } else if (BUS_SERVO_UART_NUM == UART_NUM_2) {
    serial_ = &Serial2;
  } else {
    snprintf(error_string_, sizeof(error_string_), "无效的UART编号: %d", BUS_SERVO_UART_NUM);
    return false;
  }

  serial_->begin(BUS_SERVO_BAUD_RATE, SERIAL_8N1, BUS_SERVO_RX_PIN, BUS_SERVO_TX_PIN);
  serial_->setTimeout(BUS_SERVO_READ_TIMEOUT_MS);

  while (serial_->available()) {
    serial_->read();
  }

  bool all_connected = true;
  for (int i = 0; i < 4; i++) {
    uint8_t buffer[64];
    sendPacket(servo_status_[i].id, BusServoCmd::CMD_ID_READ);
    size_t len = receivePacket(BUS_SERVO_READ_TIMEOUT_MS, buffer, sizeof(buffer));

    if (len > 0 && buffer[2] == servo_status_[i].id) {
      servo_status_[i].is_connected = true;
      servo_status_[i].last_update = millis();
    } else {
      servo_status_[i].is_connected = false;
      all_connected = false;
    }
    delay(10);
  }

  initialized_ = true;
  last_update_time_ = millis();

  if (!all_connected) {
    snprintf(error_string_, sizeof(error_string_), "部分舵机连接失败，请检查接线和电源");
  }

  return true;
}

void BusServoDriver::shutdown() {
  if (serial_ && initialized_) {
    serial_->end();
  }
  initialized_ = false;
}

bool BusServoDriver::setServoAngle(int servo_id, float ros_angle, int move_time) {
  if (!initialized_) return false;
  if (!validateServoId(servo_id)) return false;

  uint16_t raw_angle = rosAngleToRaw(ros_angle);
  move_time = constrain(move_time, 0, 30000);

  uint8_t params[4];
  params[0] = raw_angle & 0xFF;         
  params[1] = (raw_angle >> 8) & 0xFF;  
  params[2] = move_time & 0xFF;         
  params[3] = (move_time >> 8) & 0xFF;  

  bool success = sendPacket(servo_id, BusServoCmd::CMD_MOVE_TIME_WRITE, params, 4);

  if (success) {
    int index = getServoIndex(servo_id);
    if (index >= 0) {
      servo_status_[index].position = ros_angle;
      servo_status_[index].raw_position = raw_angle;
      servo_status_[index].last_update = millis();
    }
  }

  return success;
}

// 👑 核心手术：4轴同步起步
bool BusServoDriver::setAllServoAngles(const float ros_angles[4], int move_time) {
  if (!initialized_) return false;

  bool all_success = true;
  bool any_servo_moved = false;

  for (int i = 0; i < 4; i++) {
    float diff = abs(ros_angles[i] - last_ros_angles_[i]);

    // 智能极小死区过滤噪音
    if (diff > 0.0001) {
      int servo_id = servo_status_[i].id;
      uint16_t raw_angle = rosAngleToRaw(ros_angles[i]);
      int constrained_time = constrain(move_time, 0, 30000);

      uint8_t params[4];
      params[0] = raw_angle & 0xFF;
      params[1] = (raw_angle >> 8) & 0xFF;
      params[2] = constrained_time & 0xFF;
      params[3] = (constrained_time >> 8) & 0xFF;

      // 👑 发送 0x07 (CMD_MOVE_TIME_WAIT_WRITE)：预加载指令，电机收到后保持静止！
      if (!sendPacket(servo_id, CMD_MOVE_TIME_WAIT_WRITE, params, 4)) {
        all_success = false;
      }

      last_ros_angles_[i] = ros_angles[i];
      any_servo_moved = true;
    }
  }

  if (!any_servo_moved) {
    return true;
  }

  // 👑 发送 0x0B (CMD_MOVE_START) 到广播ID 0xFE：全军出击！4个电机在同一微秒同步启动！
  sendPacket(BROADCAST_ID, CMD_MOVE_START, nullptr, 0);

  last_cmd_time_ = millis();
  return all_success;
}

// 👑 新增：掉电/释放扭矩 (手部拖动示教)
void BusServoDriver::unloadAllServos() {
    if (!initialized_) return;
    uint8_t param = 0; // 0 = 卸载扭矩
    sendPacket(BROADCAST_ID, CMD_LOAD_UNLOAD_WRITE, &param, 1);
}

// 👑 新增：恢复扭矩
void BusServoDriver::loadAllServos() {
    if (!initialized_) return;
    uint8_t param = 1; // 1 = 恢复扭矩
    sendPacket(BROADCAST_ID, CMD_LOAD_UNLOAD_WRITE, &param, 1);
}

float BusServoDriver::readServoPosition(int servo_id) {
  if (!initialized_) return NAN;
  if (!validateServoId(servo_id)) return NAN;

  if (!sendPacket(servo_id, BusServoCmd::CMD_MOVE_TIME_READ)) {
    return NAN;
  }

  uint8_t buffer[64];
  size_t len = receivePacket(BUS_SERVO_READ_TIMEOUT_MS, buffer, sizeof(buffer));

  if (len >= 7 && buffer[2] == servo_id) {
    uint16_t raw_position = (buffer[6] << 8) | buffer[5];
    float ros_angle = rawToRosAngle(raw_position);

    int index = getServoIndex(servo_id);
    if (index >= 0) {
      servo_status_[index].position = ros_angle;
      servo_status_[index].raw_position = raw_position;
      servo_status_[index].last_update = millis();
    }
    return ros_angle;
  }
  return NAN;
}

int BusServoDriver::readAllServoPositions(float positions[4]) {
  if (!initialized_) return 0;
  int success_count = 0;
  for (int i = 0; i < 4; i++) {
    int servo_id = servo_status_[i].id;
    float position = readServoPosition(servo_id);
    if (!isnan(position)) {
      positions[i] = position;
      success_count++;
    } else {
      positions[i] = NAN;
    }
  }
  return success_count;
}

void BusServoDriver::updateStatus() {
  if (!initialized_) return;

  unsigned long now = millis();
  // 动静分离：运动中不强占串口去读取
  if (now - last_cmd_time_ < 200) {
      return; 
  }

  if (now - last_update_time_ > 100) {  
    float positions[4];
    readAllServoPositions(positions);
    last_update_time_ = now;
  }
}

const ServoStatus& BusServoDriver::getServoStatus(int servo_id) const {
  int index = getServoIndex(servo_id);
  if (index >= 0 && index < 4) {
    return servo_status_[index];
  }
  static ServoStatus invalid_status;
  invalid_status.id = -1;
  return invalid_status;
}

const ServoStatus* BusServoDriver::getAllServoStatus() const {
  return servo_status_;
}

bool BusServoDriver::isServoConnected(int servo_id) const {
  int index = getServoIndex(servo_id);
  if (index >= 0 && index < 4) return servo_status_[index].is_connected;
  return false;
}

bool BusServoDriver::areAllServosConnected() const {
  for (int i = 0; i < 4; i++) {
    if (!servo_status_[i].is_connected) return false;
  }
  return true;
}

const char* BusServoDriver::getErrorString() const {
  return error_string_;
}

void BusServoDriver::clearError() {
  error_string_[0] = '\0';
}

uint8_t BusServoDriver::calculateChecksum(const uint8_t* data, size_t length) {
  uint8_t checksum = 0;
  for (size_t i = 0; i < length; i++) {
    checksum += data[i];
  }
  return ~checksum;
}

bool BusServoDriver::sendPacket(uint8_t servo_id, uint8_t cmd, const uint8_t* params, size_t param_len) {
  if (!serial_) return false;

  uint8_t packet[6 + param_len];  
  packet[0] = BusServoCmd::HEADER1;
  packet[1] = BusServoCmd::HEADER2;
  packet[2] = servo_id;
  packet[3] = 3 + param_len;  
  packet[4] = cmd;

  if (params && param_len > 0) {
    memcpy(&packet[5], params, param_len);
  }

  uint8_t checksum = calculateChecksum(&packet[2], 3 + param_len);
  packet[5 + param_len] = checksum;

  size_t written = serial_->write(packet, sizeof(packet));

  // 👑 核心手术：半双工总线排空延迟，绝对防阻塞！
  // 等待串口真正把数据流吐干净，防止回传错乱
  delayMicroseconds(600); 

  return written == sizeof(packet);
}

size_t BusServoDriver::receivePacket(uint32_t timeout_ms, uint8_t* buffer, size_t buffer_size) {
  if (!serial_ || !buffer || buffer_size < 6) return 0;

  unsigned long start_time = millis();
  int step = 0;  

  while (millis() - start_time < timeout_ms) {
    if (serial_->available() > 0) {
      uint8_t b = serial_->read();  

      if (step == 0 && b == BusServoCmd::HEADER1) {
        step = 1;
      } else if (step == 1 && b == BusServoCmd::HEADER2) {
        buffer[0] = BusServoCmd::HEADER1;
        buffer[1] = BusServoCmd::HEADER2;

        while (serial_->available() < 1 && millis() - start_time < timeout_ms) delay(1);
        if (serial_->available() < 1) return 0;
        buffer[2] = serial_->read();

        while (serial_->available() < 1 && millis() - start_time < timeout_ms) delay(1);
        if (serial_->available() < 1) return 0;
        uint8_t length = serial_->read();
        buffer[3] = length;

        if (length == 0 || length > 100) return 0;

        size_t remaining = length - 1;
        if (4 + remaining > buffer_size) return 0;

        size_t read_count = 0;
        while (read_count < remaining && millis() - start_time < timeout_ms) {
          if (serial_->available() > 0) {
            buffer[4 + read_count] = serial_->read();
            read_count++;
          } else {
            delay(1);
          }
        }

        if (read_count == remaining) {
          uint8_t received_checksum = buffer[2 + length];
          uint8_t calculated_checksum = calculateChecksum(&buffer[2], length);

          if (received_checksum == calculated_checksum) {
            return 3 + length; 
          }
        }
        step = 0;
      } else {
        step = 0;
        if (b == BusServoCmd::HEADER1) step = 1;  
      }
    } else {
      delay(1);
    }
  }
  return 0;  
}

uint16_t BusServoDriver::rosAngleToRaw(float ros_angle) const {
  ros_angle = constrain(ros_angle, ROS_ANGLE_MIN, ROS_ANGLE_MAX);
  float normalized = (ros_angle - ROS_ANGLE_MIN) / ROS_ANGLE_RANGE;
  uint16_t raw_value = static_cast<uint16_t>(normalized * BUS_SERVO_ANGLE_RANGE);
  return constrain(raw_value, 0, 1000);
}

float BusServoDriver::rawToRosAngle(uint16_t raw_value) const {
  raw_value = constrain(raw_value, 0, 1000);
  float normalized = static_cast<float>(raw_value) / BUS_SERVO_ANGLE_RANGE;
  float ros_angle = ROS_ANGLE_MIN + normalized * ROS_ANGLE_RANGE;
  return ros_angle;
}

bool BusServoDriver::validateServoId(int servo_id) const {
  for (int i = 0; i < 4; i++) {
    if (servo_status_[i].id == servo_id) return true;
  }
  return false;
}

int BusServoDriver::getServoIndex(int servo_id) const {
  for (int i = 0; i < 4; i++) {
    if (servo_status_[i].id == servo_id) return i;
  }
  return -1;
}

void initServo() {
  busServoDriver.init();
}