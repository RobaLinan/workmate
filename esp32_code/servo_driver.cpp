#include "servo_driver.h"
#include "config.h"
#include <Arduino.h>

// 全局舵机驱动实例
BusServoDriver busServoDriver;

// ================= BusServoDriver 实现 =================

BusServoDriver::BusServoDriver() 
    : serial_(nullptr)
    , initialized_(false)
    , last_update_time_(0) {
    
    // 初始化错误信息
    error_string_[0] = '\0';
    
    // 初始化舵机状态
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
        servo_status_[i].raw_position = 500;  // 中间位置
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
    
    // 创建串口对象
    if (BUS_SERVO_UART_NUM == UART_NUM_1) {
        serial_ = &Serial1;
    } else if (BUS_SERVO_UART_NUM == UART_NUM_2) {
        serial_ = &Serial2;
    } else {
        snprintf(error_string_, sizeof(error_string_), 
                 "无效的UART编号: %d", BUS_SERVO_UART_NUM);
        return false;
    }
    
    // 初始化串口
    serial_->begin(BUS_SERVO_BAUD_RATE, SERIAL_8N1, BUS_SERVO_RX_PIN, BUS_SERVO_TX_PIN);
    serial_->setTimeout(BUS_SERVO_READ_TIMEOUT_MS);
    
    // 清空串口缓冲区
    while (serial_->available()) {
        serial_->read();
    }
    
    // 测试连接所有舵机
    bool all_connected = true;
    for (int i = 0; i < 4; i++) {
        // 尝试读取舵机ID来测试连接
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
        
        // 短暂延迟，避免总线冲突
        delay(10);
    }
    
    initialized_ = true;
    last_update_time_ = millis();
    
    if (!all_connected) {
        snprintf(error_string_, sizeof(error_string_), 
                 "部分舵机连接失败，请检查接线和电源");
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
    if (!initialized_) {
        snprintf(error_string_, sizeof(error_string_), "舵机驱动未初始化");
        return false;
    }
    
    if (!validateServoId(servo_id)) {
        snprintf(error_string_, sizeof(error_string_), "无效的舵机ID: %d", servo_id);
        return false;
    }
    
    // 转换ROS角度为舵机原始值
    uint16_t raw_angle = rosAngleToRaw(ros_angle);
    
    // 限制转动时间
    move_time = constrain(move_time, 0, 30000);
    
    // 构建参数: [位置低8位, 位置高8位, 时间低8位, 时间高8位]
    uint8_t params[4];
    params[0] = raw_angle & 0xFF;          // 位置低8位
    params[1] = (raw_angle >> 8) & 0xFF;   // 位置高8位
    params[2] = move_time & 0xFF;          // 时间低8位
    params[3] = (move_time >> 8) & 0xFF;   // 时间高8位
    
    // 发送指令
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

bool BusServoDriver::setAllServoAngles(const float ros_angles[4], int move_time) {
    if (!initialized_) return false;
    
    bool need_update = false;
    // 检查新的指令和上一次的指令差值大不大
    for (int i = 0; i < 4; i++) {
        // 0.002 弧度大约是 0.11 度。如果变化小于这个值，我们就认为它没动
        if (abs(ros_angles[i] - last_ros_angles_[i]) > 0.002) {
            need_update = true;
            break;
        }
    }
    
    // 如果位置几乎没变（比如到达终点了，ROS 还在发相同的坐标）
    // 直接返回成功，不再向总线发送写指令！让舵机按照内部 PID 自己稳住！
    if (!need_update) {
        return true; 
    }

    bool all_success = true;
    for (int i = 0; i < 4; i++) {
        int servo_id = servo_status_[i].id;
        if (!setServoAngle(servo_id, ros_angles[i], move_time)) {
            all_success = false;
        }
        last_ros_angles_[i] = ros_angles[i]; // 更新记录
        delayMicroseconds(200); // 你的防重启错峰
    }
    return all_success;
}
/*
bool BusServoDriver::setAllServoAngles(const float ros_angles[4], int move_time) {
    if (!initialized_) {
        snprintf(error_string_, sizeof(error_string_), "舵机驱动未初始化");
        return false;
    }
    
    bool all_success = true;
    
    // 依次设置每个舵机
    for (int i = 0; i < 4; i++) {
        int servo_id = servo_status_[i].id;
        if (!setServoAngle(servo_id, ros_angles[i], move_time)) {
            all_success = false;
        }
        delayMicroseconds(200);
        //delay(5);  // 短暂延迟，避免总线冲突
    }
    
    return all_success;
}
*/

float BusServoDriver::readServoPosition(int servo_id) {
    if (!initialized_) {
        snprintf(error_string_, sizeof(error_string_), "舵机驱动未初始化");
        return NAN;
    }
    
    if (!validateServoId(servo_id)) {
        snprintf(error_string_, sizeof(error_string_), "无效的舵机ID: %d", servo_id);
        return NAN;
    }
    
    // 发送读取位置指令
    if (!sendPacket(servo_id, BusServoCmd::CMD_MOVE_TIME_READ)) {
        return NAN;
    }
    
    // 接收响应
    uint8_t buffer[64];
    size_t len = receivePacket(BUS_SERVO_READ_TIMEOUT_MS, buffer, sizeof(buffer));
    
    if (len >= 7 && buffer[2] == servo_id) {
        // 解析位置数据
        // buffer[0]=0x55, buffer[1]=0x55, buffer[2]=ID, buffer[3]=Length(7)
        // buffer[4]=Cmd(0x02), buffer[5]=angleL, buffer[6]=angleH, buffer[7]=timeL, buffer[8]=timeH
        uint16_t raw_position = (buffer[6] << 8) | buffer[5];
        
        // 转换为ROS角度
        float ros_angle = rawToRosAngle(raw_position);
        
        // 更新状态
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
    if (!initialized_) {
        snprintf(error_string_, sizeof(error_string_), "舵机驱动未初始化");
        return 0;
    }
    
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
        
        delay(5);  // 短暂延迟，避免总线冲突
    }
    
    return success_count;
}

void BusServoDriver::updateStatus() {
    if (!initialized_) {
        return;
    }
    
    unsigned long now = millis();
    
    // 定期读取所有舵机位置
    if (now - last_update_time_ > 100) {  // 每100ms更新一次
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
    
    // 返回一个无效状态
    static ServoStatus invalid_status;
    invalid_status.id = -1;
    return invalid_status;
}

const ServoStatus* BusServoDriver::getAllServoStatus() const {
    return servo_status_;
}

bool BusServoDriver::isServoConnected(int servo_id) const {
    int index = getServoIndex(servo_id);
    if (index >= 0 && index < 4) {
        return servo_status_[index].is_connected;
    }
    return false;
}

bool BusServoDriver::areAllServosConnected() const {
    for (int i = 0; i < 4; i++) {
        if (!servo_status_[i].is_connected) {
            return false;
        }
    }
    return true;
}

const char* BusServoDriver::getErrorString() const {
    return error_string_;
}

void BusServoDriver::clearError() {
    error_string_[0] = '\0';
}

// ================= 私有方法 =================

uint8_t BusServoDriver::calculateChecksum(const uint8_t* data, size_t length) {
    uint8_t checksum = 0;
    for (size_t i = 0; i < length; i++) {
        checksum += data[i];
    }
    return ~checksum;
}

bool BusServoDriver::sendPacket(uint8_t servo_id, uint8_t cmd, const uint8_t* params, size_t param_len) {
    if (!serial_) {
        return false;
    }
    
    // 构建数据包
    uint8_t packet[6 + param_len];  // 帧头(2) + ID(1) + 长度(1) + 指令(1) + 参数 + 校验和(1)
    
    packet[0] = BusServoCmd::HEADER1;
    packet[1] = BusServoCmd::HEADER2;
    packet[2] = servo_id;
    packet[3] = 3 + param_len;  // 长度 = ID(1) + Length(1) + Cmd(1) + 参数长度
    packet[4] = cmd;
    
    // 复制参数
    if (params && param_len > 0) {
        memcpy(&packet[5], params, param_len);
    }
    
    // 计算校验和：校验的数据是从 ID 开始，总共包含 3 + param_len 个字节
    uint8_t checksum = calculateChecksum(&packet[2], 3 + param_len);
    packet[5 + param_len] = checksum;
    
    // 发送数据包
    size_t written = serial_->write(packet, sizeof(packet));
    
    return written == sizeof(packet);
}

size_t BusServoDriver::receivePacket(uint32_t timeout_ms, uint8_t* buffer, size_t buffer_size) {
    if (!serial_ || !buffer || buffer_size < 6) return 0;
    
    unsigned long start_time = millis();
    int step = 0; // 0: 找第一个 0x55, 1: 找第二个 0x55
    
    while (millis() - start_time < timeout_ms) {
        if (serial_->available() > 0) {
            uint8_t b = serial_->read(); // 极其关键：一次只拿 1 个字节，绝不错位
            
            if (step == 0 && b == BusServoCmd::HEADER1) {
                step = 1;
            } else if (step == 1 && b == BusServoCmd::HEADER2) {
                // 完美锁定了两个 0x55 帧头
                buffer[0] = BusServoCmd::HEADER1;
                buffer[1] = BusServoCmd::HEADER2;
                
                // 读取 ID
                while(serial_->available() < 1 && millis() - start_time < timeout_ms) delay(1);
                if(serial_->available() < 1) return 0;
                buffer[2] = serial_->read();
                
                // 读取 长度
                while(serial_->available() < 1 && millis() - start_time < timeout_ms) delay(1);
                if(serial_->available() < 1) return 0;
                uint8_t length = serial_->read();
                buffer[3] = length;
                
                if (length == 0 || length > 100) return 0;
                
                // 读取剩余数据 (Cmd + Params + Checksum) = length - 1 字节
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
                    // 校验和正好在数组的 buffer[2 + length] 索引处
                    uint8_t received_checksum = buffer[2 + length];
                    uint8_t calculated_checksum = calculateChecksum(&buffer[2], length);
                    
                    if (received_checksum == calculated_checksum) {
                        return 3 + length; // 成功解析完整包！
                    }
                }
                
                // 如果走到这里，说明包残缺或校验失败。重置状态机，不要死等！
                step = 0; 
            } else {
                // 不是合法的帧头，丢弃当前字节，继续找
                step = 0;
                if (b == BusServoCmd::HEADER1) step = 1; // 顺手牵羊判断一下是不是恰好是一个新包的开头
            }
        } else {
            delay(1);
        }
    }
    
    return 0; // 超过 timeout_ms，无奈放弃
}
/*
size_t BusServoDriver::receivePacket(uint32_t timeout_ms, uint8_t* buffer, size_t buffer_size) {
    if (!serial_ || !buffer || buffer_size < 6) return 0;
    
    unsigned long start_time = millis();
    int state = 0;
    
    // 逐字节查找帧头，防止被干扰字节错位
    while (millis() - start_time < timeout_ms) {
        if (serial_->available() > 0) {
            uint8_t c = serial_->read();
            if (state == 0 && c == BusServoCmd::HEADER1) {
                buffer[0] = c;
                state = 1;
            } else if (state == 1) {
                if (c == BusServoCmd::HEADER2) {
                    buffer[1] = c;
                    // --- 成功捕获双帧头 ---
                    
                    // 1. 读取ID
                    while (serial_->available() < 1 && millis() - start_time < timeout_ms) { delay(1); }
                    if (serial_->available() < 1) return 0;
                    buffer[2] = serial_->read();
                    
                    // 2. 读取长度
                    while (serial_->available() < 1 && millis() - start_time < timeout_ms) { delay(1); }
                    if (serial_->available() < 1) return 0;
                    uint8_t length = serial_->read();
                    buffer[3] = length;
                    
                    if (length == 0 || length > 100) return 0; 
                    
                    // 3. 读取剩余数据 (length - 1 个字节)
                    size_t remaining = length - 1;  
                    if (4 + remaining > buffer_size) return 0; 
                    
                    size_t read_count = 0;
                    while (read_count < remaining && millis() - start_time < timeout_ms) {
                        if (serial_->available() > 0) {
                            buffer[4 + read_count] = serial_->read();
                            read_count++;
                        } else { delay(1); }
                    }
                    
                    // 4. 验证校验和
                    if (read_count == remaining) {
                        uint8_t received_checksum = buffer[2 + length];
                        uint8_t calculated_checksum = calculateChecksum(&buffer[2], length);  
                        if (received_checksum == calculated_checksum) {
                            return 3 + length; // 返回实际总包长
                        }
                    }
                    return 0; // 校验失败
                } else if (c == BusServoCmd::HEADER1) {
                    state = 1; // 容错处理：比如遇到 55 55 55 的情况
                } else {
                    state = 0; // 匹配失败，重新找第一个55
                }
            }
        } else {
            delay(1);
        }
    }
    return 0;
}



size_t BusServoDriver::receivePacket(uint32_t timeout_ms, uint8_t* buffer, size_t buffer_size) {
    if (!serial_ || !buffer || buffer_size < 6) {
        return 0;
    }
    
    unsigned long start_time = millis();
    
    // 等待帧头
    while (millis() - start_time < timeout_ms) {
        if (serial_->available() >= 2) {
            uint8_t header1 = serial_->read();
            uint8_t header2 = serial_->read();
            
            if (header1 == BusServoCmd::HEADER1 && header2 == BusServoCmd::HEADER2) {
                buffer[0] = header1;
                buffer[1] = header2;
                
                // 读取ID
                while (serial_->available() < 1 && millis() - start_time < timeout_ms) {
                    delay(1);
                }
                if (serial_->available() < 1) return 0;
                buffer[2] = serial_->read();
                
                // 读取长度
                while (serial_->available() < 1 && millis() - start_time < timeout_ms) {
                    delay(1);
                }
                if (serial_->available() < 1) return 0;
                uint8_t length = serial_->read();
                buffer[3] = length;
                
                if (length == 0 || length > 100) {
                    return 0;  // 无效长度
                }
                
                // 读取剩余数据
                // 此时已经读取了: Header1, Header2, ID, Length 共4个字节
                // 根据新协议，总包长 = length + 3 (包含头和校验)
                // 所以剩余要读取的字节数 = (length + 3) - 4 = length - 1
                size_t remaining = length - 1;  
                
                if (4 + remaining > buffer_size) {
                    return 0;  // 缓冲区太小
                }
                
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
                    // 验证校验和
                    // 根据数组排列，校验和恰好在 buffer[2 + length] 的位置
                    uint8_t received_checksum = buffer[2 + length];
                    
                    // 参与计算校验和的数据有 length 个字节 (从 ID 开始)
                    uint8_t calculated_checksum = calculateChecksum(&buffer[2], length);  
                    
                    if (received_checksum == calculated_checksum) {
                        return 3 + length;  // 返回实际收到的总包长
                    }
                }
                
                return 0;
            }
        }
        delay(1);
    }
    
    return 0;
}
*/

uint16_t BusServoDriver::rosAngleToRaw(float ros_angle) const {
    // 限制角度范围
    ros_angle = constrain(ros_angle, ROS_ANGLE_MIN, ROS_ANGLE_MAX);
    
    // 将ROS角度(-π到π)映射到舵机原始值(0-1000)
    float normalized = (ros_angle - ROS_ANGLE_MIN) / ROS_ANGLE_RANGE;
    uint16_t raw_value = static_cast<uint16_t>(normalized * BUS_SERVO_ANGLE_RANGE);
    
    // 限制在有效范围内
    return constrain(raw_value, 0, 1000);
}

float BusServoDriver::rawToRosAngle(uint16_t raw_value) const {
    // 限制原始值范围
    raw_value = constrain(raw_value, 0, 1000);
    
    // 将舵机原始值(0-1000)映射到ROS角度(-π到π)
    float normalized = static_cast<float>(raw_value) / BUS_SERVO_ANGLE_RANGE;
    float ros_angle = ROS_ANGLE_MIN + normalized * ROS_ANGLE_RANGE;
    
    return ros_angle;
}

bool BusServoDriver::validateServoId(int servo_id) const {
    for (int i = 0; i < 4; i++) {
        if (servo_status_[i].id == servo_id) {
            return true;
        }
    }
    return false;
}

int BusServoDriver::getServoIndex(int servo_id) const {
    for (int i = 0; i < 4; i++) {
        if (servo_status_[i].id == servo_id) {
            return i;
        }
    }
    return -1;
}

// ================= 兼容旧接口 =================

void initServo() {
    busServoDriver.init();
}