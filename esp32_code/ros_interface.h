#ifndef ROS_INTERFACE_H
#define ROS_INTERFACE_H

#include <Arduino.h>
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <sensor_msgs/msg/joint_state.h>
#include "robot_data.h"
#include "servo_driver.h"

// ROS 实体声明
extern rcl_publisher_t joint_states_pub;      // 关节状态发布者
extern rcl_subscription_t joint_commands_sub; // 关节命令订阅者

// ROS 消息声明
extern sensor_msgs__msg__JointState joint_states_msg;    // 关节状态消息
extern sensor_msgs__msg__JointState joint_commands_msg;  // 关节命令消息

extern rclc_executor_t executor;
extern rclc_support_t support;
extern rcl_allocator_t allocator;
extern rcl_node_t node;
extern rcl_timer_t timer;

// 函数声明
bool create_entities();
void destroy_entities();
void timer_callback(rcl_timer_t * timer, int64_t last_call_time);
void joint_commands_callback(const void * msgin);  // 关节命令回调

#endif // ROS_INTERFACE_H