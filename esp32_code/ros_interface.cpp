/**
 * @file ros_interface.cpp
 * @brief Micro-ROS 接口实现 - 简化版本
 * 
 * 只保留关节状态发布和关节命令订阅功能
 */

#include "ros_interface.h"
#include "config.h"

// ROS 实体定义
rcl_publisher_t joint_states_pub;      // 关节状态发布者
rcl_subscription_t joint_commands_sub; // 关节命令订阅者

sensor_msgs__msg__JointState joint_states_msg;    // 关节状态消息
sensor_msgs__msg__JointState joint_commands_msg;  // 关节命令消息

rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t timer;

// ================= 实体创建 =================
bool create_entities() {
    allocator = rcl_get_default_allocator();

    // 1. 初始化 Support
    rcl_ret_t rc = rclc_support_init(&support, 0, NULL, &allocator);
    if (rc != RCL_RET_OK) {
        return false;
    }

    // 2. 创建节点
    rc = rclc_node_init_default(&node, "esp32_servo_controller", "", &support);
    if (rc != RCL_RET_OK) {
        return false;
    }

    // 3. 创建发布者 (Joint States)
    rc = rclc_publisher_init_best_effort(&joint_states_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState), "esp_joint_states");
    if (rc != RCL_RET_OK) {
        return false;
    }

    // 4. 创建订阅者 (Joint Commands)
    rc = rclc_subscription_init_best_effort(&joint_commands_sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState), "joint_commands");
    if (rc != RCL_RET_OK) {
        return false;
    }

    // 5. 创建定时器 (50ms周期)
    rc = rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(50), timer_callback);
    if (rc != RCL_RET_OK) {
        return false;
    }

    // 6. 创建执行器 (3个句柄: timer + subscription + publisher)
    rc = rclc_executor_init(&executor, &support.context, 3, &allocator);
    if (rc != RCL_RET_OK) {
        return false;
    }

    // 7. 添加到执行器
    rc = rclc_executor_add_timer(&executor, &timer);
    if (rc != RCL_RET_OK) {
        return false;
    }

    rc = rclc_executor_add_subscription(&executor, &joint_commands_sub, &joint_commands_msg,
        &joint_commands_callback, ON_NEW_DATA);
    if (rc != RCL_RET_OK) {
        return false;
    }

    // 8. 初始化消息
    joint_states_msg.name.size = 4;
    joint_states_msg.name.data = (rosidl_runtime_c__String*)malloc(4 * sizeof(rosidl_runtime_c__String));
    joint_states_msg.position.size = 4;
    joint_states_msg.position.data = (double*)malloc(4 * sizeof(double));
    joint_states_msg.velocity.size = 4;
    joint_states_msg.velocity.data = (double*)malloc(4 * sizeof(double));
    joint_states_msg.effort.size = 4;
    joint_states_msg.effort.data = (double*)malloc(4 * sizeof(double));
    
    // 设置关节名称
    for (int i = 0; i < 4; i++) {
        char joint_name[16];
        snprintf(joint_name, sizeof(joint_name), "joint%d", i+1);
        joint_states_msg.name.data[i].data = (char*)malloc(strlen(joint_name) + 1);
        strcpy(joint_states_msg.name.data[i].data, joint_name);
        joint_states_msg.name.data[i].size = strlen(joint_name);
        joint_states_msg.name.data[i].capacity = strlen(joint_name) + 1;
    }

    // 初始化关节命令消息
    joint_commands_msg.name.size = 4;
    joint_commands_msg.name.capacity = 4;
    joint_commands_msg.name.data = (rosidl_runtime_c__String*)malloc(4 * sizeof(rosidl_runtime_c__String));
    joint_commands_msg.position.size = 4;
    joint_commands_msg.position.capacity = 4;
    joint_commands_msg.position.data = (double*)malloc(4 * sizeof(double));
    
    // 设置关节命令消息的关节名称
    for (int i = 0; i < 4; i++) {
        char joint_name[16];
        snprintf(joint_name, sizeof(joint_name), "joint%d", i+1);
        joint_commands_msg.name.data[i].data = (char*)malloc(strlen(joint_name) + 1);
        strcpy(joint_commands_msg.name.data[i].data, joint_name);
        joint_commands_msg.name.data[i].size = strlen(joint_name);
        joint_commands_msg.name.data[i].capacity = strlen(joint_name) + 1;
        
        // 初始化位置为0
        joint_commands_msg.position.data[i] = 0.0;
    }

    return true;
}

// ================= 实体销毁 =================
void destroy_entities() {
    rmw_context_t * rmw_context = rcl_context_get_rmw_context(&support.context);
    if (rmw_context != NULL) {
        (void) rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);
    }

    rclc_executor_fini(&executor);
    rcl_timer_fini(&timer);
    rcl_subscription_fini(&joint_commands_sub, &node);
    rcl_publisher_fini(&joint_states_pub, &node);
    rcl_node_fini(&node);
    rclc_support_fini(&support);
}

// ================= 定时器回调 =================
void timer_callback(rcl_timer_t * timer, int64_t last_call_time) {
    (void)last_call_time;
    
    if (timer != NULL) {
        // 更新舵机状态
        busServoDriver.updateStatus();
        
        // 获取当前舵机状态
        const ServoStatus* servo_status = busServoDriver.getAllServoStatus();
        
        // 准备发布关节状态
        for (int i = 0; i < 4; i++) {
            joint_states_msg.position.data[i] = servo_status[i].position;
            joint_states_msg.velocity.data[i] = servo_status[i].velocity;
            joint_states_msg.effort.data[i] = servo_status[i].effort;
        }
        
        // 设置时间戳
        int64_t time_ns = rmw_uros_epoch_nanos();
        joint_states_msg.header.stamp.sec = time_ns / 1000000000;
        joint_states_msg.header.stamp.nanosec = time_ns % 1000000000;
        
        // 发布关节状态
        rcl_ret_t rc = rcl_publish(&joint_states_pub, &joint_states_msg, NULL);
        if (rc != RCL_RET_OK) {
            // 发布失败，不处理
        }
    }
}

// ================= 关节命令回调 =================
void joint_commands_callback(const void * msgin) {
    const sensor_msgs__msg__JointState * msg = (const sensor_msgs__msg__JointState *)msgin;
    
    // 检查消息有效性
    if (msg->position.size != 4) {
        return;
    }
    
    // 使用互斥锁保护共享数据
    if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        // 更新目标关节位置
        for (int i = 0; i < 4; i++) {
            robotData.target_joint_positions[i] = msg->position.data[i];
        }
        xSemaphoreGive(dataMutex);
        
        // 设置舵机角度
        float angles[4];
        for (int i = 0; i < 4; i++) {
            angles[i] = msg->position.data[i];
        }

        // ROS 下发的 move_time 单位是毫秒（bridge 写入 velocity[0]），
        // 换算为总线协议的时间单位后下发
        int move_units = BUS_SERVO_MOVE_TIME_MS;
        if (msg->velocity.size > 0) {
            float ms = (float)msg->velocity.data[0];
            move_units = (int)(ms / BUS_SERVO_TIME_UNIT_MS + 0.5f);
            if (move_units < 1) move_units = 1;
            if (move_units > 30000) move_units = 30000;
        }
        busServoDriver.setAllServoAngles(angles, move_units);
    }
}