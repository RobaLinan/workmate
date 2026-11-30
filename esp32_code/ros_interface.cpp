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

    // 1. 【核心魔法】手动初始化 Init Options 以支持 Domain ID
    rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
    
    // 必须先 init 结构体
    rcl_ret_t rc = rcl_init_options_init(&init_options, allocator);
    if (rc != RCL_RET_OK) return false;

    // 👑 设置 Domain ID 为 42 (确保与上位机 export ROS_DOMAIN_ID=42 一致)
    // 如果不需要指定 ID，这行可以注释掉，但手动流程最稳
    rc = rcl_init_options_set_domain_id(&init_options, 42);
    if (rc != RCL_RET_OK) return false;

    // 2. 使用 options 初始化 Support (解决 ID 和 Localhost Only 生效问题)
    rc = rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator);
    if (rc != RCL_RET_OK) return false;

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
    joint_commands_msg.velocity.size = 4;
    joint_commands_msg.velocity.capacity = 4;
    joint_commands_msg.velocity.data = (double*)malloc(4 * sizeof(double));
    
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
        joint_commands_msg.velocity.data[i] = 0.0;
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
    
    // 👑 核心魔法：提取运动时间！我们借用 velocity[0] 来传递时间(毫秒)
    // 如果上位机没发 velocity (值为0)，我们就给个默认的平滑时间
    // 这种情况大多数是ros2_control和moveit2启动了，平滑时间不能给太长
    int move_time = 45; 
    if (msg->velocity.size > 0 && msg->velocity.data[0] > 0) {
        move_time = (int)msg->velocity.data[0];
    }
    
    // 限制一下最大最小时间，保护电机
    if (move_time < 40) move_time = 40;
    if (move_time > 10000) move_time = 10000;

    // 使用互斥锁保护共享数据
    if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        float angles[4];
        for (int i = 0; i < 4; i++) {
            robotData.target_joint_positions[i] = msg->position.data[i];
            angles[i] = msg->position.data[i];
        }
        xSemaphoreGive(dataMutex);
        
        // 👑 降维打击：不切片，直接把 [目标角度] 和 [运动时间] 扔给底层硬件插补！
        busServoDriver.setAllServoAngles(angles, move_time);
    }
}