#include "robot_data.h"

// 全局变量定义
SharedData robotData;
SemaphoreHandle_t dataMutex = NULL;
UrosState uros_state = WAITING_AGENT;