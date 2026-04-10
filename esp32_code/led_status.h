#ifndef LED_STATUS_H
#define LED_STATUS_H

#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include "robot_data.h"
#include "config.h"

// LED 对象声明
extern Adafruit_NeoPixel strip;

// LED 状态更新函数
void update_led_status(UrosState state);

// LED 初始化
void initLED();

#endif // LED_STATUS_H