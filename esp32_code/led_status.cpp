#include "led_status.h"

// LED 对象定义
Adafruit_NeoPixel strip(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);

void initLED() {
    strip.begin();
    strip.setBrightness(BRIGHTNESS);
    strip.show(); // 初始化为全灭
}

void update_led_status(UrosState state) {
    switch (state) {
        case WAITING_AGENT:
            // 等待Agent：蓝色呼吸灯
            {
                uint8_t brightness = (millis() / 20) % 256;
                if (brightness > 128) brightness = 255 - brightness;
                brightness = brightness * 2;
                strip.fill(strip.Color(0, 0, brightness));
            }
            break;
            
        case AGENT_AVAILABLE:
            // Agent可用：黄色闪烁
            {
                uint8_t blink = (millis() / 500) % 2;
                strip.fill(strip.Color(blink * 255, blink * 200, 0));
            }
            break;
            
        case AGENT_CONNECTED:
            // Agent已连接：绿色常亮
            strip.fill(strip.Color(0, 255, 0));
            break;
            
        case AGENT_DISCONNECTED:
            // Agent断开：红色常亮
            strip.fill(strip.Color(255, 0, 0));
            break;
            
        default:
            // 未知状态：紫色
            strip.fill(strip.Color(128, 0, 128));
            break;
    }
    
    strip.show();
}