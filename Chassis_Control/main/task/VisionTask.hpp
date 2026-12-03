#pragma once

#include <optional>

#include "esp_err.h"

struct VisionHardware {
    // start 只准备识别和舵机接口，舵机角度由 setAngle 决定。
    esp_err_t (*start)();
    // 停止识别并关闭舵机 PWM。允许在部分初始化后调用和重试。
    esp_err_t (*stop)();
    // 返回本次新识别到的人体框水平中心，范围 0 至 1。
    esp_err_t (*personCenter)(std::optional<float>& center);
    // 有界执行。角度相对于中位，正值使摄像头朝画面右侧转。
    esp_err_t (*setAngle)(float degrees);
};

void visionTask(void* arg);
