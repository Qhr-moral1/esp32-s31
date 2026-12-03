#pragma once

#include <stdint.h>

#include "chassis/ChassisControl.hpp"
#include "freertos/FreeRTOS.h" // IWYU pragma: keep
#include "freertos/semphr.h"
#include "wifi/ESP32WiFi.hpp"

struct VisionHardware;

struct ChassisTaskContext {
    ESP32WiFi wifi{};
    const ChassisControl::MotorConfig (&motors)[ChassisControl::WheelCount];
    float wheel_radius_m;
    SemaphoreHandle_t lock;
    ESP32WiFi::ChassisState mode = ESP32WiFi::ChassisState::Offline;
    bool stopping = false;
    bool test_only;
    const VisionHardware* vision_hardware = nullptr;
    bool vision_ready = false;
    bool vision_requested = false;
    bool vision_active = false;
    uint32_t loss_epoch = 0;
    int64_t enabled_at_us = 0;
    ESP32WiFi::FrontendMessage FrontendMsg{};
};

void chassisControlTask(void* arg);
ESP32WiFi::ChassisStatus handleChassisRequest(void* arg, ESP32WiFi::ChassisRequest request);
