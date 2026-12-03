#pragma once

#include <stddef.h>
#include <stdint.h>

#include "driver/pulse_cnt.h"
#include "DriveMotion.hpp"
#include "esp_err.h"
#include "hal/ledc_types.h"
#include "soc/gpio_num.h"
#include "tool/tool.hpp"

class ChassisControl {
public:
    static constexpr size_t WheelCount = 3;

    struct MotorPins {
        gpio_num_t in1 = GPIO_NUM_NC;
        gpio_num_t in2 = GPIO_NUM_NC;
        gpio_num_t pwm = GPIO_NUM_NC;
        gpio_num_t encoderA = GPIO_NUM_NC;
        gpio_num_t encoderB = GPIO_NUM_NC;
    };

    struct MotorConfig {
        MotorPins pins;
        uint32_t countsPerWheelRevolution = 0; // 轮轴一圈的 AB 四倍频计数，包含减速比
        SpeedPID::Gains pid;
        bool reverseMotor = false;
        bool reverseEncoder = false;
    };

    ChassisControl() = default;
    ~ChassisControl();
    ChassisControl(const ChassisControl&) = delete;
    ChassisControl& operator=(const ChassisControl&) = delete;

    esp_err_t init(const MotorConfig (&configs)[WheelCount], float wheelRadiusM);

    // 解算方向，用本周期的反馈计算输出，再写入 PWM。
    esp_err_t move(DriveMotion motion, float dt);

private:
    struct Motor {
        MotorConfig config;
        pcnt_unit_handle_t encoder = nullptr;
        pcnt_channel_handle_t encoder_channels[2]{};
        bool encoder_enabled = false;
        bool pwm_configured = false;
        uint32_t previous_count = 0;
        float requested_speed = 0.0f;
        float target_output = 0.0f;
        float applied_output = 0.0f;
        SpeedPID pid;
    };

    static esp_err_t setOutput(const Motor& motor, ledc_channel_t channel, float output);
    void solve(DriveMotion motion);
    esp_err_t update(float dt);
    esp_err_t stop();
    void release();

    Motor motors_[WheelCount]{};
    float wheel_radius_m_ = 0.0f;
    DriveMotion requested_motion_ = DriveMotion::Stop;
    bool standby_configured_ = false;
    bool timer_configured_ = false;
    bool ready_ = false;
    bool moving_ = false;
    bool report_ramp_complete_ = false;
};
