#include "ChassisControl.hpp"

#include <algorithm>
#include <cmath>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_check.h"
#include "esp_log.h"

namespace {

constexpr const char* TAG = "chassis";
constexpr auto PWM_MODE = LEDC_LOW_SPEED_MODE;
constexpr auto PWM_TIMER = LEDC_TIMER_0;
constexpr uint32_t PWM_MAX = 1U << 10;
constexpr gpio_num_t STANDBY_PINS[] = {GPIO_NUM_46, GPIO_NUM_47};
constexpr uint64_t STANDBY_MASK = (1ULL << STANDBY_PINS[0]) | (1ULL << STANDBY_PINS[1]);
constexpr float DUTY_CHANGE_PER_SECOND = 4.0f;
constexpr float MAX_RAMP_STEP_SECONDS = 0.02f;
constexpr int ENCODER_LIMIT = 30000;
constexpr float TWO_PI = 6.2831853f;
constexpr float LINEAR_SPEED = 1.0f; // m/s

// 三个轮子按原有的 0°、120°、240° 顺序布置。
constexpr float WHEEL_SIN[] = {0.0f, 0.8660254f, -0.8660254f};
constexpr float WHEEL_COS[] = {1.0f, -0.5f, -0.5f};

ledc_channel_t pwmChannel(size_t index)
{
    return static_cast<ledc_channel_t>(LEDC_CHANNEL_0 + index);
}

esp_err_t writePwmDuty(ledc_channel_t channel, uint32_t duty)
{
    // 底盘任务独占这些通道，直接更新占空比，无需安装渐变服务。
    const esp_err_t err = ledc_set_duty(PWM_MODE, channel, duty);
    return err == ESP_OK ? ledc_update_duty(PWM_MODE, channel) : err;
}

} // namespace

ChassisControl::~ChassisControl()
{
    release();
}

esp_err_t ChassisControl::init(const MotorConfig (&configs)[WheelCount], float wheelRadiusM)
{
    ESP_RETURN_ON_FALSE(!ready_, ESP_ERR_INVALID_STATE, TAG, "Chassis already initialized");
    ESP_RETURN_ON_FALSE(std::isfinite(wheelRadiusM) && wheelRadiusM > 0.0f, ESP_ERR_INVALID_ARG,
                        TAG, "Invalid wheel radius");

    uint64_t assigned_pins = STANDBY_MASK;
    for (size_t i = 0; i < WheelCount; ++i) {
        const auto& config = configs[i];
        const auto& pins = config.pins;
        const bool has_encoder = pins.encoderA != GPIO_NUM_NC || pins.encoderB != GPIO_NUM_NC;
        ESP_RETURN_ON_FALSE(GPIO_IS_VALID_OUTPUT_GPIO(pins.in1) && GPIO_IS_VALID_OUTPUT_GPIO(pins.in2) &&
                            GPIO_IS_VALID_OUTPUT_GPIO(pins.pwm) &&
                            (!has_encoder || (GPIO_IS_VALID_GPIO(pins.encoderA) &&
                                              GPIO_IS_VALID_GPIO(pins.encoderB))),
                            ESP_ERR_INVALID_ARG, TAG, "Motor %zu: invalid or missing GPIO", i + 1);
        for (const auto pin : {pins.in1, pins.in2, pins.pwm, pins.encoderA, pins.encoderB}) {
            if (pin == GPIO_NUM_NC) {
                continue;
            }
            const uint64_t mask = 1ULL << pin;
            ESP_RETURN_ON_FALSE(!(assigned_pins & mask), ESP_ERR_INVALID_ARG,
                                TAG, "Motor %zu: GPIO %d is assigned twice", i + 1, pin);
            assigned_pins |= mask;
        }

        ESP_RETURN_ON_FALSE(config.pid.valid() && (!has_encoder || config.countsPerWheelRevolution > 0),
                            ESP_ERR_INVALID_ARG, TAG, "Motor %zu: set encoder count and PID gains", i + 1);
    }

    for (const auto pin : STANDBY_PINS) {
        ESP_RETURN_ON_ERROR(gpio_set_level(pin, 0), TAG, "Could not preload STBY GPIO %d low", pin);
    }
    gpio_config_t standby{};
    standby.pin_bit_mask = STANDBY_MASK;
    standby.mode = GPIO_MODE_OUTPUT;
    ESP_RETURN_ON_ERROR(gpio_config(&standby), TAG, "STBY GPIO setup failed");
    standby_configured_ = true;

    ledc_timer_config_t timer{};
    timer.speed_mode = PWM_MODE;
    timer.timer_num = PWM_TIMER;
    timer.duty_resolution = LEDC_TIMER_10_BIT;
    timer.freq_hz = 20000;
    timer.clk_cfg = LEDC_AUTO_CLK;
    ESP_RETURN_ON_ERROR(ledc_timer_config(&timer), TAG, "PWM timer setup failed");
    timer_configured_ = true;

    esp_err_t ret = ESP_OK;
    for (size_t i = 0; i < WheelCount; ++i) {
        auto& motor = motors_[i];
        motor.config = configs[i];
        const auto& pins = motor.config.pins;

        gpio_config_t direction{};
        direction.pin_bit_mask = (1ULL << pins.in1) | (1ULL << pins.in2);
        direction.mode = GPIO_MODE_OUTPUT;
        ESP_GOTO_ON_ERROR(gpio_config(&direction), init_failed, TAG, "Motor direction GPIO setup failed");
        ESP_GOTO_ON_ERROR(gpio_set_level(pins.in1, 0), init_failed, TAG, "Could not idle IN1");
        ESP_GOTO_ON_ERROR(gpio_set_level(pins.in2, 0), init_failed, TAG, "Could not idle IN2");

        if (pins.encoderA != GPIO_NUM_NC) {
            pcnt_unit_config_t unit{};
            unit.low_limit = -ENCODER_LIMIT;
            unit.high_limit = ENCODER_LIMIT;
            unit.flags.accum_count = true;
            ESP_GOTO_ON_ERROR(pcnt_new_unit(&unit, &motor.encoder), init_failed, TAG, "PCNT unit allocation failed");

            const pcnt_glitch_filter_config_t filter{.max_glitch_ns = 1000};
            ESP_GOTO_ON_ERROR(pcnt_unit_set_glitch_filter(motor.encoder, &filter), init_failed, TAG, "PCNT filter setup failed");

            const gpio_num_t phases[] = {pins.encoderA, pins.encoderB};
            for (size_t phase = 0; phase < 2; ++phase) {
                pcnt_chan_config_t input{};
                input.edge_gpio_num = phases[phase];
                input.level_gpio_num = phases[1 - phase];
                auto& channel = motor.encoder_channels[phase];
                ESP_GOTO_ON_ERROR(pcnt_new_channel(motor.encoder, &input, &channel), init_failed, TAG, "PCNT channel setup failed");
                ESP_GOTO_ON_ERROR(gpio_pullup_en(phases[phase]), init_failed, TAG, "Encoder pull-up setup failed");

                // A/B 两路分别对相反的边沿增减计数，合计每个周期四个计数。
                const auto rising = phase == 0 ? PCNT_CHANNEL_EDGE_ACTION_DECREASE : PCNT_CHANNEL_EDGE_ACTION_INCREASE;
                const auto falling = phase == 0 ? PCNT_CHANNEL_EDGE_ACTION_INCREASE : PCNT_CHANNEL_EDGE_ACTION_DECREASE;
                ESP_GOTO_ON_ERROR(pcnt_channel_set_edge_action(channel, rising, falling), init_failed, TAG, "PCNT edge setup failed");
                ESP_GOTO_ON_ERROR(pcnt_channel_set_level_action(channel, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                                PCNT_CHANNEL_LEVEL_ACTION_INVERSE),
                                    init_failed, TAG, "PCNT level setup failed");
            }

            ESP_GOTO_ON_ERROR(pcnt_unit_add_watch_point(motor.encoder, unit.low_limit), init_failed, TAG, "PCNT low limit setup failed");
            ESP_GOTO_ON_ERROR(pcnt_unit_add_watch_point(motor.encoder, unit.high_limit), init_failed, TAG, "PCNT high limit setup failed");
            ESP_GOTO_ON_ERROR(pcnt_unit_enable(motor.encoder), init_failed, TAG, "PCNT enable failed");
            motor.encoder_enabled = true;
            ESP_GOTO_ON_ERROR(pcnt_unit_clear_count(motor.encoder), init_failed, TAG, "PCNT reset failed");
            ESP_GOTO_ON_ERROR(pcnt_unit_start(motor.encoder), init_failed, TAG, "PCNT start failed");
        }

        ledc_channel_config_t pwm{};
        pwm.gpio_num = pins.pwm;
        pwm.speed_mode = PWM_MODE;
        pwm.channel = pwmChannel(i);
        pwm.timer_sel = PWM_TIMER;
        ESP_GOTO_ON_ERROR(ledc_channel_config(&pwm), init_failed, TAG, "Motor PWM setup failed");
        motor.pwm_configured = true;
        ESP_LOGI(TAG, "Motor %zu GPIO IN1=%d IN2=%d PWM=%d, encoder=%s", i + 1,
                 pins.in1, pins.in2, pins.pwm, motor.encoder ? "AB" : "none (open loop)");
    }

    wheel_radius_m_ = wheelRadiusM;
    ready_ = true;
    ESP_LOGI(TAG, "Outputs idle; STBY GPIO %d,%d low; open-loop test uses full duty",
             STANDBY_PINS[0], STANDBY_PINS[1]);
    return ESP_OK;

init_failed:
    release();
    return ret;
}

esp_err_t ChassisControl::move(DriveMotion motion, float dt)
{
    ESP_RETURN_ON_FALSE(ready_, ESP_ERR_INVALID_STATE, TAG, "Chassis is not initialized");
    const bool motion_changed = motion != requested_motion_;
    if (motion_changed) {
        requested_motion_ = motion;
        solve(motion);
    }

    if (motion == DriveMotion::Stop && moving_) {
        ESP_RETURN_ON_ERROR(stop(), TAG, "Could not stop motors");
        ESP_LOGI(TAG, "STBY low; motor PWM zero (all wheels)");
    }
    ESP_RETURN_ON_ERROR(update(dt), TAG, "Could not update motor feedback");
    if (motion != DriveMotion::Stop) {
        const bool starting = !moving_;
        moving_ = true;
        // 各轮使用相同的插值比例，限制每周期 PWM 的最大变化。
        float max_change = 0.0f;
        for (const auto& motor : motors_) {
            max_change = std::max(max_change, std::fabs(motor.target_output - motor.applied_output));
        }
        const float max_step = DUTY_CHANGE_PER_SECOND * std::min(dt, MAX_RAMP_STEP_SECONDS);
        const bool reached_target = max_change <= max_step;
        for (size_t i = 0; i < WheelCount; ++i) {
            auto& motor = motors_[i];
            motor.applied_output = reached_target ? motor.target_output :
                std::lerp(motor.applied_output, motor.target_output, max_step / max_change);
            ESP_RETURN_ON_ERROR(setOutput(motor, pwmChannel(i), motor.applied_output),
                                TAG, "Motor %zu PWM update failed", i + 1);
        }
        if (starting) {
            for (const auto pin : STANDBY_PINS) {
                ESP_RETURN_ON_ERROR(gpio_set_level(pin, 1), TAG, "Could not enable STBY GPIO %d", pin);
            }
            ESP_LOGI(TAG, "Both STBY outputs high");
        }
        if (motion_changed) {
            report_ramp_complete_ = true;
            ESP_LOGI(TAG, "PWM target M1=%+.1f%% M2=%+.1f%% M3=%+.1f%%",
                     motors_[0].target_output * 100.0, motors_[1].target_output * 100.0,
                     motors_[2].target_output * 100.0);
        }
        if (reached_target && report_ramp_complete_) {
            report_ramp_complete_ = false;
            ESP_LOGI(TAG, "PWM ramp reached target");
        }
    }
    return ESP_OK;
}

void ChassisControl::solve(DriveMotion motion)
{
    float vx = 0.0f;
    float vy = 0.0f;
    switch (motion) {
    case DriveMotion::Forward:  vx = LINEAR_SPEED; break;
    case DriveMotion::Backward: vx = -LINEAR_SPEED; break;
    case DriveMotion::Left:     vy = LINEAR_SPEED; break;
    case DriveMotion::Right:    vy = -LINEAR_SPEED; break;
    case DriveMotion::Stop: break;
    }

    for (size_t i = 0; i < WheelCount; ++i) {
        auto& motor = motors_[i];
        motor.requested_speed = (-WHEEL_SIN[i] * vx + WHEEL_COS[i] * vy) / wheel_radius_m_;
    }
}

esp_err_t ChassisControl::update(float dt)
{
    ESP_RETURN_ON_FALSE(std::isfinite(dt) && dt > 0.0f, ESP_ERR_INVALID_ARG,
                        TAG, "Invalid control step");

    for (auto& motor : motors_) {
        if (!motor.encoder) {
            // 台架试车中，参与运动的轮子只取方向，目标占空比为 100%。
            motor.target_output = motor.requested_speed == 0.0f
                ? 0.0f : std::copysign(1.0f, motor.requested_speed);
            continue;
        }

        int count = 0;
        ESP_RETURN_ON_ERROR(pcnt_unit_get_count(motor.encoder, &count), TAG, "Encoder read failed");
        const auto total = static_cast<uint32_t>(count);
        const auto delta = static_cast<int32_t>(total - motor.previous_count);
        motor.previous_count = total;
        if (requested_motion_ == DriveMotion::Stop) {
            continue;
        }

        const float encoder_sign = motor.config.reverseEncoder ? -1.0f : 1.0f;
        const float actual_speed = encoder_sign * delta * TWO_PI / (motor.config.countsPerWheelRevolution * dt);

        motor.target_output = motor.pid.update(motor.config.pid, motor.requested_speed - actual_speed, dt);
        ESP_RETURN_ON_FALSE(std::isfinite(motor.target_output), ESP_ERR_INVALID_ARG, TAG, "Invalid PWM duty");
    }

    return ESP_OK;
}

esp_err_t ChassisControl::setOutput(const Motor& motor, ledc_channel_t channel, float output)
{
    if (motor.config.reverseMotor) {
        output = -output;
    }
    const auto& pins = motor.config.pins;
    const bool forward = output > 0.0f;
    ESP_RETURN_ON_ERROR(gpio_set_level(forward ? pins.in2 : pins.in1, 0), TAG, "Motor GPIO update failed");
    ESP_RETURN_ON_ERROR(gpio_set_level(forward ? pins.in1 : pins.in2, output != 0.0f), TAG, "Motor GPIO update failed");
    const auto duty = static_cast<uint32_t>(std::fabs(output) * PWM_MAX);
    return writePwmDuty(channel, duty);
}

esp_err_t ChassisControl::stop()
{
    esp_err_t result = ESP_OK;
    if (standby_configured_) {
        for (const auto pin : STANDBY_PINS) {
            const esp_err_t error = gpio_set_level(pin, 0);
            if (result == ESP_OK && error != ESP_OK) {
                result = error;
            }
        }
    }
    for (size_t i = 0; i < WheelCount; ++i) {
        auto& motor = motors_[i];
        if (motor.pwm_configured) {
            const esp_err_t errors[] = {
                writePwmDuty(pwmChannel(i), 0),
                gpio_set_level(motor.config.pins.in1, 0),
                gpio_set_level(motor.config.pins.in2, 0),
            };
            for (const auto error : errors) {
                if (result == ESP_OK && error != ESP_OK) {
                    result = error;
                }
            }
        }
        motor.pid.reset();
        motor.target_output = 0.0f;
        motor.applied_output = 0.0f;
    }
    report_ramp_complete_ = false;
    moving_ = result != ESP_OK;
    return result;
}

void ChassisControl::release()
{
    ESP_ERROR_CHECK_WITHOUT_ABORT(stop());
    for (size_t i = 0; i < WheelCount; ++i) {
        auto& motor = motors_[i];
        if (motor.encoder_enabled) {
            ESP_ERROR_CHECK_WITHOUT_ABORT(pcnt_unit_stop(motor.encoder));
            ESP_ERROR_CHECK_WITHOUT_ABORT(pcnt_unit_disable(motor.encoder));
        }
        for (auto channel : motor.encoder_channels) {
            if (channel != nullptr) {
                ESP_ERROR_CHECK_WITHOUT_ABORT(pcnt_del_channel(channel));
            }
        }
        if (motor.encoder != nullptr) {
            ESP_ERROR_CHECK_WITHOUT_ABORT(pcnt_del_unit(motor.encoder));
        }
        if (motor.pwm_configured) {
            ledc_channel_config_t pwm{};
            pwm.speed_mode = PWM_MODE;
            pwm.channel = pwmChannel(i);
            pwm.deconfigure = true;
            ESP_ERROR_CHECK_WITHOUT_ABORT(ledc_channel_config(&pwm));
        }
        motor = {};
    }
    if (timer_configured_) {
        ESP_ERROR_CHECK_WITHOUT_ABORT(ledc_timer_pause(PWM_MODE, PWM_TIMER));
        ledc_timer_config_t timer{};
        timer.speed_mode = PWM_MODE;
        timer.timer_num = PWM_TIMER;
        timer.deconfigure = true;
        ESP_ERROR_CHECK_WITHOUT_ABORT(ledc_timer_config(&timer));
        timer_configured_ = false;
    }
    standby_configured_ = false;
    ready_ = false;
    requested_motion_ = DriveMotion::Stop;
}
