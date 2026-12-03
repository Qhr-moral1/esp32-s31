#include "robot_servo.h"

#include <algorithm>
#include <cmath>

#include <driver/ledc.h>
#include <esp_check.h>

#include "config.h"

namespace RobotServo {
namespace {

constexpr char TAG[] = "robot_servo";
constexpr auto SERVO_CHANNEL = LEDC_CHANNEL_7;
constexpr auto SERVO_TIMER = LEDC_TIMER_3;
constexpr auto PWM_MODE = LEDC_LOW_SPEED_MODE;
constexpr unsigned SERVO_HZ = 50;
constexpr unsigned SERVO_DUTY_STEPS = 1U << 14;
// 安装方向反了时改成 -1.0f。
constexpr float SERVO_DIRECTION = 1.0f;

bool servo_ready = false;

esp_err_t prepareServo() {
    if (servo_ready) {
        return ESP_OK;
    }
    ledc_timer_config_t timer{};
    timer.speed_mode = PWM_MODE;
    timer.timer_num = SERVO_TIMER;
    timer.duty_resolution = LEDC_TIMER_14_BIT;
    timer.freq_hz = SERVO_HZ;
    timer.clk_cfg = LEDC_AUTO_CLK;
    ESP_RETURN_ON_ERROR(ledc_timer_config(&timer), TAG, "Servo timer setup failed");

    ledc_channel_config_t channel{};
    channel.gpio_num = ROBOT_SERVO_GPIO;
    channel.speed_mode = PWM_MODE;
    channel.channel = SERVO_CHANNEL;
    channel.timer_sel = SERVO_TIMER;
    ESP_RETURN_ON_ERROR(ledc_channel_config(&channel), TAG, "Servo GPIO2 setup failed");
    servo_ready = true;
    return ESP_OK;
}

}  // namespace

esp_err_t SetAngle(float degrees) {
    ESP_RETURN_ON_ERROR(prepareServo(), TAG, "Servo setup failed");
    // 中位 1500 us，1000–2000 us 对应常见舵机的约 180 度。
    const float pulse_us =
        1500.0f + SERVO_DIRECTION * std::clamp(degrees, -45.0f, 45.0f) * (500.0f / 90.0f);
    const auto duty = static_cast<uint32_t>(std::lround(pulse_us * SERVO_DUTY_STEPS / 20000.0f));
    ESP_RETURN_ON_ERROR(ledc_set_duty(PWM_MODE, SERVO_CHANNEL, duty), TAG,
                        "Servo duty update failed");
    return ledc_update_duty(PWM_MODE, SERVO_CHANNEL);
}

esp_err_t Release() {
    if (!servo_ready) {
        return ESP_OK;
    }
    const auto error = ledc_stop(PWM_MODE, SERVO_CHANNEL, 0);
    if (error == ESP_OK) {
        servo_ready = false;
    }
    return error;
}

}  // namespace RobotServo
