#include "VisionTask.hpp"

#include <algorithm>
#include <cmath>

#include "ChassisControlTask.hpp"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/task.h"

namespace {

constexpr char TAG[] = "vision";
constexpr float CENTER_TOLERANCE = 0.08f;
constexpr float MAX_ANGLE = 45.0f;
constexpr float KP = 0.6f;
constexpr float KD = 0.3f;
constexpr float MAX_RATE = 15.0f;
constexpr float MAX_STEP = 2.0f;
constexpr float NOMINAL_FRAME_SECONDS = 0.10f;
constexpr float MAX_STEP_SECONDS = 0.15f;
constexpr float DERIVATIVE_FILTER_SECONDS = 0.30f;

} // namespace

void visionTask(void* arg)
{
    auto& app = *static_cast<ChassisTaskContext*>(arg);
    const auto* hardware = app.vision_hardware;
    if (!hardware || !hardware->start || !hardware->stop || !hardware->personCenter || !hardware->setAngle) {
        vTaskDelete(nullptr);
        return;
    }

    xSemaphoreTake(app.lock, portMAX_DELAY);
    app.vision_ready = true;
    xSemaphoreGive(app.lock);

    float angle = 0.0f;
    bool running = false;
    int64_t previous_detection_us = 0;
    float previous_error = 0.0f;
    float filtered_derivative = 0.0f;
    for (;;) {
        xSemaphoreTake(app.lock, portMAX_DELAY);
        const bool requested = app.vision_requested && !app.stopping &&
                               app.mode == ESP32WiFi::ChassisState::Enabled;
        if (requested) {
            app.vision_active = true;
        }
        const bool active = app.vision_active;
        xSemaphoreGive(app.lock);

        if (!requested && active) {
            const auto err = hardware->stop();
            if (err == ESP_OK) {
                running = false;
                previous_detection_us = 0;
                filtered_derivative = 0.0f;
                xSemaphoreTake(app.lock, portMAX_DELAY);
                app.vision_active = false;
                xSemaphoreGive(app.lock);
            }
        } else if (requested && !running) {
            const auto err = hardware->start();
            running = err == ESP_OK;
            if (!running) {
                ESP_LOGE(TAG, "Vision start failed: %s", esp_err_to_name(err));
                xSemaphoreTake(app.lock, portMAX_DELAY);
                app.vision_requested = false;
                xSemaphoreGive(app.lock);
            }
        } else if (requested) {
            std::optional<float> center;
            const auto err = hardware->personCenter(center);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "Vision capture failed: %s", esp_err_to_name(err));
                xSemaphoreTake(app.lock, portMAX_DELAY);
                app.vision_requested = false;
                xSemaphoreGive(app.lock);
            } else if (center && std::isfinite(*center) && *center >= 0.0f && *center <= 1.0f) {
                const auto now = esp_timer_get_time();
                const float offset = *center - 0.5f;
                const float error = 100.0f * std::copysign(
                    std::max(0.0f, std::fabs(offset) - CENTER_TOLERANCE), offset);
                const float elapsed = (now - previous_detection_us) * 1.0e-6f;
                const bool continuous = previous_detection_us > 0 && elapsed > 0.0f && elapsed <= 0.4f;
                if (continuous) {
                    const float derivative = (error - previous_error) / elapsed;
                    const float weight = elapsed / (DERIVATIVE_FILTER_SECONDS + elapsed);
                    filtered_derivative = std::lerp(filtered_derivative, derivative, weight);
                } else {
                    filtered_derivative = 0.0f;
                }
                previous_error = error;
                previous_detection_us = now;

                if (error != 0.0f) {
                    const float rate = std::clamp(KP * error + KD * filtered_derivative, -MAX_RATE, MAX_RATE);
                    const float dt = continuous ? std::min(elapsed, MAX_STEP_SECONDS) : NOMINAL_FRAME_SECONDS;
                    const float step = std::clamp(rate * dt, -MAX_STEP, MAX_STEP);
                    const float next_angle = std::clamp(angle + step, -MAX_ANGLE, MAX_ANGLE);
                    xSemaphoreTake(app.lock, portMAX_DELAY);
                    if (next_angle != angle && app.vision_requested && !app.stopping &&
                        app.mode == ESP32WiFi::ChassisState::Enabled) {
                        const auto servo_err = hardware->setAngle(next_angle);
                        if (servo_err == ESP_OK) {
                            angle = next_angle;
                        } else {
                            app.vision_requested = false;
                            ESP_LOGE(TAG, "Servo update failed: %s", esp_err_to_name(servo_err));
                        }
                    }
                    xSemaphoreGive(app.lock);
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}
