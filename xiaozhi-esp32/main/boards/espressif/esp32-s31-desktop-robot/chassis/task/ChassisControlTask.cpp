#include "ChassisControlTask.hpp"

#include <algorithm>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/task.h"

namespace {

constexpr const char* TAG = "chassis";
constexpr unsigned CONTROL_PERIOD_MS = 20;
constexpr int64_t MAX_ACTIVE_GAP_US = 100000;
constexpr int64_t COMMAND_DURATION_US = 1000000;
using Mode = ESP32WiFi::ChassisState;
using Request = ESP32WiFi::ChassisRequest;

esp_err_t runChassis(ChassisTaskContext& app)
{
    ChassisControl chassis;
    // 初始化
    esp_err_t err = chassis.init(app.motors, app.wheel_radius_m);
    if (err != ESP_OK) {
        return err;
    }

    const TickType_t period = std::max<TickType_t>(1, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
    TickType_t wake = xTaskGetTickCount();
    int64_t previous_sample = esp_timer_get_time();
    Mode reported_mode = Mode::Offline;

    for (;;) {
        if (xTaskDelayUntil(&wake, period) == pdFALSE) {
            wake = xTaskGetTickCount();
        }

        xSemaphoreTake(app.lock, portMAX_DELAY);
        const auto link = app.wifi.link();
        const bool link_lost = link.loss_epoch != app.loss_epoch;
        app.loss_epoch = link.loss_epoch;

        if (app.mode == Mode::Enabled) {
            app.stopping = app.stopping || !link.connected || link_lost;
            if (app.stopping) {
                app.vision_requested = false;
            }
        } else {
            app.mode = link.connected ? Mode::Disabled : Mode::Offline;
        }

        const int64_t now = esp_timer_get_time();
        const auto& move = app.FrontendMsg;
        const bool stopping = app.stopping;
        auto mode = app.mode;
        const bool can_drive = link.connected && app.mode == Mode::Enabled && !stopping &&
                               move.receivedAtUs > app.enabled_at_us &&
                               now - move.receivedAtUs < COMMAND_DURATION_US;
        const auto motion = can_drive ? move.direction : DriveMotion::Stop;
        xSemaphoreGive(app.lock);

        const int64_t elapsed = now - previous_sample;
        if (motion != DriveMotion::Stop && elapsed > MAX_ACTIVE_GAP_US) {
            return ESP_ERR_TIMEOUT;
        }
        err = chassis.move(motion, elapsed * 1.0e-6f);
        if (err != ESP_OK) {
            return err;
        }
        previous_sample = now;
        if (stopping) {
            xSemaphoreTake(app.lock, portMAX_DELAY);
            if (!app.vision_active) {
                app.mode = link.connected ? Mode::Disabled : Mode::Offline;
                app.stopping = false;
            }
            mode = app.mode;
            xSemaphoreGive(app.lock);
            if (mode != Mode::Enabled) {
                ESP_LOGI(TAG, "Disabled, outputs zero (%s)",
                         !link.connected || link_lost ? "Wi-Fi disconnect" : "web switch");
            }
        }

        if (mode != reported_mode) {
            const char* name = mode == Mode::Enabled ? "enabled" :
                               mode == Mode::Disabled ? "disabled" : "offline";
            ESP_LOGI(TAG, "Mode=%s, Wi-Fi station=%s", name, link.connected ? "connected" : "absent");
            reported_mode = mode;
        }
    }
}

} // namespace

ESP32WiFi::ChassisStatus handleChassisRequest(void* arg, Request request)
{
    auto& app = *static_cast<ChassisTaskContext*>(arg);
    xSemaphoreTake(app.lock, portMAX_DELAY);
    bool accepted = true;
    if (request == Request::Enable) {
        const auto link = app.wifi.link();
        accepted = !app.test_only && app.mode != Mode::Offline && !app.stopping &&
                   link.connected && link.loss_epoch == app.loss_epoch;
        if (accepted && app.mode == Mode::Disabled) {
            app.enabled_at_us = esp_timer_get_time();
            app.mode = Mode::Enabled;
        }
    } else if (request == Request::Disable) {
        app.vision_requested = false;
        if (app.mode == Mode::Enabled) {
            app.stopping = true;
        }
    } else if (request == Request::VisionOn) {
        const auto link = app.wifi.link();
        accepted = app.vision_ready && app.mode == Mode::Enabled && !app.stopping &&
                   link.connected && link.loss_epoch == app.loss_epoch &&
                   (!app.vision_active || app.vision_requested);
        if (accepted) {
            app.vision_requested = true;
        }
    } else if (request == Request::VisionOff) {
        app.vision_requested = false;
    }
    const ESP32WiFi::ChassisStatus status{
        app.mode, accepted, app.stopping, app.test_only, app.vision_ready,
        app.vision_requested, app.vision_active && !app.vision_requested,
    };
    xSemaphoreGive(app.lock);
    return status;
}

void chassisControlTask(void* arg)
{
    auto& app = *static_cast<ChassisTaskContext*>(arg);
    const esp_err_t err = runChassis(app);
    xSemaphoreTake(app.lock, portMAX_DELAY);
    app.mode = Mode::Offline;
    app.vision_requested = false;
    app.stopping = false;
    xSemaphoreGive(app.lock);
    ESP_LOGE(TAG, "Chassis task stopped: %s", esp_err_to_name(err));
    vTaskDelete(nullptr);
}
