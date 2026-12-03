#include "chassis/ChassisControl.hpp"
#include "task/ChassisControlTask.hpp"
#include "task/VisionTask.hpp"
#include "vision/UvcVision.hpp"

#include "esp_log.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

namespace {

constexpr const char* TAG = "main";

// 台架试车。网页须先使能底盘，再发送方向指令。
constexpr bool ENABLE_CHASSIS = true;
constexpr float WHEEL_RADIUS_M = 0.05f;
constexpr SpeedPID::Gains SPEED_PID{20.0f, 0.00f, 10.0f};
constexpr ChassisControl::MotorConfig MOTORS[ChassisControl::WheelCount] = {
    // 编码器 A/B 保持 GPIO_NUM_NC。
    {.pins = {.in1 = GPIO_NUM_37, .in2 = GPIO_NUM_36, .pwm = GPIO_NUM_40}, .pid = SPEED_PID}, // A
    {.pins = {.in1 = GPIO_NUM_0,  .in2 = GPIO_NUM_3,  .pwm = GPIO_NUM_39}, .pid = SPEED_PID}, // B
    {.pins = {.in1 = GPIO_NUM_4,  .in2 = GPIO_NUM_35, .pwm = GPIO_NUM_1},  .pid = SPEED_PID}, // C
};

} // namespace

extern "C" void app_main()
{
    static ChassisTaskContext app{
        .motors = MOTORS,
        .wheel_radius_m = WHEEL_RADIUS_M,
        .lock = xSemaphoreCreateMutex(),
        .test_only = !ENABLE_CHASSIS,
    };
    ESP_ERROR_CHECK(app.lock != nullptr ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(app.wifi.begin(handleChassisRequest, &app));

    app.wifi.logAccessAddress();

    if (const auto err = initUvcVision(); err == ESP_OK) {
        app.vision_hardware = &UVC_VISION;
        if (xTaskCreate(visionTask, "vision", 8192, &app, 4, nullptr) != pdPASS) {
            ESP_LOGE(TAG, "Could not create vision task");
        }
    } else {
        ESP_LOGE(TAG, "Vision unavailable: %s", esp_err_to_name(err));
    }
    if (ENABLE_CHASSIS) {
        if (xTaskCreate(chassisControlTask, "chassis", 4096, &app, 5, nullptr) != pdPASS) {
            ESP_LOGE(TAG, "Could not create chassis task");
        }
    }
}
