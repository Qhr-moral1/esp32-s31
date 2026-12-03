#pragma once

#include <mutex>

#include <esp_http_server.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

class RobotControl {
public:
    void Start();
    void SetOnline(bool online);

private:
    enum class State { Unavailable, Off, Starting, Active, Stopping, Error };

    std::mutex mutex_;
    TaskHandle_t task_ = nullptr;
    httpd_handle_t server_ = nullptr;
    bool online_ = false;
    State state_ = State::Unavailable;
    esp_err_t vision_error_ = ESP_OK;
    float servo_target_deg_ = 0.0f;
    int64_t servo_deadline_us_ = 0;

    void Run();
    esp_err_t StartWeb();
    esp_err_t UpdateVision(httpd_req_t* req);
    void VisionFailed(esp_err_t error);

    static esp_err_t ServePage(httpd_req_t* req);
    static esp_err_t ServeVision(httpd_req_t* req);
    static esp_err_t ServeCamera(httpd_req_t* req);
    static esp_err_t ServeServo(httpd_req_t* req);
};
