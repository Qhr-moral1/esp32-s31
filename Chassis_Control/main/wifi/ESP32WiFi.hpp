
#pragma once

#include <stddef.h>
#include <stdint.h>

#include <atomic>

#include "chassis/DriveMotion.hpp"
#include "esp_err.h"
#include "esp_event_base.h"
#include "esp_http_server.h"
#include "esp_netif_types.h"

#include "freertos/FreeRTOS.h" // IWYU pragma: keep
#include "freertos/queue.h"

class ESP32WiFi {
public:
    enum class ChassisState : uint8_t { Offline, Disabled, Enabled };
    enum class ChassisRequest : uint8_t { Read, Enable, Disable, VisionOn, VisionOff };
    struct ChassisStatus {
        ChassisState state = ChassisState::Offline;
        bool accepted = true;
        bool stopping = false;
        bool test_only = true;
        bool vision_ready = false;
        bool vision_enabled = false;
        bool vision_stopping = false;
    };
    using ChassisHandler = ChassisStatus (*)(void*, ChassisRequest);

    struct Link {
        bool connected;
        uint32_t loss_epoch;
    };

    static constexpr int64_t MotionTimeoutUs = 300000;
    struct MotionSample {
        DriveMotion direction{};
        int64_t received_at_us = 0;
    };

    MotionSample latestMotion() const;

    ESP32WiFi(const char* ssid = "ESP32-S31-Test",
              const char* password = "s31test2026");

    ~ESP32WiFi();

    // 禁止复制，避免重复管理 Wi-Fi 和 HTTP 资源
    ESP32WiFi(const ESP32WiFi&) = delete;
    ESP32WiFi& operator=(const ESP32WiFi&) = delete;

    // 启动 Wi-Fi AP 和 HTTP 服务器
    esp_err_t begin(ChassisHandler chassisHandler = nullptr, void* chassisContext = nullptr);

    // 停止 HTTP 服务器，释放消息队列
    void stop();

    // 读取下一条方向指令或上传完成消息。超时时返回 false。

    // 获取 AP IP 地址
    void logAccessAddress() const;
    Link link() const;

    // 将方向枚举转为字符串

private:
    const char* ssid_;
    const char* password_;

    esp_netif_t* ap_netif_ = nullptr;
    httpd_handle_t server_ = nullptr;
    QueueHandle_t motion_queue_ = nullptr;
    ChassisHandler chassis_handler_ = nullptr;
    void* chassis_context_ = nullptr;
    std::atomic<uint32_t> link_loss_epoch_{0};

    bool started_ = false;
    bool wifi_initialized_ = false;
    bool wifi_started_ = false;

    // 初始化 NVS、网络接口以及事件循环
    esp_err_t initSystem();

    // 初始化 AP
    esp_err_t initWiFi();

    // 初始化 HTTP 服务器
    esp_err_t initHTTP();

    // Wi-Fi 事件处理
    static void wifiEventHandler(
        void* arg,
        esp_event_base_t base,
        int32_t event_id,
        void* data
    );

    // HTTP 请求处理
    static esp_err_t handleIndex(httpd_req_t* request);
    static esp_err_t handleMove(httpd_req_t* request);
    static esp_err_t handleChassis(httpd_req_t* request);
    static esp_err_t handleCamera(httpd_req_t* request);
    ChassisStatus requestChassis(ChassisRequest request = ChassisRequest::Read) const;
};

