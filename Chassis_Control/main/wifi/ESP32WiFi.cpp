#include "ESP32WiFi.hpp"

#include <stdio.h>
#include <string.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <string_view>

#include "esp_check.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "vision/UvcVision.hpp"

extern const char index_html_start[] asm("_binary_index_html_start");

namespace {

constexpr const char* TAG = "ESP32WiFi";
using ChassisState = ESP32WiFi::ChassisState;

enum class RequestError {
    InvalidChassisRequest,
    ChassisUnavailable,
    ChassisBusy,
    VisionUnavailable,
};

esp_err_t sendRequestError(httpd_req_t* request, RequestError error)
{
    switch (error) {
    case RequestError::InvalidChassisRequest:
        return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST, "Expected enable, disable, vision-on or vision-off");
    case RequestError::ChassisUnavailable:
        return httpd_resp_send_custom_err(request, "503 Service Unavailable", "Chassis is unavailable");
    case RequestError::ChassisBusy:
        return httpd_resp_send_custom_err(request, "409 Conflict", "Chassis is still stopping");
    case RequestError::VisionUnavailable:
        return httpd_resp_send_custom_err(request, "409 Conflict", "Vision is unavailable or stopping");
    }

    return ESP_ERR_INVALID_ARG;
}

bool readRequestBody(httpd_req_t* request, char* buffer, size_t length)
{
    size_t total = 0;
    while (total < length) {
        const int received = httpd_req_recv(request, buffer + total, length - total);
        if (received <= 0) {
            if (received == HTTPD_SOCK_ERR_TIMEOUT) {
                (void)httpd_resp_send_err(request, HTTPD_408_REQ_TIMEOUT, "Request body receive timed out");
            }
            return false;
        }

        total += static_cast<size_t>(received);
    }

    return true;
}

const char* chassisStateName(ChassisState state)
{
    switch (state) {
    case ChassisState::Offline:   return "offline";
    case ChassisState::Disabled:  return "disabled";
    case ChassisState::Enabled:   return "enabled";
    }
    return "offline";
}

esp_err_t sendChassisState(httpd_req_t* request, ESP32WiFi::ChassisStatus status)
{
    ESP_RETURN_ON_ERROR(httpd_resp_set_type(request, "application/json"), TAG, "Could not set chassis content type");
    ESP_RETURN_ON_ERROR(httpd_resp_set_hdr(request, "Cache-Control", "no-store"), TAG, "Could not set chassis cache header");
    char body[160];
    snprintf(body, sizeof(body),
             "{\"state\":\"%s\",\"stopping\":%s,\"testOnly\":%s,"
             "\"visionReady\":%s,\"visionEnabled\":%s,\"visionStopping\":%s}",
             chassisStateName(status.state),
             status.stopping ? "true" : "false", status.test_only ? "true" : "false",
             status.vision_ready ? "true" : "false", status.vision_enabled ? "true" : "false",
             status.vision_stopping ? "true" : "false");
    return httpd_resp_sendstr(request, body);
}

} // namespace

ESP32WiFi::ESP32WiFi(const char* ssid, const char* password)
    : ssid_(ssid), password_(password)
{
}

ESP32WiFi::~ESP32WiFi()
{
    stop();
}

esp_err_t ESP32WiFi::initSystem()
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_RETURN_ON_ERROR(nvs_flash_erase(), TAG, "NVS erase failed");
        err = nvs_flash_init();
    }
    ESP_RETURN_ON_ERROR(err, TAG, "NVS initialization failed");

    err = esp_netif_init();
    if (err != ESP_ERR_INVALID_STATE) {
        ESP_RETURN_ON_ERROR(err, TAG, "Network interface initialization failed");
    }

    err = esp_event_loop_create_default();
    if (err != ESP_ERR_INVALID_STATE) {
        ESP_RETURN_ON_ERROR(err, TAG, "Default event loop creation failed");
    }

    return ESP_OK;
}

esp_err_t ESP32WiFi::initWiFi()
{
    ESP_RETURN_ON_FALSE(ssid_ && password_, ESP_ERR_INVALID_ARG, TAG, "Missing AP credentials");

    const size_t ssid_length = strlen(ssid_);
    const size_t password_length = strlen(password_);
    wifi_config_t wifi_config{};
    ESP_RETURN_ON_FALSE(ssid_length > 0 && ssid_length <= sizeof(wifi_config.ap.ssid),
                        ESP_ERR_INVALID_ARG, TAG, "Invalid AP SSID length");
    ESP_RETURN_ON_FALSE(password_length >= 8 && password_length < sizeof(wifi_config.ap.password),
                        ESP_ERR_INVALID_ARG, TAG, "Invalid AP password length");

    memcpy(wifi_config.ap.ssid, ssid_, ssid_length);
    memcpy(wifi_config.ap.password, password_, password_length);
    wifi_config.ap.ssid_len = ssid_length;
    wifi_config.ap.channel = 1;
    wifi_config.ap.authmode = WIFI_AUTH_WPA2_PSK;
    wifi_config.ap.max_connection = 4;

    ap_netif_ = esp_netif_create_default_wifi_ap();
    ESP_RETURN_ON_FALSE(ap_netif_, ESP_ERR_NO_MEM, TAG, "AP interface creation failed");

    wifi_init_config_t config = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&config), TAG, "Wi-Fi initialization failed");
    wifi_initialized_ = true;

    ESP_RETURN_ON_ERROR(
        esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifiEventHandler, this),
        TAG, "Could not register AP event handler");

    ESP_RETURN_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM), TAG, "Wi-Fi storage setup failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_AP), TAG, "Wi-Fi AP mode setup failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_AP, &wifi_config), TAG, "Wi-Fi AP setup failed");
    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "Wi-Fi start failed");
    wifi_started_ = true;

    return ESP_OK;
}

esp_err_t ESP32WiFi::initHTTP()
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.send_wait_timeout = 1;
    ESP_RETURN_ON_ERROR(httpd_start(&server_, &config), TAG, "HTTP server start failed");

    const auto route = [this](const char* path, httpd_method_t method,
                             esp_err_t (*handler)(httpd_req_t*), bool websocket = false) {
        httpd_uri_t config{};
        config.uri = path;
        config.method = method;
        config.handler = handler;
        config.user_ctx = this;
        config.is_websocket = websocket;
        return config;
    };
    const httpd_uri_t routes[] = {
        route("/", HTTP_GET, handleIndex),
        route("/move", HTTP_GET, handleMove, true),
        route("/chassis", HTTP_GET, handleChassis),
        route("/chassis", HTTP_POST, handleChassis),
        route("/camera.jpg", HTTP_GET, handleCamera),
    };

    for (const auto& route : routes) {
        ESP_RETURN_ON_ERROR(httpd_register_uri_handler(server_, &route), TAG,
                            "Could not register HTTP route %s", route.uri);
    }

    return ESP_OK;
}

esp_err_t ESP32WiFi::begin(ChassisHandler chassisHandler, void* chassisContext)
{
    if (started_) {
        return ESP_OK;
    }

    chassis_handler_ = chassisHandler;
    chassis_context_ = chassisContext;

    ESP_RETURN_ON_ERROR(initSystem(), TAG, "System setup failed");

    motion_queue_ = xQueueCreate(1, sizeof(MotionSample));
    if (!motion_queue_) {
        stop();
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = initWiFi();
    if (err == ESP_OK) {
        err = initHTTP();
    }
    if (err != ESP_OK) {
        stop();
        return err;
    }

    started_ = true;
    ESP_LOGI(TAG, "Wi-Fi AP ready: %s", ssid_);
    return ESP_OK;
}

void ESP32WiFi::stop()
{
    started_ = false;

    if (server_ != nullptr) {
        httpd_stop(server_);
        server_ = nullptr;
    }

    if (wifi_started_) {
        esp_wifi_stop();
        wifi_started_ = false;
    }

    if (wifi_initialized_) {
        esp_event_handler_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, wifiEventHandler);
        esp_wifi_deinit();
        wifi_initialized_ = false;
    }

    if (ap_netif_ != nullptr) {
        esp_netif_destroy_default_wifi(ap_netif_);
        ap_netif_ = nullptr;
    }

    if (motion_queue_) {
        vQueueDelete(motion_queue_);
        motion_queue_ = nullptr;
    }
}

void ESP32WiFi::logAccessAddress() const
{
    esp_netif_ip_info_t ip{};
    if (ap_netif_ && esp_netif_get_ip_info(ap_netif_, &ip) == ESP_OK) {
        ESP_LOGI(TAG, "Open http://" IPSTR "/", IP2STR(&ip.ip));
    }
}

ESP32WiFi::Link ESP32WiFi::link() const
{
    const uint32_t before = link_loss_epoch_.load();
    wifi_sta_list_t stations{};
    const bool connected = esp_wifi_ap_get_sta_list(&stations) == ESP_OK && stations.num > 0;
    const uint32_t after = link_loss_epoch_.load();
    return {connected && before == after, after};
}

void ESP32WiFi::wifiEventHandler(void* arg, esp_event_base_t, int32_t event_id, void* data)
{
    auto& self = *static_cast<ESP32WiFi*>(arg);
    if (event_id == WIFI_EVENT_AP_STADISCONNECTED || event_id == WIFI_EVENT_AP_STOP) {
        // The controlling client may have left even when another station stays connected.
        ++self.link_loss_epoch_;
    }
    if (event_id == WIFI_EVENT_AP_STACONNECTED) {
        const auto* client = static_cast<const wifi_event_ap_staconnected_t*>(data);
        ESP_LOGI(TAG, "Wi-Fi client connected (AID %d)", client->aid);
    } else if (event_id == WIFI_EVENT_AP_STADISCONNECTED) {
        const auto* client = static_cast<const wifi_event_ap_stadisconnected_t*>(data);
        ESP_LOGI(TAG, "Wi-Fi client disconnected (AID %d)", client->aid);
    }
}

esp_err_t ESP32WiFi::handleIndex(httpd_req_t* request)
{
    ESP_RETURN_ON_ERROR(httpd_resp_set_type(request, "text/html; charset=utf-8"),
                        TAG, "Could not set page content type");
    ESP_RETURN_ON_ERROR(httpd_resp_set_hdr(request, "Cache-Control", "no-store"),
                        TAG, "Could not set page cache header");
    return httpd_resp_sendstr(request, index_html_start);
}

esp_err_t ESP32WiFi::handleCamera(httpd_req_t* request)
{
    const auto& self = *static_cast<ESP32WiFi*>(request->user_ctx);
    const auto status = self.requestChassis();
    if (status.state != ChassisState::Enabled || status.stopping || !status.vision_enabled) {
        return sendRequestError(request, RequestError::VisionUnavailable);
    }

    UvcPreview preview;
    const auto err = copyUvcPreview(preview);
    const std::unique_ptr<uint8_t, decltype(&heap_caps_free)> frame(preview.jpeg, heap_caps_free);
    ESP_RETURN_ON_ERROR(httpd_resp_set_hdr(request, "Cache-Control", "no-store"),
                        TAG, "Could not set camera cache header");
    if (err == ESP_ERR_NOT_FOUND) {
        ESP_RETURN_ON_ERROR(httpd_resp_set_status(request, "204 No Content"),
                            TAG, "Could not set empty camera status");
        return httpd_resp_send(request, nullptr, 0);
    }
    if (err != ESP_OK) {
        return httpd_resp_send_custom_err(request, "503 Service Unavailable", "Camera preview unavailable");
    }
    ESP_RETURN_ON_ERROR(httpd_resp_set_type(request, "image/jpeg"), TAG, "Could not set camera content type");
    char boxes[256] = "[";
    size_t used = 1;
    for (size_t i = 0; i < preview.face_count; ++i) {
        const auto& box = preview.faces[i];
        used += snprintf(boxes + used, sizeof(boxes) - used, "%s[%u,%u,%u,%u]", i ? "," : "",
                         static_cast<unsigned>(box.left), static_cast<unsigned>(box.top),
                         static_cast<unsigned>(box.right), static_cast<unsigned>(box.bottom));
    }
    boxes[used++] = ']';
    boxes[used] = '\0';
    ESP_RETURN_ON_ERROR(httpd_resp_set_hdr(request, "X-Face-Boxes", boxes),
                        TAG, "Could not set face boxes");
    return httpd_resp_send(request, reinterpret_cast<const char*>(frame.get()), preview.size);
}

ESP32WiFi::MotionSample ESP32WiFi::latestMotion() const
{
    MotionSample sample;
    if (motion_queue_) {
        xQueuePeek(motion_queue_, &sample, 0);
    }
    return sample;
}

esp_err_t ESP32WiFi::handleMove(httpd_req_t* request)
{
    if (httpd_ws_get_fd_info(request->handle, httpd_req_to_sockfd(request)) != HTTPD_WS_CLIENT_WEBSOCKET) {
        return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST, "WebSocket required");
    }

    httpd_ws_frame_t frame{};
    ESP_RETURN_ON_ERROR(httpd_ws_recv_frame(request, &frame, 0), TAG, "Read joystick frame header");
    uint8_t axes[2];
    if (frame.type != HTTPD_WS_TYPE_BINARY || frame.len != sizeof(axes) || !frame.final) {
        return ESP_ERR_INVALID_ARG;
    }
    frame.payload = axes;
    ESP_RETURN_ON_ERROR(httpd_ws_recv_frame(request, &frame, sizeof(axes)), TAG, "Read joystick axes");

    const int forward = static_cast<int>(axes[0]) - 100;
    const int left = static_cast<int>(axes[1]) - 100;
    if (forward > 100 || left > 100) {
        return ESP_ERR_INVALID_ARG;
    }
    const auto magnitude = std::max(100.0f, std::hypot(static_cast<float>(forward), static_cast<float>(left)));
    const DriveMotion motion{forward / magnitude, left / magnitude};
    auto& self = *static_cast<ESP32WiFi*>(request->user_ctx);
    const auto status = self.requestChassis();
    const auto now = esp_timer_get_time();
    const auto previous = self.latestMotion();
    if (!motion.stopped() && (status.state != ChassisState::Enabled || status.stopping ||
        (!previous.direction.stopped() && now - previous.received_at_us >= MotionTimeoutUs))) {
        return ESP_ERR_INVALID_STATE;
    }

    const MotionSample sample{motion, now};
    xQueueOverwrite(self.motion_queue_, &sample);
    httpd_ws_frame_t ack{};
    ack.type = HTTPD_WS_TYPE_BINARY;
    return httpd_ws_send_frame(request, &ack);
}

ESP32WiFi::ChassisStatus ESP32WiFi::requestChassis(ChassisRequest request) const
{
    return chassis_handler_ != nullptr ? chassis_handler_(chassis_context_, request) : ChassisStatus{};
}

esp_err_t ESP32WiFi::handleChassis(httpd_req_t* request)
{
    const auto* self = static_cast<ESP32WiFi*>(request->user_ctx);
    if (request->method == HTTP_GET) {
        return sendChassisState(request, self->requestChassis());
    }

    char body[sizeof("vision-off") - 1];
    const size_t length = request->content_len;
    if (length == 0 || length > sizeof(body)) {
        return sendRequestError(request, RequestError::InvalidChassisRequest);
    }
    if (!readRequestBody(request, body, length)) {
        return ESP_FAIL;
    }

    const std::string_view action(body, length);
    ChassisRequest command;
    if (action == "enable") {
        command = ChassisRequest::Enable;
    } else if (action == "disable") {
        command = ChassisRequest::Disable;
    } else if (action == "vision-on") {
        command = ChassisRequest::VisionOn;
    } else if (action == "vision-off") {
        command = ChassisRequest::VisionOff;
    } else {
        return sendRequestError(request, RequestError::InvalidChassisRequest);
    }

    const auto status = self->requestChassis(command);
    if (status.test_only || status.state == ChassisState::Offline) {
        return sendRequestError(request, RequestError::ChassisUnavailable);
    }
    if (command == ChassisRequest::Enable && status.stopping) {
        return sendRequestError(request, RequestError::ChassisBusy);
    }
    if (!status.accepted) {
        return sendRequestError(request, command == ChassisRequest::VisionOn
                                     ? RequestError::VisionUnavailable : RequestError::ChassisUnavailable);
    }
    if ((command == ChassisRequest::Disable && status.stopping) ||
        (command == ChassisRequest::VisionOff && status.vision_stopping)) {
        ESP_RETURN_ON_ERROR(httpd_resp_set_status(request, "202 Accepted"), TAG, "Could not set pending status");
    }
    return sendChassisState(request, status);
}
