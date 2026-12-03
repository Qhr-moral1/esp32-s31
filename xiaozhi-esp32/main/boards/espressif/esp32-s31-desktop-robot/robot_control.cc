#include "robot_control.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>

#include <esp_check.h>
#include <esp_heap_caps.h>
#include <esp_netif.h>
#include <esp_timer.h>
#include <lwip/sockets.h>

#include "robot_servo.h"
#include "uvc_vision.h"

namespace {

constexpr char TAG[] = "robot_control";
constexpr uint16_t WEB_PORT = 8080;
constexpr float CENTER_TOLERANCE = 0.08f;
constexpr float MAX_ANGLE = 45.0f;
constexpr float MAX_STEP = 2.0f;
constexpr float MANUAL_STEP = 15.0f;
constexpr int64_t SERVO_TEST_DURATION_US = 700000;

extern const char page_start[] asm("_binary_robot_control_html_start");

}  // namespace

void RobotControl::Start() {
    if (xTaskCreate([](void* arg) { static_cast<RobotControl*>(arg)->Run(); }, "robot_vision", 8192,
                    this, 4, &task_) != pdPASS) {
        ESP_LOGE(TAG, "Could not create vision task");
    }
}

void RobotControl::SetOnline(bool online) {
    {
        std::lock_guard lock(mutex_);
        online_ = online;
        if (!online && (state_ == State::Starting || state_ == State::Active)) {
            state_ = State::Stopping;
        }
        if (!online && servo_deadline_us_) {
            servo_deadline_us_ = esp_timer_get_time();
        }
    }
    if (task_) {
        xTaskNotifyGive(task_);
    }
}

void RobotControl::VisionFailed(esp_err_t error) {
    ESP_LOGW(TAG, "Vision stopped: %s", esp_err_to_name(error));
    std::lock_guard lock(mutex_);
    if (state_ != State::Stopping) {
        vision_error_ = error;
        state_ = State::Stopping;
    }
}

void RobotControl::Run() {
    {
        const auto err = RobotVision::Initialize();
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "USB vision unavailable: %s", esp_err_to_name(err));
        }
        std::lock_guard lock(mutex_);
        vision_error_ = err;
        state_ = err == ESP_OK ? State::Off : State::Unavailable;
    }

    for (;;) {
        bool online;
        State state;
        {
            std::lock_guard lock(mutex_);
            online = online_;
            state = state_;
            if (servo_deadline_us_ &&
                (esp_timer_get_time() >= servo_deadline_us_ || state == State::Starting)) {
                if (RobotServo::Release() == ESP_OK) {
                    servo_deadline_us_ = 0;
                }
            }
        }

        if (state == State::Stopping) {
            const auto servo_err = RobotServo::Release();
            const auto err = RobotVision::Stop();
            if (servo_err == ESP_OK && err == ESP_OK) {
                std::lock_guard lock(mutex_);
                state_ = vision_error_ == ESP_OK ? State::Off : State::Error;
            } else {
                ESP_LOGW(TAG, "Vision cleanup will retry: %s",
                         esp_err_to_name(servo_err != ESP_OK ? servo_err : err));
            }
        }

        if (!online && server_) {
            if (httpd_stop(server_) == ESP_OK) {
                server_ = nullptr;
            }
        } else if (online && !server_) {
            if (const auto err = StartWeb(); err != ESP_OK) {
                ESP_LOGW(TAG, "Control page unavailable: %s", esp_err_to_name(err));
                ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000));
                continue;
            }
        }

        if (state == State::Starting) {
            const auto servo_err = RobotServo::Release();
            const auto err = servo_err == ESP_OK ? RobotVision::Start() : servo_err;
            if (err != ESP_OK) {
                VisionFailed(err);
            } else {
                std::lock_guard lock(mutex_);
                if (state_ == State::Starting) {
                    state_ = State::Active;
                }
            }
        } else if (state == State::Active) {
            std::optional<float> center;
            const auto err = RobotVision::ReadPersonCenter(center);
            if (err != ESP_OK) {
                VisionFailed(err);
            } else if (center && std::fabs(*center - 0.5f) > CENTER_TOLERANCE) {
                const float step = std::clamp(8.0f * (*center - 0.5f), -MAX_STEP, MAX_STEP);
                esp_err_t servo_err = ESP_OK;
                {
                    std::lock_guard lock(mutex_);
                    const float next = std::clamp(servo_target_deg_ + step, -MAX_ANGLE, MAX_ANGLE);
                    if (state_ == State::Active && next != servo_target_deg_) {
                        servo_err = RobotServo::SetAngle(next);
                        if (servo_err == ESP_OK) {
                            servo_target_deg_ = next;
                        }
                    }
                }
                if (servo_err != ESP_OK) {
                    VisionFailed(servo_err);
                }
            }
        }
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(state == State::Stopping ? 250 : 50));
    }
}

esp_err_t RobotControl::StartWeb() {
    auto* sta = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    ESP_RETURN_ON_FALSE(sta, ESP_ERR_INVALID_STATE, TAG, "Wi-Fi station unavailable");
    struct ifreq iface{};
    ESP_RETURN_ON_ERROR(esp_netif_get_netif_impl_name(sta, iface.ifr_name), TAG,
                        "Could not get the station interface");
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = WEB_PORT;
    config.ctrl_port += 1;
    config.if_name = &iface;
    config.max_open_sockets = 3;
    config.lru_purge_enable = true;
    config.send_wait_timeout = 2;
    config.recv_wait_timeout = 2;

    ESP_RETURN_ON_ERROR(httpd_start(&server_, &config), TAG, "Could not start HTTP server");
    const httpd_uri_t routes[] = {
        {.uri = "/", .method = HTTP_GET, .handler = ServePage, .user_ctx = this},
        {.uri = "/vision", .method = HTTP_GET, .handler = ServeVision, .user_ctx = this},
        {.uri = "/vision", .method = HTTP_POST, .handler = ServeVision, .user_ctx = this},
        {.uri = "/camera.jpg", .method = HTTP_GET, .handler = ServeCamera, .user_ctx = this},
        {.uri = "/servo", .method = HTTP_POST, .handler = ServeServo, .user_ctx = this},
    };
    for (const auto& route : routes) {
        const auto err = httpd_register_uri_handler(server_, &route);
        if (err != ESP_OK) {
            httpd_stop(server_);
            server_ = nullptr;
            return err;
        }
    }

    esp_netif_ip_info_t ip{};
    if (esp_netif_get_ip_info(sta, &ip) == ESP_OK) {
        ESP_LOGI(TAG, "Open http://" IPSTR ":%u/", IP2STR(&ip.ip), WEB_PORT);
    }
    return ESP_OK;
}

esp_err_t RobotControl::ServePage(httpd_req_t* req) {
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_sendstr(req, page_start);
}

esp_err_t RobotControl::ServeVision(httpd_req_t* req) {
    return static_cast<RobotControl*>(req->user_ctx)->UpdateVision(req);
}

esp_err_t RobotControl::ServeServo(httpd_req_t* req) {
    char command[7]{};
    if (req->content_len != 0 ||
        httpd_req_get_hdr_value_str(req, "X-Robot-Servo", command, sizeof(command)) != ESP_OK) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing X-Robot-Servo command");
    }
    float step = 0.0f;
    const bool stop = std::strcmp(command, "stop") == 0;
    if (std::strcmp(command, "left") == 0) {
        step = -MANUAL_STEP;
    } else if (std::strcmp(command, "right") == 0) {
        step = MANUAL_STEP;
    } else if (!stop && std::strcmp(command, "center") != 0) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid X-Robot-Servo command");
    }

    auto& control = *static_cast<RobotControl*>(req->user_ctx);
    esp_err_t error = ESP_ERR_INVALID_STATE;
    float target = 0.0f;
    {
        std::lock_guard lock(control.mutex_);
        if (control.online_ && (control.state_ == State::Off || control.state_ == State::Error ||
                                control.state_ == State::Unavailable)) {
            if (stop) {
                error = RobotServo::Release();
                if (error == ESP_OK) {
                    control.servo_deadline_us_ = 0;
                }
            } else {
                if (step != 0.0f) {
                    target = std::clamp(control.servo_target_deg_ + step, -MAX_ANGLE, MAX_ANGLE);
                }
                error = RobotServo::SetAngle(target);
                if (error == ESP_OK) {
                    control.servo_target_deg_ = target;
                }
                control.servo_deadline_us_ = esp_timer_get_time() + SERVO_TEST_DURATION_US;
            }
            target = control.servo_target_deg_;
            xTaskNotifyGive(control.task_);
        }
    }

    if (error == ESP_ERR_INVALID_STATE) {
        return httpd_resp_send_custom_err(req, "409 Conflict",
                                          "Disable vision before testing the servo");
    }
    if (error != ESP_OK) {
        return httpd_resp_send_custom_err(req, "503 Service Unavailable", esp_err_to_name(error));
    }
    char angle[12];
    std::snprintf(angle, sizeof(angle), "%.2f", static_cast<double>(target));
    httpd_resp_set_hdr(req, "X-Robot-Servo-Angle", angle);
    return httpd_resp_sendstr(req, "OK");
}

esp_err_t RobotControl::UpdateVision(httpd_req_t* req) {
    char command[4]{};
    if (req->method == HTTP_POST &&
        (req->content_len != 0 ||
         httpd_req_get_hdr_value_str(req, "X-Robot-Vision", command, sizeof(command)) != ESP_OK ||
         (std::strcmp(command, "on") != 0 && std::strcmp(command, "off") != 0))) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                                   "Expected X-Robot-Vision: on or off");
    }

    const char* name;
    esp_err_t error;
    {
        std::lock_guard lock(mutex_);
        if (req->method == HTTP_POST && online_) {
            if (std::strcmp(command, "on") == 0 &&
                (state_ == State::Off || state_ == State::Error)) {
                vision_error_ = ESP_OK;
                state_ = State::Starting;
            } else if (std::strcmp(command, "off") == 0 &&
                       (state_ == State::Starting || state_ == State::Active)) {
                state_ = State::Stopping;
            }
            xTaskNotifyGive(task_);
        }
        switch (state_) {
            case State::Off:
                name = "off";
                break;
            case State::Starting:
                name = "starting";
                break;
            case State::Active:
                name = "active";
                break;
            case State::Stopping:
                name = "stopping";
                break;
            case State::Error:
                name = "error";
                break;
            default:
                name = "unavailable";
                break;
        }
        error = vision_error_;
    }

    char body[128];
    std::snprintf(body, sizeof(body), R"({"state":"%s","error":"%s"})", name,
                  esp_err_to_name(error));
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, body);
}

esp_err_t RobotControl::ServeCamera(httpd_req_t* req) {
    auto& control = *static_cast<RobotControl*>(req->user_ctx);
    bool active;
    {
        std::lock_guard lock(control.mutex_);
        active = control.online_ && control.state_ == State::Active;
    }
    RobotVision::Preview preview;
    const auto err = active ? RobotVision::CopyPreview(preview) : ESP_ERR_NOT_FOUND;
    const std::unique_ptr<uint8_t, decltype(&heap_caps_free)> jpeg(preview.jpeg, heap_caps_free);
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    if (err == ESP_ERR_NOT_FOUND) {
        httpd_resp_set_status(req, "204 No Content");
        return httpd_resp_send(req, nullptr, 0);
    }
    if (err != ESP_OK) {
        return httpd_resp_send_custom_err(req, "503 Service Unavailable",
                                          "Camera preview unavailable");
    }
    httpd_resp_set_type(req, "image/jpeg");
    char boxes[256] = "[";
    size_t used = 1;
    for (size_t i = 0; i < preview.face_count; ++i) {
        const auto& box = preview.faces[i];
        used += std::snprintf(boxes + used, sizeof(boxes) - used, "%s[%u,%u,%u,%u]", i ? "," : "",
                              static_cast<unsigned>(box.left), static_cast<unsigned>(box.top),
                              static_cast<unsigned>(box.right), static_cast<unsigned>(box.bottom));
    }
    boxes[used++] = ']';
    boxes[used] = '\0';
    httpd_resp_set_hdr(req, "X-Face-Boxes", boxes);
    return httpd_resp_send(req, reinterpret_cast<const char*>(jpeg.get()), preview.size);
}
