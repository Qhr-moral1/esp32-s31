#include "uvc_vision.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <memory>
#include <new>
#include <utility>

#include "dl_image_jpeg.hpp"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "human_face_detect.hpp"
#include "pedestrian_detect.hpp"
#include "usb/usb_host.h"
#include "usb/uvc_host.h"

namespace RobotVision {
namespace {

constexpr char TAG[] = "uvc_vision";
constexpr size_t JPEG_CAPACITY = 512 * 1024;
constexpr int64_t FRAME_TIMEOUT_US = 2000000;

std::atomic<uint32_t> camera_id{0};
std::atomic<bool> camera_disconnected{false};
SemaphoreHandle_t frame_lock = nullptr;
uint8_t* latest_jpeg = nullptr;
uint8_t* working_jpeg = nullptr;
size_t latest_size = 0;
Preview preview;
int64_t preview_capture_us = 0;
int64_t last_frame_us = 0;
uvc_host_stream_hdl_t stream = nullptr;
std::unique_ptr<PedestrianDetect> detector;
std::unique_ptr<HumanFaceDetect> face_detector;
bool first_frame = true;

void usbEvents(void*) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    for (;;) {
        uint32_t events = 0;
        if (usb_host_lib_handle_events(portMAX_DELAY, &events) == ESP_OK &&
            (events & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS)) {
            (void)usb_host_device_free_all();
        }
    }
}

void cameraEvent(const uvc_host_driver_event_data_t* event, void*) {
    if (event->type == UVC_HOST_DRIVER_EVENT_DEVICE_CONNECTED) {
        const auto& device = event->device_connected;
        camera_id.store((static_cast<uint32_t>(device.uvc_stream_index) << 8) | device.dev_addr);
        ESP_LOGI(TAG, "USB UVC camera found, address=%u, formats=%zu", device.dev_addr,
                 device.frame_info_num);
    }
}

void streamEvent(const uvc_host_stream_event_data_t* event, void*) {
    if (event->type == UVC_HOST_DEVICE_DISCONNECTED) {
        camera_disconnected.store(true);
        ESP_LOGW(TAG, "USB camera disconnected");
    } else if (event->type == UVC_HOST_TRANSFER_ERROR) {
        ESP_LOGW(TAG, "USB camera transfer error: %s",
                 esp_err_to_name(event->transfer_error.error));
    }
}

bool receiveFrame(const uvc_host_frame_t* frame, void*) {
    if (frame->data_len > 0 && frame->data_len <= JPEG_CAPACITY &&
        xSemaphoreTake(frame_lock, 0) == pdTRUE) {
        std::memcpy(latest_jpeg, frame->data, frame->data_len);
        latest_size = frame->data_len;
        xSemaphoreGive(frame_lock);
    }
    // 已复制到自己的缓冲区，立即归还 UVC 帧。
    return true;
}

esp_err_t chooseFormat(uvc_host_stream_config_t& config) {
    const uint32_t id = camera_id.load();
    config.usb.dev_addr = static_cast<uint8_t>(id);
    config.usb.uvc_stream_index = static_cast<uint8_t>(id >> 8);
    if (config.usb.dev_addr == 0) {
        return ESP_ERR_NOT_FOUND;
    }

    size_t count = 0;
    ESP_RETURN_ON_ERROR(
        uvc_host_get_frame_list(config.usb.dev_addr, config.usb.uvc_stream_index, nullptr, &count),
        TAG, "Cannot read camera formats");
    if (count == 0 || count > 256) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    std::unique_ptr<uvc_host_frame_info_t[]> frames(new (std::nothrow)
                                                        uvc_host_frame_info_t[count]{});
    if (!frames) {
        return ESP_ERR_NO_MEM;
    }
    ESP_RETURN_ON_ERROR(
        uvc_host_get_frame_list(config.usb.dev_addr, config.usb.uvc_stream_index,
                                reinterpret_cast<uvc_host_frame_info_t(*)[]>(frames.get()), &count),
        TAG, "Cannot read camera formats");
    unsigned best_distance = 0;
    for (size_t i = 0; i < count; ++i) {
        const auto& f = frames[i];
        if (f.format != UVC_VS_FORMAT_MJPEG || !f.h_res || !f.v_res || f.h_res > 1280 ||
            f.v_res > 720) {
            continue;
        }
        constexpr int target_pixels = 320 * 240;
        const auto distance =
            static_cast<unsigned>(std::abs(static_cast<int>(f.h_res * f.v_res) - target_pixels));
        if (!config.vs_format.h_res || distance < best_distance) {
            best_distance = distance;
            config.vs_format = {
                .h_res = f.h_res,
                .v_res = f.v_res,
                .fps = 0.0f,
                .format = UVC_VS_FORMAT_MJPEG,
            };
        }
    }
    return config.vs_format.h_res ? ESP_OK : ESP_ERR_NOT_SUPPORTED;
}

}  // namespace

esp_err_t Start() {
    uvc_host_stream_config_t config{};
    ESP_RETURN_ON_ERROR(chooseFormat(config), TAG,
                        "No compatible USB camera (requires MJPEG up to 1280x720)");
    if (!detector) {
        detector.reset(new (std::nothrow) PedestrianDetect);
        if (!detector) {
            return ESP_ERR_NO_MEM;
        }
    }
    if (!face_detector) {
        face_detector.reset(new (std::nothrow) HumanFaceDetect);
        if (!face_detector) {
            return ESP_ERR_NO_MEM;
        }
    }
    if (!preview.jpeg) {
        preview.jpeg = static_cast<uint8_t*>(heap_caps_malloc(JPEG_CAPACITY, MALLOC_CAP_SPIRAM));
    }
    if (!latest_jpeg) {
        latest_jpeg =
            static_cast<uint8_t*>(heap_caps_aligned_alloc(64, JPEG_CAPACITY, MALLOC_CAP_SPIRAM));
    }
    if (!working_jpeg) {
        working_jpeg =
            static_cast<uint8_t*>(heap_caps_aligned_alloc(64, JPEG_CAPACITY, MALLOC_CAP_SPIRAM));
    }
    if (!latest_jpeg || !working_jpeg || !preview.jpeg) {
        return ESP_ERR_NO_MEM;
    }

    config.frame_cb = receiveFrame;
    config.event_cb = streamEvent;
    config.advanced.number_of_frame_buffers = 2;
    config.advanced.frame_size = JPEG_CAPACITY;
    config.advanced.frame_heap_caps = MALLOC_CAP_SPIRAM;
    config.advanced.number_of_urbs = 3;
    config.advanced.urb_size = 8192;
    camera_disconnected.store(false);
    ESP_RETURN_ON_ERROR(uvc_host_stream_open(&config, pdMS_TO_TICKS(500), &stream), TAG,
                        "USB camera could not open");
    ESP_RETURN_ON_ERROR(uvc_host_stream_start(stream), TAG, "USB camera stream could not start");
    last_frame_us = esp_timer_get_time();
    first_frame = true;
    ESP_LOGI(TAG, "Streaming MJPEG %ux%u", config.vs_format.h_res, config.vs_format.v_res);
    return ESP_OK;
}

esp_err_t Stop() {
    const auto stream_err = stream ? uvc_host_stream_close(stream) : ESP_OK;
    if (stream_err == ESP_OK) {
        stream = nullptr;
        xSemaphoreTake(frame_lock, portMAX_DELAY);
        latest_size = 0;
        heap_caps_free(latest_jpeg);
        heap_caps_free(working_jpeg);
        heap_caps_free(preview.jpeg);
        latest_jpeg = nullptr;
        working_jpeg = nullptr;
        preview = {};
        preview_capture_us = 0;
        xSemaphoreGive(frame_lock);
        detector.reset();
        face_detector.reset();
    }
    return stream_err;
}

esp_err_t ReadPersonCenter(std::optional<float>& center) {
    center.reset();
    if (camera_disconnected.load()) {
        return ESP_ERR_NOT_FOUND;
    }

    size_t size = 0;
    if (xSemaphoreTake(frame_lock, 0) == pdTRUE) {
        if (latest_size) {
            std::swap(latest_jpeg, working_jpeg);
            size = std::exchange(latest_size, 0);
        }
        xSemaphoreGive(frame_lock);
    }
    const bool timed_out = esp_timer_get_time() - last_frame_us >= FRAME_TIMEOUT_US;
    if (!size) {
        return timed_out ? ESP_ERR_TIMEOUT : ESP_OK;
    }

    jpeg_decode_picture_info_t info{};
    if (jpeg_decoder_get_info(working_jpeg, size, &info) != ESP_OK || !info.width || !info.height ||
        info.width > 1280 || info.height > 720 || info.sample_method == JPEG_DOWN_SAMPLING_GRAY) {
        return timed_out ? ESP_ERR_INVALID_RESPONSE : ESP_OK;
    }
    const dl::image::jpeg_img_t jpeg{.data = working_jpeg, .data_len = size};
    auto image = dl::image::hw_decode_jpeg(jpeg, dl::image::DL_IMAGE_PIX_TYPE_RGB565LE);
    if (!image.data) {
        return timed_out ? ESP_ERR_INVALID_RESPONSE : ESP_OK;
    }
    last_frame_us = esp_timer_get_time();
    if (first_frame) {
        ESP_LOGI(TAG, "First camera frame decoded: %ux%u", info.width, info.height);
        first_frame = false;
    }

    int largest_area = 0;
    for (const auto& person : detector->run(image)) {
        const auto& box = person.box;
        if (box.size() < 4) {
            continue;
        }
        const int width = box[2] - box[0];
        const int height = box[3] - box[1];
        if (width > 0 && height > 0 && width * height > largest_area) {
            largest_area = width * height;
            center = std::clamp((box[0] + box[2]) / (2.0f * info.width), 0.0f, 1.0f);
        }
    }
    std::array<FaceBox, 8> faces{};
    size_t count = 0;
    const auto normalize = [](int coordinate, int extent) {
        return static_cast<uint16_t>(std::clamp(coordinate, 0, extent) * 10000 / extent);
    };
    for (const auto& face : face_detector->run(image)) {
        const auto& b = face.box;
        if (b.size() < 4) {
            continue;
        }
        const FaceBox box{
            normalize(b[0], info.width),
            normalize(b[1], info.height),
            normalize(b[2], info.width),
            normalize(b[3], info.height),
        };
        if (box.left < box.right && box.top < box.bottom) {
            faces[count++] = box;
            if (count == faces.size()) {
                break;
            }
        }
    }
    heap_caps_free(image.data);

    xSemaphoreTake(frame_lock, portMAX_DELAY);
    std::memcpy(preview.jpeg, working_jpeg, size);
    preview.size = size;
    preview.faces = faces;
    preview.face_count = count;
    preview_capture_us = esp_timer_get_time();
    xSemaphoreGive(frame_lock);
    return ESP_OK;
}

esp_err_t CopyPreview(Preview& frame) {
    frame = {};
    if (!frame_lock || camera_disconnected.load() || xSemaphoreTake(frame_lock, 1) != pdTRUE) {
        return ESP_ERR_NOT_FOUND;
    }

    if (!preview.size || esp_timer_get_time() - preview_capture_us >= 1000000) {
        xSemaphoreGive(frame_lock);
        return ESP_ERR_NOT_FOUND;
    }

    auto* jpeg = static_cast<uint8_t*>(heap_caps_malloc(preview.size, MALLOC_CAP_SPIRAM));
    if (!jpeg) {
        xSemaphoreGive(frame_lock);
        return ESP_ERR_NO_MEM;
    }
    std::memcpy(jpeg, preview.jpeg, preview.size);
    frame = preview;
    frame.jpeg = jpeg;
    xSemaphoreGive(frame_lock);
    return ESP_OK;
}

esp_err_t Initialize() {
    frame_lock = xSemaphoreCreateMutex();
    if (!frame_lock) {
        return ESP_ERR_NO_MEM;
    }

    usb_host_config_t usb_config{};
    usb_config.intr_flags = ESP_INTR_FLAG_LOWMED;
    const auto host_err = usb_host_install(&usb_config);
    if (host_err != ESP_OK) {
        vSemaphoreDelete(frame_lock);
        frame_lock = nullptr;
        return host_err;
    }
    TaskHandle_t usb_events_task = nullptr;
    if (xTaskCreate(usbEvents, "usb_host", 4096, nullptr, 10, &usb_events_task) != pdPASS) {
        (void)usb_host_uninstall();
        vSemaphoreDelete(frame_lock);
        frame_lock = nullptr;
        return ESP_ERR_NO_MEM;
    }

    uvc_host_driver_config_t uvc_config{};
    uvc_config.driver_task_stack_size = 4096;
    uvc_config.driver_task_priority = 11;
    uvc_config.xCoreID = tskNO_AFFINITY;
    uvc_config.create_background_task = true;
    uvc_config.event_cb = cameraEvent;
    const auto err = uvc_host_install(&uvc_config);
    if (err != ESP_OK) {
        vTaskDelete(usb_events_task);
        (void)usb_host_uninstall();
        vSemaphoreDelete(frame_lock);
        frame_lock = nullptr;
        return err;
    }
    xTaskNotifyGive(usb_events_task);
    return ESP_OK;
}

}  // namespace RobotVision
