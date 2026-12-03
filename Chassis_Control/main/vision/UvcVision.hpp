#pragma once

#include <array>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

struct VisionHardware;

extern const VisionHardware UVC_VISION;
esp_err_t initUvcVision();

struct PreviewFace {
    uint16_t left, top, right, bottom; // 0–10000，按原图宽高归一化
};

struct UvcPreview {
    uint8_t* jpeg = nullptr; // 调用方用 heap_caps_free 释放
    size_t size = 0;
    std::array<PreviewFace, 8> faces{};
    size_t face_count = 0;
};

esp_err_t copyUvcPreview(UvcPreview& frame);
