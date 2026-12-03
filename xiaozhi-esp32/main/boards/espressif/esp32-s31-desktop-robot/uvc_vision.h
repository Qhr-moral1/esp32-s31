#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "esp_err.h"

namespace RobotVision {

struct FaceBox {
    uint16_t left, top, right, bottom;  // Coordinates scaled to 0–10000.
};

struct Preview {
    uint8_t* jpeg = nullptr;  // Caller releases with heap_caps_free.
    size_t size = 0;
    std::array<FaceBox, 8> faces{};
    size_t face_count = 0;
};

// The vision task owns the camera stream.
esp_err_t Initialize();
esp_err_t Start();
esp_err_t Stop();
esp_err_t ReadPersonCenter(std::optional<float>& center);

// The HTTP server copies the latest completed frame under the frame lock.
esp_err_t CopyPreview(Preview& frame);

}  // namespace RobotVision
