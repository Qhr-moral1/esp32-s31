#pragma once

#include <esp_err.h>

namespace RobotServo {

esp_err_t SetAngle(float degrees);
esp_err_t Release();

}  // namespace RobotServo
