#pragma once

struct DriveMotion {
    float forward = 0.0f;
    float left = 0.0f;

    bool stopped() const { return forward == 0.0f && left == 0.0f; }
    bool operator==(const DriveMotion&) const = default;
};
