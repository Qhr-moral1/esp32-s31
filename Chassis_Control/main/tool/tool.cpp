#include "tool.hpp"

#include <algorithm>
#include <cmath>

bool SpeedPID::Gains::valid() const
{
    return std::isfinite(kp) && kp > 0.0f &&
           std::isfinite(ki) && ki >= 0.0f &&
           std::isfinite(kd) && kd >= 0.0f;
}

float SpeedPID::update(const Gains& gains, float error, float dt)
{
    const float derivative = has_previous_ ? (error - previous_error_) / dt : 0.0f;
    const float proportional_derivative = gains.kp * error + gains.kd * derivative;
    const float increment = gains.ki * error * dt;
    const float integral = std::clamp(integral_ + increment, -1.0f, 1.0f);
    const float output = proportional_derivative + integral;

    // 输出饱和时，只允许积分朝恢复输出范围的方向变化。
    if (!(output > 1.0f && increment > 0.0f) && !(output < -1.0f && increment < 0.0f)) {
        integral_ = integral;
    }

    previous_error_ = error;
    has_previous_ = true;
    return std::clamp(output, -1.0f, 1.0f);
}

void SpeedPID::reset()
{
    *this = {};
}
