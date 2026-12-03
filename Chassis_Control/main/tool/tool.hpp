#pragma once

class SpeedPID {
public:
    struct Gains {
        float kp = 0.0f;
        float ki = 0.0f;
        float kd = 0.0f;

        bool valid() const;
    };

    float update(const Gains& gains, float error, float dt);
    void reset();

private:
    float integral_ = 0.0f;
    float previous_error_ = 0.0f;
    bool has_previous_ = false;
};
