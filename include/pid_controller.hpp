#pragma once
class PIDController
{
public:
    PIDController(float kp, float ki, float kd, float min_output, float max_output, float integral_limit);
    float compute(float error, float dt);
    void reset();

private:
    float kp_{0.0f};
    float ki_{0.0f};

    float kd_{0.0f};

    float min_output_{0.0f};

    float max_output_{0.0f};

    float integral_limit_{0.0f};

    float integral_{0.0f};
    float prev_error_{0.0f};
    bool first_run_{true};
};