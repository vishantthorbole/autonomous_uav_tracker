#include "pid_controller.hpp"
#include <algorithm>
PIDController::PIDController(float kp, float ki, float kd, float min_output, float max_output, float integral_limit) : kp_(kp), ki_(ki), kd_(kd),
                                                                                                                        min_output_(min_output), max_output_(max_output), integral_limit_(integral_limit) {}
void PIDController::reset()
{
    prev_error_ = 0.0f;
    integral_ = 0.0f;
    first_run_ = true;
}
float PIDController::compute(float error, float dt)
{
    if (dt <= 0.0f)
    {
        return 0.0f;
    }
    float P = kp_ * error;
    integral_ += error * dt;
    integral_ = std::clamp(integral_, -integral_limit_, integral_limit_);
    float I = ki_ * integral_;
    float D = 0.0f;
    if (first_run_)
    {

        first_run_ = false;
    }
    else
    {
        D = kd_ * (error - prev_error_) / dt;
    }
    prev_error_ = error;
    return std::clamp(P + I + D, min_output_, max_output_);
}
