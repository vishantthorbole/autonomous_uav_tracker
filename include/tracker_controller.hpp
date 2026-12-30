#pragma once

#include <chrono>

#include "flight_controller.hpp"
#include "pid_controller.hpp"
#include "vision_tracker.hpp"

struct TrackerConfig {
    // Matches your VisionTracker outputs:
    //   error_x, error_y in [-1, 1]  (right > 0, down > 0)
    //   area in raw pixels^2         (from cv::contourArea, min_area = 500)
    float yaw_kp{35.0f};
    float yaw_ki{0.0f};
    float yaw_kd{5.0f};
    float max_yawspeed_deg_s{45.0f};
    float yaw_integral_limit{10.0f};

    float fwd_kp{0.0001f};
    float fwd_ki{0.0f};
    float fwd_kd{0.00001f};
    float max_forward_m_s{1.5f};
    float fwd_integral_limit{5000.0f};
    float desired_area{20000.0f};

    float alt_kp{0.8f};
    float alt_ki{0.0f};
    float alt_kd{0.1f};
    float max_down_m_s{0.6f};
    float alt_integral_limit{0.3f};

    double max_frame_age_ms{200.0};
};

enum class TrackerStatus {
    Tracking,
    NoTarget,
    StaleFrame,
    InvalidDt
};

struct TrackerOutput {
    TrackerStatus status{TrackerStatus::NoTarget};
    VelocityCommand cmd{};
    double frame_age_ms{0.0};
};

class TrackerController {
public:
    explicit TrackerController(const TrackerConfig& cfg = TrackerConfig{});

    TrackerOutput update(const TargetState& target,
                         std::chrono::steady_clock::time_point now,
                         float dt);
    void reset();

private:
    TrackerConfig cfg_;
    PIDController yaw_pid_;
    PIDController fwd_pid_;
    PIDController alt_pid_;
};