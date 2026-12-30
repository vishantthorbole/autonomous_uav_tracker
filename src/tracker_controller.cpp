#include "tracker_controller.hpp"

#include <cmath>

TrackerController::TrackerController(const TrackerConfig& cfg)
    : cfg_{cfg},
      yaw_pid_{cfg.yaw_kp, cfg.yaw_ki, cfg.yaw_kd,
               -cfg.max_yawspeed_deg_s, cfg.max_yawspeed_deg_s,
               cfg.yaw_integral_limit},
      fwd_pid_{cfg.fwd_kp, cfg.fwd_ki, cfg.fwd_kd,
               -cfg.max_forward_m_s, cfg.max_forward_m_s,
               cfg.fwd_integral_limit},
      alt_pid_{cfg.alt_kp, cfg.alt_ki, cfg.alt_kd,
               -cfg.max_down_m_s, cfg.max_down_m_s,
               cfg.alt_integral_limit} {}

void TrackerController::reset() {
    yaw_pid_.reset();
    fwd_pid_.reset();
    alt_pid_.reset();
}

TrackerOutput TrackerController::update(const TargetState& target,
                                        std::chrono::steady_clock::time_point now,
                                        float dt) {
    TrackerOutput out{};

    if (!std::isfinite(dt) || dt <= 0.0f) {
        out.status = TrackerStatus::InvalidDt;
        return out;
    }

    if (!target.detected) {
        reset();
        out.status = TrackerStatus::NoTarget;
        return out;
    }

    if (target.timestamp.time_since_epoch().count() == 0) {
        reset();
        out.status = TrackerStatus::StaleFrame;
        return out;
    }

    out.frame_age_ms =
        std::chrono::duration<double, std::milli>(now - target.timestamp).count();

    if (out.frame_age_ms < 0.0 || out.frame_age_ms > cfg_.max_frame_age_ms) {
        reset();
        out.status = TrackerStatus::StaleFrame;
        return out;
    }

    if (!std::isfinite(target.error_x) || !std::isfinite(target.error_y) ||
        !std::isfinite(target.area)) {
        reset();
        out.status = TrackerStatus::NoTarget;
        return out;
    }

    out.status = TrackerStatus::Tracking;

    // FRD body frame + OpenCV image coordinates:
    //   error_x > 0 (target right)      -> yawspeed_deg_s > 0 (turn CW)
    //   error_y > 0 (target below)      -> down_m_s > 0       (descend)
    //   area < desired_area (too far)   -> forward_m_s > 0    (move closer)
    out.cmd.yawspeed_deg_s = yaw_pid_.compute(target.error_x, dt);
    out.cmd.down_m_s = alt_pid_.compute(target.error_y, dt);

    if (target.area > 0.0f) {
        const float area_error = cfg_.desired_area - target.area;
        out.cmd.forward_m_s = fwd_pid_.compute(area_error, dt);
    } else {
        fwd_pid_.reset();
    }

    return out;
}