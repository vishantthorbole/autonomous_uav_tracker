#include "tracker_controller.hpp"

#include <chrono>
#include <iostream>

static const char* to_string(TrackerStatus s) {
    switch (s) {
        case TrackerStatus::Tracking:   return "Tracking";
        case TrackerStatus::NoTarget:   return "NoTarget";
        case TrackerStatus::StaleFrame: return "StaleFrame";
        case TrackerStatus::InvalidDt:  return "InvalidDt";
    }
    return "Unknown";
}

static void print_case(const char* label, const TrackerOutput& out) {
    std::cout << "[" << label << "] status=" << to_string(out.status)
              << "  age=" << out.frame_age_ms << " ms"
              << "  fwd=" << out.cmd.forward_m_s << " m/s"
              << "  down=" << out.cmd.down_m_s << " m/s"
              << "  yaw=" << out.cmd.yawspeed_deg_s << " deg/s\n";
}

int main() {
    using Clock = std::chrono::steady_clock;
    constexpr float kDt = 0.05f; // 20 Hz

    TrackerController tc;
    const auto now = Clock::now();

    // 1. Target right & too far -> expect yaw > 0, fwd > 0, down = 0
    print_case("right+far",
               tc.update({true, 0.5f, 0.0f, 8000.0f, now}, now, kDt));

    tc.reset();

    // 2. Target left, below & too close -> expect yaw < 0, down > 0, fwd < 0
    print_case("left+down+close",
               tc.update({true, -0.4f, 0.5f, 30000.0f, now}, now, kDt));

    tc.reset();

    // 3. Target centered & at desired size -> expect all 0
    print_case("centered",
               tc.update({true, 0.0f, 0.0f, 20000.0f, now}, now, kDt));

    // 4. Target lost -> NoTarget, hover
    print_case("lost",
               tc.update({false, 0.5f, 0.5f, 8000.0f, now}, now, kDt));

    // 5. Stale frame (350 ms old) -> StaleFrame, hover
    print_case("stale_350ms",
               tc.update({true, 0.5f, 0.0f, 8000.0f,
                          now - std::chrono::milliseconds(350)}, now, kDt));

    // 6. Unset timestamp -> StaleFrame, hover
    print_case("unset_ts",
               tc.update({true, 0.5f, 0.0f, 8000.0f, {}}, now, kDt));

    // 7. Invalid dt -> InvalidDt, hover
    print_case("bad_dt",
               tc.update({true, 0.5f, 0.0f, 8000.0f, now}, now, 0.0f));

    return 0;
}