#include "flight_controller.hpp"

#include <chrono>
#include <iostream>
#include <thread>

static void print_for(const FlightController& fc, int steps_half_sec) {
    for (int i = 0; i < steps_half_sec; ++i) {
        std::cout << "[test_flight] alt=" << fc.relative_altitude_m()
                  << " m  speed=" << fc.ground_speed_m_s()
                  << " m/s  yaw=" << fc.yaw_deg() << " deg\n";
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
}

int main() {
    FlightController fc;
    if (!fc.connect("udpin://0.0.0.0:14540", 15.0) || !fc.wait_until_armable(45.0)) {
        return 1;
    }

    constexpr float kTargetAltM = 3.0f;
    if (!fc.arm_and_takeoff(kTargetAltM)) {
        return 1;
    }

    bool reached = false;
    for (int i = 0; i < 30; ++i) {
        if (fc.relative_altitude_m() >= kTargetAltM - 0.5f) {
            reached = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
    if (!reached || !fc.start_offboard()) {
        return 1;
    }

    std::cout << "[test_flight] Forward 1.0 m/s\n";
    fc.set_velocity_body({1.0f, 0.0f, 0.0f, 0.0f});
    print_for(fc, 4);

    std::cout << "[test_flight] Brake\n";
    fc.set_velocity_body({});
    print_for(fc, 2);

    std::cout << "[test_flight] Yaw CW 30 deg/s\n";
    fc.set_velocity_body({0.0f, 0.0f, 0.0f, 30.0f});
    print_for(fc, 4);

   fc.stop_offboard();
    if (!fc.land()) {
        return 1;
    }

    for (int i = 0; i < 30 && fc.in_air(); ++i) {
        std::cout << "[test_flight] Landing... alt=" << fc.relative_altitude_m() << " m\n";
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }

    std::cout << "[test_flight] Landed! in_air=" << fc.in_air()
              << "  final_alt=" << fc.relative_altitude_m() << " m\n";
    return 0;
}