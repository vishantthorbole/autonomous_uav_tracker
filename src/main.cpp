#include "flight_controller.hpp"
#include "tracker_controller.hpp"

#include <chrono>
#include <csignal>
#include <iostream>
#include <thread>

namespace
{

    volatile std::sig_atomic_t g_stop_requested = 0;

    void handle_sigint(int)
    {
        g_stop_requested = 1;
    }

    const char *to_string(TrackerStatus s)
    {
        switch (s)
        {
        case TrackerStatus::Tracking:
            return "Tracking";
        case TrackerStatus::NoTarget:
            return "NoTarget";
        case TrackerStatus::StaleFrame:
            return "StaleFrame";
        case TrackerStatus::InvalidDt:
            return "InvalidDt";
        }
        return "Unknown";
    }

    TargetState make_synthetic_target(double elapsed_s,
                                      std::chrono::steady_clock::time_point now)
    {
        TargetState target{};
        target.timestamp = now;

        if (elapsed_s < 3.0)
        {
            // Phase 1: target on the right, at desired distance -> yaw CW
            target.detected = true;
            target.error_x = 0.5f;
            target.area = 20000.0f;
        }
        else if (elapsed_s < 6.0)
        {
            // Phase 2: target centered, too far -> move forward
            target.detected = true;
            target.area = 10000.0f;
        }
        else if (elapsed_s < 8.0)
        {
            // Phase 3: camera froze with old "right & far" data -> must trigger StaleFrame and brake
            target.detected = true;
            target.error_x = 0.5f;
            target.area = 10000.0f;
            target.timestamp = now - std::chrono::milliseconds(350);
        }
        else
        {
            // Phase 4: target lost -> NoTarget, hover
            target.detected = false;
        }
        return target;
    }

} // namespace

int main()
{
    using Clock = std::chrono::steady_clock;

    std::signal(SIGINT, handle_sigint);

    FlightController fc;
    if (!fc.connect("udpin://0.0.0.0:14540", 15.0) || !fc.wait_until_armable(45.0))
    {
        return 1;
    }

    constexpr float kTargetAltM = 3.0f;
    if (!fc.arm_and_takeoff(kTargetAltM))
    {
        return 1;
    }

    bool reached = false;
    for (int i = 0; i < 30 && !g_stop_requested; ++i)
    {
        if (fc.relative_altitude_m() >= kTargetAltM - 0.5f)
        {
            reached = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }

    if (!reached || !fc.start_offboard())
    {
        fc.land();
        return 1;
    }

    TrackerController tracker;
    constexpr auto kPeriod = std::chrono::milliseconds(50); // 20 Hz
    constexpr int kTotalTicks = 200;                        // 10 seconds

    const auto start = Clock::now();
    auto last_time = start - kPeriod;
    auto next_tick = start;
    double min_dt_ms = 1e9;
    double max_dt_ms = 0.0;
    double sum_dt_ms = 0.0;
    int dt_samples = 0;
    int overruns = 0; // ticks slower than 50 ms + 5 ms tolerance

    for (int tick = 0; tick < kTotalTicks && !g_stop_requested; ++tick)
    {
        const auto now = Clock::now();
        const double elapsed_s = std::chrono::duration<double>(now - start).count();
        const auto tick_dt = now - last_time;
        const float dt = std::chrono::duration<float>(tick_dt).count();
        last_time = now;

        if (tick > 0)
        {
            const double dt_ms =
                std::chrono::duration<double, std::milli>(tick_dt).count();
            if (dt_ms < min_dt_ms)
                min_dt_ms = dt_ms;
            if (dt_ms > max_dt_ms)
                max_dt_ms = dt_ms;
            sum_dt_ms += dt_ms;
            ++dt_samples;
            if (dt_ms > 55.0)
                ++overruns;
        }

        const TargetState target = make_synthetic_target(elapsed_s, now);
        const TrackerOutput out = tracker.update(target, now, dt);
        fc.set_velocity_body(out.cmd);

        if (tick % 10 == 0)
        {
            std::cout << "[t=" << elapsed_s << "s] " << to_string(out.status)
                      << "  age=" << out.frame_age_ms << "ms"
                      << "  cmd(fwd=" << out.cmd.forward_m_s
                      << ", yaw=" << out.cmd.yawspeed_deg_s << ")"
                      << "  actual(alt=" << fc.relative_altitude_m()
                      << " m, spd=" << fc.ground_speed_m_s()
                      << " m/s, yaw=" << fc.yaw_deg() << " deg)\n";
        }

        next_tick += kPeriod;
        std::this_thread::sleep_until(next_tick);
    }

    fc.set_velocity_body({});
    fc.stop_offboard();

    if (!fc.land())
    {
        return 1;
    }
    for (int i = 0; i < 30 && fc.in_air(); ++i)
    {
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }

    std::cout << "[main] Done! in_air=" << fc.in_air()
              << "  final_alt=" << fc.relative_altitude_m() << " m\n";
    if (dt_samples > 0)
    {
        std::cout << "[timing] samples=" << dt_samples
                  << "  min_dt=" << min_dt_ms << " ms"
                  << "  avg_dt=" << (sum_dt_ms / dt_samples) << " ms"
                  << "  max_dt=" << max_dt_ms << " ms"
                  << "  overruns(>55ms)=" << overruns << "\n";
    }
    return 0;
}