#include "vision_tracker.hpp"
#include <iostream>
#include <chrono>
#include <iomanip>
#include <thread>

int main()
{
    VisionTracker tracker(0);
    if (!tracker.start())
    {
        std::cerr << "Error: Failed to start VisionTracker (could not open camera).\n";
        return 1;
    }
    for (std::size_t i = 1; i <= 50; i++)
    {
        const auto t_start = std::chrono::steady_clock::now();
        const TargetState state = tracker.get_latest_state();
        const auto t_end = std::chrono::steady_clock::now();

        const auto latency_ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(t_end - t_start).count();

        const bool has_frame = (state.timestamp != std::chrono::steady_clock::time_point{});
        const auto age_ms = has_frame
            ? std::chrono::duration_cast<std::chrono::milliseconds>(t_end - state.timestamp).count()
            : -1;

        std::cout << std::fixed << std::setprecision(2)
                  << "[Tick " << std::setw(2) << i << "] "
                  << "Detected: " << (state.detected ? "YES" : "NO ")
                  << " | err_x: " << std::setw(5) << state.error_x
                  << " | err_y: " << std::setw(5) << state.error_y
                  << " | area: " << std::setw(8) << state.area
                  << " | read latency: " << latency_ns << " ns"
                  << " | frame age: " << age_ms << " ms\n";

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    tracker.stop();
    std::cout << "program shutdown succesfully!\n";
}