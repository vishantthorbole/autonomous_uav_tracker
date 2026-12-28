#pragma once
#include <chrono>
#include <atomic>
#include <thread>
#include <mutex>
#include <opencv2/opencv.hpp>
struct TargetState
{
    bool detected = false;

    float error_x = 0.0f;

    float error_y = 0.0f;

    float area = 0.0f;
    std::chrono::steady_clock::time_point timestamp{};
};
class VisionTracker
{
public:
    explicit VisionTracker(int camera_index = 0);
    ~VisionTracker();
    VisionTracker(const VisionTracker &) = delete;
    VisionTracker &operator=(const VisionTracker &) = delete;
    bool start();
    void stop();
    TargetState get_latest_state() const;

private:
    void capture_loop();

    int camera_index_;

    cv::VideoCapture cap_;

    std::atomic<bool> running_{false};

    mutable std::mutex state_mutex_;

    TargetState latest_state_{};

    std::thread worker_thread_;
};
