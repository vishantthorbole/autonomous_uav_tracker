#include "vision_tracker.hpp"
#include <vector>
VisionTracker::VisionTracker(int camera_index) : camera_index_(camera_index) {}
VisionTracker::~VisionTracker()
{
    stop();
}
bool VisionTracker::start()
{
    if (running_.load())
    {
        return false;
    }
   cap_.open(camera_index_, cv::CAP_V4L2);
    if (!cap_.isOpened())
    {
        return false;
    }
    running_.store(true);
    worker_thread_ = std::thread(&VisionTracker::capture_loop, this);
    return true;
}

void VisionTracker::stop()
{
    running_.store(false);
    if (worker_thread_.joinable())
    {
        worker_thread_.join();
    }
    if (cap_.isOpened())
    {
        cap_.release();
    }
}
TargetState VisionTracker::get_latest_state() const
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    return latest_state_;
}
void VisionTracker::capture_loop()
{
    cv::Mat frame, hsv, mask;
    std::vector<std::vector<cv::Point>> contours;
    constexpr double min_area = 500.0;
    while (running_.load())
    {
        if (!cap_.read(frame) || frame.empty())
        {
            continue;
        }
        cv::cvtColor(frame, hsv, cv::COLOR_BGR2HSV);
        cv::inRange(hsv, cv::Scalar(100, 150, 50), cv::Scalar(140, 255, 255), mask);
        contours.clear();
        cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        double max_area = min_area;
        std::size_t best_idx = 0;
        bool found = false;
        for (std::size_t i = 0; i < contours.size(); i++)
        {
            const double area = cv::contourArea(contours[i]);
            if (area > max_area)
            {
                max_area = area;
                best_idx = i;
                found = true;
            }
        }
        TargetState state{};
        state.timestamp = std::chrono::steady_clock::now();
        if (found)
        {
            cv::Moments m = cv::moments(contours[best_idx]);
            if (m.m00 > 0.0)
            {
                float cx = static_cast<float>(m.m10 / m.m00);
                float cy = static_cast<float>(m.m01 / m.m00);
                float half_w = static_cast<float>(frame.cols) * 0.5f;
                float half_h = static_cast<float>(frame.rows) * 0.5f;

                state.error_x = (cx - half_w) / half_w;
                state.error_y = (cy - half_h) / half_h;
                state.area = static_cast<float>(max_area);
                state.detected = true;
            }
        }
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            latest_state_ = state;
        }
    }
}