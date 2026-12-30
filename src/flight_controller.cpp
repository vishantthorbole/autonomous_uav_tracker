#include "flight_controller.hpp"

#include <chrono>
#include <cmath>
#include <iostream>
#include <thread>

FlightController::FlightController()
    : mavsdk_{mavsdk::Mavsdk::Configuration{mavsdk::ComponentType::GroundStation}} {}

FlightController::~FlightController()
{
    if (offboard_ && offboard_->is_active())
    {
        const auto res = offboard_->stop();
        if (res != mavsdk::Offboard::Result::Success)
        {
            std::cerr << "[FlightController] offboard stop in dtor failed: " << res << '\n';
        }
    }
    offboard_.reset();
    telemetry_.reset();
    action_.reset();
    system_.reset();
}

bool FlightController::connect(const std::string &connection_url, double timeout_s)
{
    if (is_connected())
    {
        return true;
    }

    const auto conn_res = mavsdk_.add_any_connection(connection_url);
    if (conn_res != mavsdk::ConnectionResult::Success)
    {
        std::cerr << "[FlightController] Connection failed: " << conn_res << '\n';
        return false;
    }

    std::cout << "[FlightController] Waiting for autopilot on " << connection_url << "...\n";
    auto maybe_system = mavsdk_.first_autopilot(timeout_s);
    if (!maybe_system.has_value() || !maybe_system.value())
    {
        std::cerr << "[FlightController] Timed out waiting for autopilot.\n";
        return false;
    }

    system_ = maybe_system.value();
    action_ = std::make_unique<mavsdk::Action>(system_);
    telemetry_ = std::make_unique<mavsdk::Telemetry>(system_);
    offboard_ = std::make_unique<mavsdk::Offboard>(system_);

    std::cout << "[FlightController] Connected to system ID "
              << system_->get_system_id() << '\n';
    return true;
}

bool FlightController::is_connected() const
{
    return system_ != nullptr && system_->is_connected();
}

bool FlightController::wait_until_armable(double timeout_s) const
{
    if (!telemetry_)
    {
        return false;
    }

    const auto wait_dur = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(timeout_s));
    const auto deadline = std::chrono::steady_clock::now() + wait_dur;

    while (std::chrono::steady_clock::now() < deadline)
    {
        if (telemetry_->health_all_ok() && telemetry_->health().is_armable)
        {
            std::cout << "[FlightController] Vehicle ready to arm.\n";
            return true;
        }
        std::cout << "[FlightController] Waiting for vehicle readiness...\n";
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }

    std::cerr << "[FlightController] Timed out waiting to become armable.\n";
    return false;
}

bool FlightController::arm_and_takeoff(float target_alt_m)
{
    if (!action_ || !std::isfinite(target_alt_m) || target_alt_m < 0.5f)
    {
        return false;
    }

    if (const auto res = action_->set_takeoff_altitude(target_alt_m);
        res != mavsdk::Action::Result::Success)
    {
        std::cerr << "[FlightController] set_takeoff_altitude failed: " << res << '\n';
        return false;
    }

    // PX4 refuses to arm if a prior flight left it in Land mode.
    if (const auto res = action_->hold(); res != mavsdk::Action::Result::Success)
    {
        std::cerr << "[FlightController] hold failed: " << res << '\n';
        return false;
    }

    if (const auto res = action_->arm(); res != mavsdk::Action::Result::Success)
    {
        std::cerr << "[FlightController] arm failed: " << res << '\n';
        return false;
    }

    if (const auto res = action_->takeoff(); res != mavsdk::Action::Result::Success)
    {
        std::cerr << "[FlightController] takeoff failed: " << res << '\n';
        return false;
    }

    std::cout << "[FlightController] Takeoff commanded to " << target_alt_m << " m.\n";
    return true;
}

float FlightController::relative_altitude_m() const
{
    return telemetry_ ? telemetry_->position().relative_altitude_m : 0.0f;
}
bool FlightController::start_offboard() {
    if (!offboard_) {
        return false;
    }

    // PX4 requires an initial setpoint before entering Offboard mode.
    mavsdk::Offboard::VelocityBodyYawspeed hover{};
    if (const auto res = offboard_->set_velocity_body(hover);
        res != mavsdk::Offboard::Result::Success) {
        std::cerr << "[FlightController] initial setpoint failed: " << res << '\n';
        return false;
    }

    if (const auto res = offboard_->start(); res != mavsdk::Offboard::Result::Success) {
        std::cerr << "[FlightController] offboard start failed: " << res << '\n';
        return false;
    }

    std::cout << "[FlightController] Offboard mode started.\n";
    return true;
}

bool FlightController::set_velocity_body(const VelocityCommand& cmd) {
    if (!offboard_) {
        return false;
    }
    if (!std::isfinite(cmd.forward_m_s) || !std::isfinite(cmd.right_m_s) ||
        !std::isfinite(cmd.down_m_s) || !std::isfinite(cmd.yawspeed_deg_s)) {
        std::cerr << "[FlightController] Rejecting non-finite velocity.\n";
        return false;
    }

    mavsdk::Offboard::VelocityBodyYawspeed sp{};
    sp.forward_m_s = cmd.forward_m_s;
    sp.right_m_s = cmd.right_m_s;
    sp.down_m_s = cmd.down_m_s;
    sp.yawspeed_deg_s = cmd.yawspeed_deg_s;

    if (const auto res = offboard_->set_velocity_body(sp);
        res != mavsdk::Offboard::Result::Success) {
        std::cerr << "[FlightController] set_velocity_body failed: " << res << '\n';
        return false;
    }
    return true;
}

bool FlightController::stop_offboard() {
    if (!offboard_) {
        return false;
    }
    if (const auto res = offboard_->stop(); res != mavsdk::Offboard::Result::Success) {
        std::cerr << "[FlightController] offboard stop failed: " << res << '\n';
        return false;
    }
    std::cout << "[FlightController] Offboard stopped (Hold mode).\n";
    return true;
}

float FlightController::ground_speed_m_s() const {
    if (!telemetry_) {
        return 0.0f;
    }
    const auto v = telemetry_->velocity_ned();
    return std::hypot(v.north_m_s, v.east_m_s);
}

float FlightController::yaw_deg() const {
    return telemetry_ ? telemetry_->attitude_euler().yaw_deg : 0.0f;
}
bool FlightController::land() {
    if (!action_) {
        return false;
    }

    if (const auto res = action_->land(); res != mavsdk::Action::Result::Success) {
        std::cerr << "[FlightController] land failed: " << res << '\n';
        return false;
    }

    std::cout << "[FlightController] Landing commanded.\n";
    return true;
}

bool FlightController::in_air() const {
    return telemetry_ ? telemetry_->in_air() : false;
}