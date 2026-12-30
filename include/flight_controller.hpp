#pragma once
#include <memory>
#include <string>
#include <mavsdk/mavsdk.hpp>
#include <mavsdk/plugins/action/action.hpp>
#include <mavsdk/plugins/telemetry/telemetry.hpp>
#include <mavsdk/plugins/offboard/offboard.hpp>

struct VelocityCommand
{
    float forward_m_s{0.0f};
    float right_m_s{0.0f};
    float down_m_s{0.0f};       // positive = descend, negative = climb
    float yawspeed_deg_s{0.0f}; // positive = clockwise from above
};
class FlightController
{
public:
    FlightController();
    ~FlightController();
    FlightController(const FlightController &) = delete;
    FlightController &operator=(const FlightController &) = delete;
    bool connect(const std::string &connection_url = "udpin://0.0.0.0:14540", double timeout_s = 10.0);
    bool is_connected() const;
    bool wait_until_armable(double timeout_s = 30.0) const;
    bool arm_and_takeoff(float target_alt_m = 3.0f);
    float relative_altitude_m() const;
    bool start_offboard();
    bool set_velocity_body(const VelocityCommand &cmd);
    bool stop_offboard();
    float ground_speed_m_s() const;
    float yaw_deg() const;
    // Checkpoint 4
    bool land();
    bool in_air() const;

private:
    mavsdk::Mavsdk mavsdk_;
    std::shared_ptr<mavsdk::System> system_;
    std::unique_ptr<mavsdk::Action> action_;
    std::unique_ptr<mavsdk::Telemetry> telemetry_;
    std::unique_ptr<mavsdk::Offboard> offboard_;
};