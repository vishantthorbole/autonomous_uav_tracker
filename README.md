# autonomous_uav_tracker

Modular C++20 autonomous UAV target-tracking system built from scratch using OpenCV, a custom PID controller, and MAVSDK (`libmavsdk-dev`) against PX4 SITL in Docker.

## Architecture

```text
+------------------+     TargetState     +--------------------+     VelocityCommand     +--------------------+
|  VisionTracker   |  (error_x, error_y, | TrackerController  |  (forward, right, down, |  FlightController  |
|  (OpenCV, thread |   area, timestamp)  | (3x PIDController  |   yawspeed in FRD)      |  (MAVSDK 4.7.0)    |
|   + frame age)   | ------------------> |  + safety guards)  | ----------------------> |                    |
+------------------+                     +--------------------+                         +---------+----------+
                                                                                                  |
                                                                                       MAVLink / UDP :14540
                                                                                                  v
                                                                                        +--------------------+
                                                                                        |  PX4 SITL (Docker) |
                                                                                        +--------------------+
```

## Modules

| Module | Files | Role |
| :--- | :--- | :--- |
| **1. `PIDController`** | `include/pid_controller.hpp`, `src/pid_controller.cpp`, `tests/test_pid.cpp` | Custom PID controller with output clamping, integral anti-windup limit, and `reset()` state clearing. |
| **2. `VisionTracker`** | `include/vision_tracker.hpp`, `src/vision_tracker.cpp`, `tests/test_vision.cpp` | Threaded OpenCV capture and contour detection outputting normalized `error_x`/`error_y` in `[-1, 1]`, raw pixel `area` (`cv::contourArea`), and `steady_clock` timestamps. |
| **3. `FlightController`** | `include/flight_controller.hpp`, `src/flight_controller.cpp`, `tests/test_flight.cpp` | MAVSDK wrapper handling `udpin://0.0.0.0:14540` discovery, pre-arm health checks, arm/takeoff, Offboard FRD body-velocity commands (`VelocityCommand`), landing, and clean shutdown. |
| **4. `TrackerController` & Loop** | `include/tracker_controller.hpp`, `src/tracker_controller.cpp`, `src/main.cpp`, `tests/test_tracker.cpp` | 20 Hz closed-loop coordinator tying `TargetState` -> 3-axis `PIDController` -> `VelocityCommand`, with `NoTarget`, `StaleFrame` (`>200 ms`), `InvalidDt`, and `SIGINT` (`Ctrl+C`) landing failsafes. |

## Environment

- **OS:** Ubuntu 26.04.1 LTS
- **Compiler & Build:** C++20, CMake (`-Wall -Wextra -Werror` on Module 4 targets)
- **Dependencies:** OpenCV 4.10.0, MAVSDK 4.7.0 (`libmavsdk-dev`), Docker (`px4io/px4-sitl:latest`)

## Build & Run

```bash
cmake -B build -S .
cmake --build build -j4
```

Unit / dry-run checks (no simulator required):

```bash
./build/test_pid
./build/test_tracker
```

Closed-loop simulation in PX4 SITL:

```bash
# Terminal 1: start headless PX4 SITL on host network (UDP 14540 <-> 14580)
docker run --rm -it --network host px4io/px4-sitl:latest

# Terminal 2: run the 20 Hz closed-loop tracker (synthetic moving target)
./build/uav_tracker
```

*(Also available: `./build/test_vision` for camera testing and `./build/test_flight` for standalone Module 3 flight verification.)*

## Measured Results (Module 4 — Synthetic Target, PX4 SITL)

- **Dry-run sign & safety checks (`test_tracker`):**
  - `right+far` (`error_x=0.5, area=8000`): `fwd=1.2 m/s`, `down=0 m/s`, `yaw=17.5 deg/s`
  - `left+down+close` (`error_x=-0.4, error_y=0.5, area=30000`): `fwd=-1 m/s`, `down=0.4 m/s`, `yaw=-14 deg/s`
  - `centered`, `lost` (`NoTarget`), `stale_350ms` (`StaleFrame`), `unset_ts` (`StaleFrame`), `bad_dt` (`InvalidDt`): all commanded `0`
- **20 Hz loop timing (10 s flight, 199 tick intervals):**
  - `min_dt = 49.9194 ms` | `avg_dt = 50.0004 ms` | `max_dt = 50.1097 ms` | `overruns (>55 ms) = 0`
- **Closed-loop flight behavior:**
  - Phase 1 (`0–3 s`, target right): `yaw=17.5 deg/s` turned heading smoothly through `±180°` wrap (`150.3° -> 177.4° -> -174.2° -> -165.9°`).
  - Phase 2 (`3–6 s`, target far): `fwd=1 m/s` accelerated ground speed from `0.07 m/s` to `0.73 m/s` (expected single-tick derivative kick observed at phase step transitions).
  - Phase 3 (`6–8 s`, simulated 350 ms camera freeze): triggered `StaleFrame` immediately, zeroed velocity commands, and braked from `0.73 m/s` to `0.05 m/s`.
  - Phase 4 (`8–10 s`, target lost): triggered `NoTarget`, hovered (`0.01–0.06 m/s`), exited Offboard to Hold mode, and landed with `in_air=0`.
- **Emergency abort (`SIGINT`):** `Ctrl+C` mid-flight at `t=4.0 s` (`0.63 m/s`, `2.62 m`) exited the loop cleanly, stopped Offboard, commanded landing, and finished with `in_air=0`.
- **Observed simulation note:** Estimated `relative_altitude_m` drifted between runs (`-0.057 m` to `-0.656 m` on flat ground) due to simulated barometer/EKF2 drift, so touchdown checks rely on `in_air()` rather than `alt == 0`.

## Planned Next Steps

- Connect live `VisionTracker` output (laptop webcam or simulated Gazebo camera feed) in place of the synthetic target generator.
- Normalize `state.area` by total frame pixels (`cols * rows`) so forward PID gains stay resolution-independent.
- Add derivative-on-measurement or low-pass filtering in `PIDController` to suppress single-tick spikes on target step changes.
