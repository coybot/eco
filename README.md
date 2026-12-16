# Coybot eco: mobile client and drone SDK

Open source autonomous drone software. Natural language → on-device reasoning → flight.

[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](LICENSE)

This repository holds the two parts of the Coybot platform that run on hardware you own:

| Part | Where | What it is |
|---|---|---|
| **Mobile client** | [`client/ios`](client/ios), [`client/android`](client/android) | The DroneOperator app: sign-in, drone onboarding over the drone's WiFi hotspot, chat-based missions, live telemetry and video, photo albums. |
| **Drone SDK** | [`drone/`](drone) | The software on the drone's companion computer (Jetson Orin, Raspberry Pi): the `drone-api` daemon, `drone_sdk` flight primitives, perception, on-device reasoning, camera drivers, the ROS 2 workspace and the installer. |

Related repositories:

- [`coybot/coybot-sdk`](https://github.com/coybot/coybot-sdk): lower-level libraries (MAVLink primitives, camera drivers, a ROS 2 bridge) and Swift packages for rover apps.
- [`coybot/coybot-docs`](https://github.com/coybot/coybot-docs): the public documentation, rendered at [coy.bot/docs](https://coy.bot/docs).

The Coybot cloud service (API, mission planner, device registry) and the simulator are not part of this repository.

## How the pieces talk

```
DroneOperator app ──HTTPS──▶ Coybot cloud ──MQTT──▶ drone-api daemon ──MAVLink──▶ flight controller
        ▲                                                  │
        └──────────────── MQTT (telemetry, video) ─────────┘
```

The daemon can also point at a local control plane on the same network instead of the cloud
(`control_plane: gcs` in `config.yaml`). The MQTT topics are the same either way; see
[`docs/control-plane.md`](docs/control-plane.md).

## Repository layout

```
client/
  ios/DroneOperator/     SwiftUI app (Xcode project, project.yml for XcodeGen)
  android/               Kotlin app (Gradle)
  tools/ios-sim-driver/  drives the iOS Simulator for end-to-end UI checks
drone/
  common/                daemon.py, drone_sdk.py, perception, reasoning loop, tests
  camera/                OAK-D Lite, RealSense D435i, V4L2 drivers
  platforms/             per-board install scripts (orin, rpi, sim_host)
  installer/             one-line installer
  ros2_ws/               ROS 2 package (VSLAM, nvblox, Nav2 launch files)
  models/                small policy files and the model download script
examples/                arm/takeoff/land, camera capture, motor test, SITL examples
docs/                    getting started, install, provisioning, config and SDK reference
```

## Quick start

### Drone

Run the installer on the companion computer (Orin, Raspberry Pi, or another Linux board):

```bash
sudo /bin/bash -c "$(curl -fsSL https://coybot-drone-installer.s3.amazonaws.com/install.sh)"
```

It installs the daemon and its dependencies, provisions the drone's IoT certificate
(fleet provisioning), and starts a WiFi hotspot named like `Coybot-<model>-XXXX`.
Open the app to finish setup. Details: [`docs/install-companion.md`](docs/install-companion.md),
[`docs/provisioning.md`](docs/provisioning.md), [`drone/README.md`](drone/README.md).

### iOS app

See [`client/ios/README.md`](client/ios/README.md). Open
`client/ios/DroneOperator/DroneOperator.xcodeproj`, pick a development team, and build.
The cloud endpoints are in `Config/AWSConfig.swift`.

### Android app

See [`client/android/BUILD.md`](client/android/BUILD.md).

## Drone SDK functions

Missions call these functions in `drone/common/drone_sdk.py`. The full list is in
[`docs/sdk-reference.md`](docs/sdk-reference.md).

| Function | Description |
|----------|-------------|
| `arm()` / `safe_disarm()` | Arm; disarm on the ground only |
| `takeoff(altitude_m)` | Take off to altitude |
| `land()` | Land |
| `goto(lat, lon, alt)` | Fly to GPS coordinates |
| `set_velocity(vx, vy, vz)` | Velocity command (m/s, body frame) |
| `set_yaw(angle_deg, relative=False)` | Set heading |
| `get_position()` | Returns (lat, lon, alt_m) |
| `get_attitude()` | Returns (roll, pitch, yaw) in degrees |
| `motor_test(motor_num, throttle_pct=15, duration_sec=2)` | Spin one motor |

The daemon blocks generated code that calls `disarm(` directly; use `safe_disarm()` on the
ground or `land()` in flight.

## Hardware tested

| Component | Model |
|-----------|-------|
| Flight controller | CubeOrange, ArduPilot (ArduCopter, ArduRover) |
| Companion computer | NVIDIA Jetson Orin Nano, Raspberry Pi |
| Connection | USB serial, 115200 baud (use the `/dev/serial/by-id/` path) |
| Cameras | OAK-D Lite, Intel RealSense D435i, USB V4L2 |

## Vehicles and autopilots

The daemon finds the autopilot (ArduPilot or PX4) and the vehicle family from the
flight controller's HEARTBEAT. Set `vehicle_type` in `config.yaml` (`quadcopter`,
`rover`, `fixedwing` or `vtol`): an ArduPlane QuadPlane reports itself as a fixed-wing,
so a VTOL needs it.

| Vehicle | ArduPilot | PX4 |
|---------|-----------|-----|
| Multicopter | ArduCopter: real aircraft and SITL | SITL (SIH) |
| Rover | ArduRover: real rover and SITL | SITL (SIH, Ackermann) |
| Fixed-wing (`plane_sdk`) | ArduPlane: SITL | SITL (SIH) |
| VTOL (`vtol_sdk`) | ArduPlane QuadPlane: SITL | SITL (SIH, standard VTOL) |

"SITL" means every step of the vehicle's scenario passed in simulation: takeoff or
launch, velocity and position control, orbit, RTL, landing. It does not mean flown
on that real vehicle. Mode names are ArduPilot's on both autopilots. On PX4, Hold
and Offboard both read back as `GUIDED`. PX4 velocity commands run through
Offboard, with a 10 Hz setpoint stream that ends in Hold.

## Safety

Before any motor or flight test:

1. Remove the propellers or secure the drone.
2. Disengage the safety switch (press and hold until the LED changes).
3. Keep a battery disconnect ready.
4. Keep clear of the motors.

## Development

```bash
uv venv && uv pip install -e ".[dev]"
cd .. && python -m pytest eco/drone/common/tests     # some tests import `eco.drone...`
```

Deploying daemon changes to a drone: copy every changed module in `drone/common/` to
`~/drone-api/` on the companion computer, then `sudo systemctl restart drone-api`.
`daemon.py` imports several modules at load time, so copy all of `drone/common/*.py` when in doubt.

## License

Apache 2.0. See [LICENSE](LICENSE) and [NOTICE](NOTICE).
