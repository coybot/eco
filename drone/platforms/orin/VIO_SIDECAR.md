# VIO sidecar: cuVSLAM on the D435i, feeding ArduPilot ExternalNav

Status: built and tested in simulation only. Nothing here is installed by
`install.sh`. Installing it on an aircraft needs the owner's OK.

## What it is

- `drone/common/vio_cuvslam.py` runs NVIDIA cuVSLAM (PyCuVSLAM 17.0.1) in
  stereo-inertial mode.
- Input: the D435i's two IR imagers (y8, emitter off) and its IMU.
- Output: one UDP datagram per frame to `127.0.0.1:<vio.udp_port>`.
- The daemon receives the datagrams (`vio_bridge.UdpOdometrySource`).
- The daemon streams MAVLink ODOMETRY to the flight controller (`vio_bridge.VioBridge`).
- The sidecar is a separate process because the daemon cannot host cuVSLAM.

## Prerequisite: JetPack 6 and Python 3.10

**The cuVSLAM wheel for Orin needs JetPack 6 (Ubuntu 22.04) and Python 3.10.
The quadcopter runs JetPack 5 (Ubuntu 20.04, Python 3.8) today, so the
sidecar cannot run on it yet.**

- The v17.0.1 Orin asset is `cuvslam-17.0.1+cu12-cp310-...-manylinux_2_35_aarch64.whl`.
- `manylinux_2_35` means glibc 2.35, which is Ubuntu 22.04 / JetPack 6.x.
- cuBLAS, cuSOLVER and cuSPARSE come from JetPack. The wheel has no CUDA extras.
- Moving the aircraft to JetPack 6 is a reflash of the Orin NX.
- The reflash is a separate, gated step. It needs the owner's OK.
- The daemon stays on its own Python. It needs no change for JetPack 6.
- Alternative: build cuVSLAM from source on JetPack 5. NVIDIA lists only
  JetPack 6.1, 6.2, 7.0 and 7.1 as supported build targets. Not tried.

## Licence

cuVSLAM is under the NVIDIA Community License.

- Use is allowed on NVIDIA hardware only. The Orin NX qualifies.
- Commercial use is allowed.
- Redistribution must keep NVIDIA's notices.
- Do not commit the wheel or NVIDIA's example files to this repo.

## Install (on the aircraft, after JetPack 6; owner's OK first)

1. Copy `drone/common/*.py` to `~/drone-api/` as usual. That includes
   `vio_cuvslam.py` and `vio_bridge.py`.
2. Make the sidecar venv:
   ```bash
   python3.10 -m venv ~/vio-venv
   ~/vio-venv/bin/pip install numpy pyyaml pyrealsense2 \
       <cuvslam-17.0.1+cu12-cp310-...aarch64.whl from the cuVSLAM v17.0.1 GitHub release>
   ```
   pyrealsense2 has no aarch64 wheel on PyPI for every version. If pip
   finds none, build librealsense with `-DBUILD_PYTHON_BINDINGS=ON` against
   Python 3.10.
3. Find the D435i serial: `rs-enumerate-devices -s`. Put it in
   `config.yaml` under `vio.sidecar.camera_serial`.
4. Set the camera mount in `config.yaml` under `vio.convention.mount_rpy_deg`.
   - `[0, -90, 0]` = looking straight down, top of the image toward the nose.
   - Check the real mount before flight. A wrong mount flies the aircraft the wrong way.
5. Install the unit. Substitute your own paths and user:
   ```bash
   sed -e "s#__INSTALL_DIR__#$HOME/drone-api#g" -e "s#__USER__#$USER#g" \
       -e "s#__VIO_VENV__#$HOME/vio-venv#g" \
       drone/platforms/orin/coybot-vio-sidecar.service | sudo tee /etc/systemd/system/coybot-vio-sidecar.service
   sudo systemctl daemon-reload
   sudo systemctl enable --now coybot-vio-sidecar
   journalctl -u coybot-vio-sidecar -f     # "levelled from still IMU" = streaming
   ```
6. Set `vio.enabled: true` in `config.yaml`. Restart `drone-api`.
   The heartbeat then carries a `vio` block: healthy, reason, rate, quality,
   track_ms and latency.
7. Flight controller. Apply `params/gps_denied_extnav.param` with
   `apply_params.py`, then reboot the FC. Also set:
   - `VISO_POS_X/Y/Z`: the left IR imager's position from the FC's IMU, in
     metres, FRD. The sidecar reports the left imager's pose.
   - `VISO_DELAY_MS`: the pipeline latency. Read `latencyMs` in the heartbeat
     and add the camera's exposure-to-host delay.

## Near-ground handover (take off and land on optical flow)

The VIO is not usable when the camera is near the ground. A track that starts
with the camera below about 0.6 m stays mis-scaled after the climb. The D435i
on the quadcopter is about 0.25 m above the ground when landed. So the
aircraft takes off and lands on another source and uses the VIO only higher up.
See `drone/sim/results/vio_cuvslam/RESULTS.md`, bars (c), (c2) and (c3). In SITL
(c2) passed 4 of 4 runs with the camera 0.25 m above the ground at rest.

How it works (`drone/common/vio_handover.py`):

- EKF source set 1 is optical flow, rangefinder, baro and compass. Set 1 is
  the FC's boot default.
- EKF source set 2 is the VIO.
- Above 1.5 m camera height, the daemon restarts the sidecar's tracker. Then it
  waits 2.0 s for a healthy VIO whose speed agrees with the EKF's. Then it
  aligns the VIO's world to the EKF's position and heading, and selects set 2.
- Below 1.0 m camera height, the daemon selects set 1.
- When the VIO is unhealthy, the daemon selects set 1 at once.

Prerequisites:

- **The ARK Flow** (DroneCAN optical flow and rangefinder) on the Cube Orange
  CAN1 port. Fit it and calibrate it with `FLOW_SENSOR.md`. Without a flow
  sensor, set 1 has no horizontal source. Take-off and landing are then ALT_HOLD-grade.
- The ARK rangefinder as RNGFND1 (`RNGFND1_ORIENT 25`). The companion reads
  only DISTANCE_SENSOR id 0 (`vio.handover.rangefinder_id: 0`).

To set it up:

1. Fit and calibrate the ARK Flow. Do sections 1 to 6 of `FLOW_SENSOR.md`.
2. Make sure that the FC has `params/gps_denied_extnav.param`,
   `params/ark_flow_dronecan.param` and `params/gps_denied_vio_handover.param`.
   Do not apply `params/gps_denied_flow_fallback.param` as well.
3. Make sure that `FLOW_TYPE` is 6 and `RNGFND1_TYPE` is 24.
4. Put the aircraft on the ground. Measure the camera's height above the
   ground. Read DISTANCE_SENSOR id 0 (RNGFND1) in the GCS.
5. In `config.yaml`, set `vio.handover.enabled: true`. Set
   `vio.handover.rangefinder_to_camera_m` to the camera height minus the
   rangefinder reading. Keep `vio.handover.rangefinder_id` at 0.
6. Leave `vio.fallback` and `vio.fallback_source_set` unset. The handover selects the sets itself.
7. Restart `drone-api`. The heartbeat `vio.handover` block shows the state,
   the source set and the camera height.
8. Do a hover test at 3 m. Check that `vio.handover.state` is `vio` and the
   source set is 2. Descend. Check that the source set is 1 below 1.0 m
   camera height.

## Before the first flight (not done in simulation)

- Fit the IMU noise (`vio.sidecar.imu_noise`) with an Allan-variance run of
  this camera on this airframe, motors spinning. The defaults are datasheet
  values times 5.
- The sidecar levels its world from a still IMU, so start it with the
  aircraft still on the ground. After a handover restart in flight it levels
  from a 1 s IMU average. Hover still for 2 s at the handover height.
- On the ground, check the heartbeat: `vio.healthy` true, `quality` near 100.
- Walk the aircraft by hand 2 m forward and check the FC's local position x
  grows by about 2.
- Measure tracking time on the Orin NX. The NX figure (8 to 12 ms per frame)
  is a projection, not a measurement.
- First flight: low, over textured ground, with a GPS or a pilot ready to take over.

## Remove

```bash
sudo systemctl disable --now coybot-vio-sidecar
sudo rm /etc/systemd/system/coybot-vio-sidecar.service
```
Then set `vio.enabled: false`.
