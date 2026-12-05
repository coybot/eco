# ARK Flow: fitting and setup on the quadcopter (ArduCopter 4.7.1, Cube Orange)

The ARK Flow gives EKF source set 1 its horizontal velocity and height above ground.
The aircraft uses set 1 for take-off, landing and VIO loss (see `VIO_SIDECAR.md`,
"Near-ground handover").

This procedure has not been done on the aircraft. Every parameter name, value and
message text below was read from the Copter-4.7.1 source. The ARK figures come from
ARK Electron's ARK Flow pages and the ARK's PX4 DroneCAN firmware (PX4 v1.17.0).

## Sensor data

| Item | Value |
|---|---|
| Flow sensor | PixArt PAW3902. Minimum height 80 mm. Maximum flow rate 7.4 rad/s. |
| Rangefinder | Broadcom AFBR-S50LV85D. Maximum range 30 m (typical). |
| Rangefinder rate | 50 Hz below 3 m, 25 Hz above 5 m (firmware defaults) |
| Flow rate | up to 70 Hz (firmware default `SENS_FLOW_RATE`) |
| Size, mass | 30 mm x 30 mm x 14 mm, 5 g |
| Power | 5 V from the CAN connector, 76 mA maximum |
| Connectors | Two 4-pin JST-GH CAN connectors, one 6-pin JST-SH debug connector |
| CAN pinout | Pin 1: 5 V. Pin 2: CAN_H. Pin 3: CAN_L. Pin 4: GND. |
| Termination | Built-in 120 ohm resistor, off by default (node parameter `CANNODE_TERM`) |

Terms used below:

- **FC**: the flight controller, the Cube Orange.
- **GCS**: the ground control station software, for example Mission Planner.
- **Parameter file**: a file in `drone/platforms/orin/params/`.

## 1. Record the current settings

The ARK rangefinder becomes RNGFND1. EKF3 uses only RNGFND1 and RNGFND2 for
downward range. The parameter file overwrites the RNGFND1 settings.

1. Connect the GCS to the FC.
2. Save all FC parameters to a file. Keep this file.
3. Write down all `RNGFND1_*` and `RNGFND2_*` values.
4. Find the sensor that RNGFND1 controls now.
5. If you keep that sensor, copy its `RNGFND1_*` values to `RNGFND3_*`.

Note: EKF3 does not use RNGFND3 or higher. The companion reads RNGFND1 only.

## 2. Mount the sensor

1. Disconnect the battery.
2. Remove the propellers.
3. Select a location under the frame, near the centre of gravity.
4. Point the lens and the rangefinder window straight down.
5. Point the two CAN connectors to the back of the aircraft.
6. Make sure that no landing leg, cable or antenna is below the lens or the window.
7. Keep the ARK Flow out of the D435i and D430 fields of view. Step 5.10 checks this.
8. Attach the ARK Flow rigidly to the frame.
9. Measure the position of the lens from the centre of gravity, in metres.
   X is forward, Y is right, Z is down.
10. Write down the three values. Step 4 uses them.
11. Put the aircraft on level ground.
12. Measure the height of the rangefinder window above the ground, in metres.
13. Write down this height. Step 4 uses it for `RNGFND1_GNDCLR`.

Note: `FLOW_ORIENT_YAW 0` is correct only with the connectors to the back.

## 3. Connect the cable

1. Make sure that the battery is disconnected.
2. Connect a 4-pin JST-GH CAN cable to one ARK Flow CAN connector.
3. If CAN1 has no other node, connect the other end to the FC's CAN1 port.
4. If CAN1 has other nodes, connect the other end to the free CAN connector of the last node.
5. Route the cable clear of the propellers and the camera fields of view.
6. Attach the cable to the frame.

## 4. Set the parameters

Load the parameter files in this order: `gps_denied_extnav.param`,
`ark_flow_dronecan.param`, `gps_denied_vio_handover.param`.

1. Open `params/ark_flow_dronecan.param` in a text editor.
2. Replace each value marked MEASURE with your measurement from step 2.
3. Set `FLOW_POS_X`, `FLOW_POS_Y` and `FLOW_POS_Z` to the lens position.
4. Set `RNGFND1_POS_X`, `RNGFND1_POS_Y` and `RNGFND1_POS_Z` to the same values.
5. Set `RNGFND1_GNDCLR` to the window height.
6. Connect the battery.
7. Connect the GCS to the FC.
8. Load `params/gps_denied_extnav.param` if the FC does not have it yet.
9. Load `params/ark_flow_dronecan.param`.
10. Load `params/gps_denied_vio_handover.param`.
11. Do not load `params/gps_denied_flow_fallback.param`.
12. Reboot the FC.
13. Open the ARK Flow node parameters with the DroneCAN GUI Tool or the GCS DroneCAN page.
14. If the ARK Flow is the last node on CAN1, set `CANNODE_TERM` to 1.
15. Reboot the ARK Flow.

The parameter file sets these values:

| Parameter | Value | Meaning |
|---|---|---|
| `CAN_P1_DRIVER` | 1 | CAN port 1 uses the first driver |
| `CAN_P1_BITRATE` | 1000000 | 1 Mbit/s |
| `CAN_D1_PROTOCOL` | 1 | DroneCAN |
| `FLOW_TYPE` | 6 | DroneCAN flow sensor |
| `FLOW_ORIENT_YAW` | 0 | cdeg; connectors to the back |
| `FLOW_POS_X/Y/Z` | MEASURE | m, lens position from the centre of gravity |
| `RNGFND1_TYPE` | 24 | DroneCAN rangefinder |
| `RNGFND1_ADDR` | 0 | sensor_id that the ARK sends |
| `RNGFND1_ORIENT` | 25 | down |
| `RNGFND1_MIN` | 0.08 | m |
| `RNGFND1_MAX` | 30 | m |
| `RNGFND1_GNDCLR` | MEASURE | m, reading on the ground (default 0.10 m) |
| `RNGFND1_POS_X/Y/Z` | MEASURE | m, same as `FLOW_POS_*` |

## 5. Do the ground checks

Do these checks with the propellers removed.

1. Make sure that the propellers are removed.
2. Connect the battery.
3. Read the GCS messages. Find `RangeFinder[0]: added DroneCAN node N addr 0`.
4. If that message is not there, read the rangefinder sensor_id with the DroneCAN GUI Tool.
5. Set `RNGFND1_ADDR` to that sensor_id. Reboot the FC. Do step 3 again.
6. Read `DISTANCE_SENSOR` id 0 in the GCS MAVLink inspector.
7. Make sure that the reading is within 0.05 m of the window height from step 2.
8. Make sure that the reading is more than `RNGFND1_MIN` (0.08 m).
   Below it, EKF3 gets no range on the ground and gives no position.
9. Lift the aircraft 1 m by hand. Make sure that the reading increases by about 1 m.
10. Start the VIO sidecar and the D430 stream. Look at the D435i and D430 images.
11. Make sure that the ARK Flow and its cable are not in the images.
12. Make sure that the GCS receives `OPTICAL_FLOW` messages. The FC sends them only while the flow sensor is healthy.

Rotation check:

1. Hold the aircraft 1 m above textured ground, for example grass or gravel.
2. Roll the aircraft right and left by about 20 degrees, three times.
3. Pitch the aircraft forward and back by about 20 degrees, three times.
4. Download the FC log. Open the `OF` messages.
5. Make sure that `flowX` and `bodyX` have the same sign and a similar size during the roll.
6. Make sure that `flowY` and `bodyY` have the same sign and a similar size during the pitch.
7. If they do not agree, examine the connector direction (step 2.5).
8. Do not fly until the rotation check is correct.

## 6. Do the in-flight flow calibration

ArduCopter 4.7.1 has an in-flight flow calibrator (`AP_OpticalFlow_Calibrator`).
It compares the flow rate with the gyro rate and the EKF's prediction. It needs:

- the EKF on source set 1, because it takes samples only while the EKF uses the flow;
- a yaw rate below 20 deg/s;
- a roll or pitch rate of at least 20 deg/s, from the gyro and from the flow;
- 50 samples on each axis, within 120 s.

It accepts a scale from 0.20 to 4.0 and a fit error of not more than 0.5. Then it
writes `FLOW_FXSCALER` and `FLOW_FYSCALER` and saves them.

Prepare:

1. In `config.yaml`, set `vio.handover.enabled` to `false`. The EKF then stays on set 1.
2. Restart `drone-api`.
3. Select a free transmitter switch. Find its RC channel number, n.
4. Set `RCn_OPTION` to 158 (optical flow calibration).
5. Select a day with low wind and an area of textured ground.

Fly:

1. Take off in ALT_HOLD.
2. Climb to 3 m.
3. Set the switch to high. Make sure that the GCS shows `FlowCal: Started`.
4. Move the roll and pitch stick quickly from side to side and forward and back.
5. Do not use the yaw stick.
6. Read the progress message every 3 s: `FlowCal: x:N% y:N%`.
7. Continue until the GCS shows `FlowCal: samples collected`.
8. Make sure that the GCS shows `FlowCal: FLOW_FXSCALER=N, FLOW_FYSCALER=N`.
9. Set the switch to low.
10. Land in ALT_HOLD.

If the calibration fails:

- `FlowCal: timeout`: the 120 s limit passed. Move the sticks more quickly. Do the calibration again.
- `too low`, `too high` or `fit ... too high`: do the rotation check (step 5) again.
- `FlowCal: failed to start`: the FC has no flow sensor. Do the ground checks again.

Note: MAV_CMD_DO_AUX_FUNCTION with function 158 also starts (switch high) and stops (switch low) the calibration.

Check the result:

1. Take off in ALT_HOLD. Climb to 2 m.
2. Change to LOITER.
3. Make sure that the aircraft holds its position for 30 s.
4. Climb to 6 m in ALT_HOLD.
5. Make sure that `DISTANCE_SENSOR` id 0 gives a valid reading at 6 m.
6. Land.

## 7. Enable the handover

1. Do steps 4 to 8 of "Near-ground handover" in `VIO_SIDECAR.md`.
2. Keep `vio.handover.rangefinder_id` at 0. This is RNGFND1, the ARK rangefinder.

## Sources

- Copter-4.7.1: `AP_CANManager/AP_CANIfaceParams.cpp`, `AP_CANManager_CANDriver_Params.cpp`,
  `AP_HAL_ChibiOS/hwdef/CubeOrange/hwdef.inc` (CAN1 on PD0/PD1), `AP_OpticalFlow/AP_OpticalFlow.cpp`,
  `AP_OpticalFlow_HereFlow.cpp`, `AP_OpticalFlow_Calibrator.cpp`, `AP_RangeFinder/AP_RangeFinder_Params.cpp`,
  `AP_RangeFinder_DroneCAN.cpp`, `AP_NavEKF3/AP_NavEKF3_Measurements.cpp`,
  `AP_NavEKF3_OptFlowFusion.cpp`, `RC_Channel/RC_Channel.cpp` (`OPTFLOW_CAL` 158),
  `AP_Logger/LogStructure.h` (`OF` message).
- PX4 v1.17.0, `boards/ark/can-flow`: `uavcannode/Publishers/RangeSensorMeasurement.hpp`
  (sensor_id = instance), `distance_sensor/broadcom/afbrs50/AFBRS50.cpp` (30 m),
  `sensors/sensor_params_flow.c` (`SENS_FLOW_RATE` 70 Hz).
- ARK Electron documentation: ARK Flow, its hardware page, its firmware page and its ArduPilot page.
  The ArduPilot page also lists `RNGFND1_RECV_ID`. In 4.7.1 that parameter belongs to the
  raw-CAN rangefinders (`AP_RangeFinder_Backend_CAN.cpp`), not to DroneCAN (type 24). It is not set.
