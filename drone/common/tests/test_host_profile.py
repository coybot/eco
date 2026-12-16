"""host_profile.detect(): flight controller, companion devices, config, all from
fake inputs (parameters, lsusb text, /dev by-id names)."""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import host_profile as hp  # noqa: E402


def params(d):
    return lambda n: d.get(n)


NONE = dict(lsusb_text="", serial_by_id=[], v4l_by_id=[], model_text="")


def test_arduplane_quadplane_is_a_vtol_with_a_turn_radius():
    p = hp.detect("plane", "ardupilot", params({"Q_ENABLE": 1, "AIRSPEED_CRUISE": 22.0,
                                                 "ROLL_LIMIT_DEG": 45.0, "TECS_CLMB_MAX": 5.0}), **NONE)
    assert p.vehicle.value == "vtol" and "Q_ENABLE" in p.vehicle.source
    assert p.turn_radius_m == pytest.approx(22.0 ** 2 / 9.81, rel=1e-3)
    assert p.climb_gradient == pytest.approx(5.0 / 22.0)


def test_older_arduplane_parameter_names():
    p = hp.detect("plane", "ardupilot", params({"TRIM_ARSPD_CM": 1800, "LIM_ROLL_CD": 6500}), **NONE)
    assert p.vehicle.value == "plane"
    assert p.cruise_speed_mps.value == 18.0 and p.bank_limit_deg.value == 65.0


def test_arducopter_speeds_frame_and_rangefinder():
    p = hp.detect("copter", "ardupilot",
                  params({"WPNAV_SPEED": 1000, "WPNAV_SPEED_UP": 250, "FRAME_CLASS": 1,
                          "RNGFND1_TYPE": 8, "RNGFND1_ORIENT": 25, "RNGFND1_MAX": 40.0}), **NONE)
    assert p.cruise_speed_mps.value == 10.0 and p.climb_rate_mps.value == 2.5
    assert p.frame.value == "quad"
    new = hp.detect("copter", "ardupilot", params({"WPNAV_SPD": 8.0, "WPNAV_SPD_UP": 3.0}), **NONE)
    assert new.cruise_speed_mps.value == 8.0 and new.climb_rate_mps.value == 3.0
    assert "WPNAV_SPD" in new.cruise_speed_mps.source
    (rf,) = [s for s in p.sensors if s.kind == "rangefinder"]
    assert rf.el_deg == -90 and rf.max_range_m == 40.0


def test_px4_copter_and_a_forward_distance_sensor_message():
    p = hp.detect("copter", "px4", params({"MPC_XY_CRUISE": 5.0, "SYS_AUTOSTART": 10040,
                                            "BAT1_N_CELLS": 4}),
                  distance_sensors=[dict(id=1, orientation=0, min_distance=20, max_distance=1200)],
                  **NONE)
    assert p.cruise_speed_mps.value == 5.0 and p.frame.value == "airframe 10040"
    assert p.battery_cells.value == 4
    (rf,) = p.obstacle_sensors()
    assert (rf.az_deg, rf.el_deg, rf.max_range_m) == (0.0, 0.0, 12.0)
    assert "DISTANCE_SENSOR" in rf.source


LSUSB = """Bus 001 Device 003: ID 8086:0b3a Intel Corp. Intel(R) RealSense(TM) Depth Camera 435i
Bus 001 Device 004: ID 03e7:2485 Intel Movidius MyriadX
Bus 001 Device 005: ID 1a86:55d4 QinHeng Electronics USB Single Serial
"""


def test_companion_devices_found_by_usb_id_and_by_id_names():
    p = hp.detect(None, None, lsusb_text=LSUSB,
                  serial_by_id=["/dev/serial/by-id/usb-Silicon_Labs_CP2102N_RPLIDAR_A2-if00-port0",
                                "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5970075708-if00"],
                  v4l_by_id=["/dev/v4l/by-id/usb-Intel_R__RealSense_TM__Depth_Camera_435i-video-index0",
                             "/dev/v4l/by-id/usb-Xitech_HD_Camera-video-index0",
                             "/dev/v4l/by-id/usb-Xitech_HD_Camera-video-index1"],
                  model_text="NVIDIA Jetson Orin Nano Engineering Reference Developer Kit Super")
    kinds = {s.name: s.kind for s in p.sensors}
    assert kinds["Intel RealSense D435i"] == "depth_camera"
    assert kinds["Luxonis OAK-D (Myriad X)"] == "depth_camera"
    assert kinds["Slamtec RPLidar"] == "lidar_2d"
    assert kinds["usb-Xitech_HD_Camera"] == "camera"
    assert len([s for s in p.sensors if s.kind == "camera"]) == 1     # not the depth stream
    assert p.compute.value.startswith("NVIDIA Jetson Orin Nano")
    lidar = next(s for s in p.sensors if s.kind == "lidar_2d")
    assert lidar.hfov_deg == 360 and lidar.direction_known()
    # depth cameras' pointing is not known without config or their IMU
    assert any("pointing direction unknown" in n for n in p.notes)


def test_depth_camera_pointing_from_its_accelerometer():
    down = hp.detect(None, None, lsusb_text=LSUSB, serial_by_id=[], v4l_by_id=[], model_text="",
                     gravity=lambda name: (0.0, 0.0, -9.8))          # lens axis points down
    fwd = hp.detect(None, None, lsusb_text=LSUSB, serial_by_id=[], v4l_by_id=[], model_text="",
                    gravity=lambda name: (0.0, -9.8, 0.0))           # level
    d435 = lambda p: next(s for s in p.sensors if "D435i" in s.name)
    assert d435(down).el_deg == pytest.approx(-90.0)
    assert d435(fwd).el_deg == pytest.approx(0.0, abs=1e-6)
    assert "accelerometer" in d435(fwd).source


def test_config_sets_mount_adds_an_ethernet_lidar_and_a_map(tmp_path):
    (tmp_path / "osm_buildings.geojson").write_text("{}")
    cfg = {"sensors": [{"match": "realsense", "mount": "forward"},
                       {"kind": "lidar_3d", "name": "Livox Mid-360", "mount": "up",
                        "hfov": 360, "vfov": 59, "range": [0.1, 40]},
                       {"match": "nonexistent", "mount": "down"}],
           "cruise_speed": 6.0}
    p = hp.detect("copter", "ardupilot", params({"WPNAV_SPEED": 1000}), lsusb_text=LSUSB,
                  serial_by_id=[], v4l_by_id=[], model_text="", host_cfg=cfg, maps_dir=str(tmp_path))
    rs = next(s for s in p.sensors if "D435i" in s.name)
    assert (rs.az_deg, rs.el_deg) == (0.0, 0.0) and "config" in rs.source
    livox = next(s for s in p.sensors if s.name == "Livox Mid-360")
    assert livox.max_range_m == 40.0 and livox.source == "config"
    assert p.cruise_speed_mps.value == 6.0 and p.cruise_speed_mps.source == "config"
    assert p.map_kinds() == {"buildings"}
    assert any("nonexistent" in n for n in p.notes)


def test_summary_is_plain_words():
    p = hp.detect("plane", "px4", params({"FW_AIRSPD_TRIM": 15.0, "FW_R_LIM": 50.0}), **NONE)
    text = p.summary()
    assert "vehicle: plane  (detected: heartbeat)" in text
    assert "tightest turn:" in text and "sensors: none found" in text


def test_rover_frame_and_braking():
    p = hp.detect("rover", "ardupilot", params({"FRAME_CLASS": 2, "WP_SPEED": 3.0,
                                                 "ATC_DECEL_MAX": 0.0, "ATC_ACCEL_MAX": 1.2}), **NONE)
    assert p.frame.value == "boat" and p.decel_mss.value == 1.2
    import avoid
    p.sensors = [hp.Sensor("lidar_2d", "lidar", az_deg=0, el_deg=0, hfov_deg=360, max_range_m=12.0)]
    plan = avoid.plan_for_host(p, "rover")
    assert plan.profile.decel_mss == pytest.approx(0.8)          # min(default 0.8, 0.7 x 1.2)
    assert plan.speed_cap_mps == pytest.approx(min(3.0, avoid.stop_speed(12.0, 1.5, 0.8)))


def test_path_following_tuning_widens_the_planned_turn():
    # ArduPlane at 22 m/s and 65 deg bank: 23 m by the bank limit alone, but L1
    # (period 15, damping 0.75) asks for no sharper than about 39 m.
    base = {"AIRSPEED_CRUISE": 22.0, "ROLL_LIMIT_DEG": 65.0}
    bank_only = hp.detect("plane", "ardupilot", params(base), **NONE).turn_radius_m
    p = hp.detect("plane", "ardupilot", params({**base, "NAVL1_PERIOD": 15.0, "NAVL1_DAMPING": 0.75}),
                  **NONE)
    assert bank_only == pytest.approx(22.0 ** 2 / (9.81 * math.tan(math.radians(65.0))), rel=1e-3)
    assert p.turn_radius_m == pytest.approx(0.75 * 15.0 * 22.0 / (2 * math.pi), rel=1e-3)
    assert p.nav_period_s.source == "detected: parameter NAVL1_PERIOD"
    px4 = hp.detect("plane", "px4", params({"FW_AIRSPD_TRIM": 15.0, "FW_R_LIM": 50.0,
                                             "NPFG_PERIOD": 30.0, "NPFG_DAMPING": 0.7}), **NONE)
    assert px4.turn_radius_m == pytest.approx(0.7 * 30.0 * 15.0 / (2 * math.pi), rel=1e-3)


def test_rover_steering_car_or_tank_on_each_autopilot():
    car = hp.detect("rover", "ardupilot", params({"FRAME_CLASS": 1, "TURN_RADIUS": 0.9,
                                                   "SERVO1_FUNCTION": 26, "SERVO3_FUNCTION": 70}), **NONE)
    assert car.steering.value == "car" and car.turn_radius_m == 0.9
    tank = hp.detect("rover", "ardupilot", params({"FRAME_CLASS": 1, "TURN_RADIUS": 0.9,
                                                    "SERVO1_FUNCTION": 73, "SERVO3_FUNCTION": 74}), **NONE)
    assert tank.steering.value == "tank" and tank.turn_radius_m is None
    pcar = hp.detect("rover", "px4", params({"RA_WHEEL_BASE": 0.5, "RA_MAX_STR_ANG": 0.5}), **NONE)
    assert pcar.steering.value == "car"
    assert pcar.turn_radius_m == pytest.approx(0.5 / math.tan(0.5))
    ptank = hp.detect("rover", "px4", params({"RD_WHEEL_TRACK": 0.3}), **NONE)
    assert ptank.steering.value == "tank" and ptank.turn_radius_m is None
