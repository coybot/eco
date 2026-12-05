"""Fly one ArduCopter SITL flight in wind and score tracking of the commanded path.

Starts the SITL binary in its own run directory, flies GUIDED over MAVLink:
take off to ALT, hold HOLD_S, then stream a figure-8 or random-waypoint path as
SET_POSITION_TARGET_LOCAL_NED (position + velocity + acceleration, fixed yaw) at
20 Hz of vehicle time. Writes result.json (metrics + settings) and track.npz; the
dataflash log (NFI/NFO messages when NFLY_ENABLE > 0) stays in <out>/logs/.

Tracking-error metric (fixed before any evaluation run; see RESULTS.md):
  e(t) = p_est(t) - p_cmd(t), p_est from LOCAL_POSITION_NED (EKF, 50 Hz),
  p_cmd the analytic commanded path at the same vehicle time.
  mean horizontal error = mean |e_NE|, mean 3D error = mean |e_NED| over the scored
  window: the last `score_laps` laps (figure-8) or after `warm_s` (random).

  python sitl_fly.py --binary .../arducopter --out runs/x --wind 8 --wind-dir 90 --turb 1
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time

import numpy as np
from pymavlink import mavutil

HERE = os.path.dirname(os.path.abspath(__file__))
SITL_PARM = os.path.join(HERE, "..", "sitl", "neuralfly_sitl.parm")
HOME = "-35.363261,149.165230,584,0"  # ArduPilot's autotest home (CMAC)
SEND_HZ = 20.0
TYPE_MASK_PVA_YAW = 2048  # use position, velocity, acceleration and yaw; ignore yaw rate


class Fig8(object):
    """Horizontal lemniscate (A, A/2) with a vertical swing, rotated by `heading_deg`."""

    def __init__(self, center, amp=12.0, period=24.0, z_amp=1.0, heading_deg=0.0):
        self.c, self.A, self.w, self.zA = np.asarray(center, float), amp, 2 * math.pi / period, z_amp
        h = math.radians(heading_deg)
        self.R = np.array([[math.cos(h), -math.sin(h)], [math.sin(h), math.cos(h)]])
        self.period = period

    def __call__(self, t):
        w, A = self.w, self.A
        s, c, s2, c2 = math.sin(w * t), math.cos(w * t), math.sin(2 * w * t), math.cos(2 * w * t)
        p2 = np.array([A * s, 0.5 * A * s2])
        v2 = np.array([A * w * c, A * w * c2])
        a2 = np.array([-A * w * w * s, -2 * A * w * w * s2])
        p = np.r_[self.R @ p2, self.zA * s] + self.c
        v = np.r_[self.R @ v2, self.zA * w * c]
        a = np.r_[self.R @ a2, -self.zA * w * w * s]
        return p, v, a


class RandomWaypoints(object):
    """Minimum-jerk segments between random points (horizontal box +-span, vertical +-z_span)."""

    def __init__(self, center, rng, duration, span=15.0, z_span=3.0, seg=(4.0, 8.0), v_avg=3.0):
        self.c = np.asarray(center, float)
        t, pts, ts = 0.0, [np.zeros(3)], [0.0]
        while t < duration + 10:
            p = np.array([rng.uniform(-span, span), rng.uniform(-span, span), rng.uniform(-z_span, z_span)])
            # at most v_avg on average along a segment (peak 1.875 v_avg for minimum jerk)
            t += max(rng.uniform(*seg), np.linalg.norm(p - pts[-1]) / v_avg)
            pts.append(p)
            ts.append(t)
        self.pts, self.ts = pts, ts

    def __call__(self, t):
        for i in range(len(self.ts) - 1):
            t0, t1 = self.ts[i], self.ts[i + 1]
            if t0 <= t < t1:
                d = t1 - t0
                x = (t - t0) / d
                s = 10 * x ** 3 - 15 * x ** 4 + 6 * x ** 5
                sd = (30 * x ** 2 - 60 * x ** 3 + 30 * x ** 4) / d
                sdd = (60 * x - 180 * x ** 2 + 120 * x ** 3) / d ** 2
                dp = self.pts[i + 1] - self.pts[i]
                return self.c + self.pts[i] + dp * s, dp * sd, dp * sdd
        return self.c + self.pts[-1], np.zeros(3), np.zeros(3)


def write_parm(path, a):
    p = {
        "SIM_WIND_SPD": a.wind, "SIM_WIND_DIR": a.wind_dir, "SIM_WIND_TURB": a.turb,
        "SIM_WIND_T": 1,  # constant with altitude
    }
    if not a.stock_binary:
        p.update(NFLY_ENABLE=a.nfly_enable, NFLY_MODE=a.nfly_mode)
    for kv in a.param:
        k, v = kv.split("=")
        p[k] = float(v)
    with open(path, "w") as f:
        for k, v in p.items():
            f.write("%s %s\n" % (k, v))
    return p


class Flight(object):
    def __init__(self, a):
        self.a = a
        self.port = 5760 + 10 * a.instance
        self.t_ms = 0
        self.samples = []  # (t_ms, n, e, d, vn, ve, vd)
        self.text = []

    def start(self):
        a = self.a
        os.makedirs(a.out, exist_ok=True)
        extra = os.path.join(a.out, "run.parm")
        self.params = write_parm(extra, a)
        defaults = ",".join([os.path.join(a.ap_dir, "Tools/autotest/default_params/copter.parm"), SITL_PARM, extra])
        cmd = [a.binary, "--model", "x", "--speedup", str(a.speedup), "--defaults", defaults,
               "--home", HOME, "-I%d" % a.instance, "--wipe"]
        self.log = open(os.path.join(a.out, "sitl.log"), "w")
        self.proc = subprocess.Popen(cmd, cwd=a.out, stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)
        for _ in range(100):
            try:
                self.m = mavutil.mavlink_connection("tcp:127.0.0.1:%d" % self.port, source_system=255, autoreconnect=False)
                break
            except OSError:
                time.sleep(0.2)
        self.m.wait_heartbeat(timeout=30)
        for msg_id, hz in ((mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 50),
                           (mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE, 20),
                           (mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS, 2)):
            self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                         mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0, msg_id, 1e6 / hz, 0, 0, 0, 0, 0)

    def stop(self):
        try:
            os.killpg(self.proc.pid, signal.SIGTERM)
            self.proc.wait(timeout=10)
        except Exception:
            try:
                os.killpg(self.proc.pid, signal.SIGKILL)
            except Exception:
                pass
        self.log.close()

    def pump(self, timeout=0.05):
        """Read everything available; returns the latest LOCAL_POSITION_NED or None."""
        last = None
        msg = self.m.recv_match(blocking=True, timeout=timeout)
        while msg is not None:
            t = msg.get_type()
            tb = getattr(msg, "time_boot_ms", None)
            if tb is not None and tb > self.t_ms:
                self.t_ms = tb
            if t == "LOCAL_POSITION_NED":
                self.t_ms = msg.time_boot_ms
                last = msg
                if self.recording:
                    self.samples.append((msg.time_boot_ms, msg.x, msg.y, msg.z, msg.vx, msg.vy, msg.vz))
            elif t == "STATUSTEXT":
                self.text.append((self.t_ms, msg.text))
            if self.proc.poll() is not None:
                raise RuntimeError("SITL exited with code %s" % self.proc.returncode)
            msg = self.m.recv_match(blocking=False)
        return last

    def wait_vehicle_s(self, seconds, cond=None):
        t_end = self.t_ms + seconds * 1000
        wall_end = time.time() + seconds / max(self.a.speedup, 1) * 4 + 30
        while self.t_ms < t_end:
            if self.proc.poll() is not None:
                raise RuntimeError("SITL exited with code %s" % self.proc.returncode)
            msg = self.pump()
            if cond is not None and msg is not None and cond(msg):
                return True
            if time.time() > wall_end:
                raise RuntimeError("timeout waiting (vehicle t=%.1f s)" % (self.t_ms / 1000))
        return cond is None

    def fly(self):
        a, m = self.a, self.m
        self.recording = False
        # EKF needs ~25-45 s after boot before GUIDED arming is accepted.
        self.wait_vehicle_s(a.boot_wait_s)
        m.set_mode("GUIDED")
        armed = False
        for _ in range(30):
            m.mav.command_long_send(m.target_system, m.target_component,
                                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
            self.wait_vehicle_s(2.0)
            if m.motors_armed():
                armed = True
                break
            m.set_mode("GUIDED")
        if not armed:
            raise RuntimeError("could not arm: %s" % self.text[-5:])
        m.mav.command_long_send(m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                                0, 0, 0, 0, 0, 0, 0, a.alt)
        if not self.wait_vehicle_s(60, cond=lambda msg: msg.z < -(a.alt - 0.5)):
            raise RuntimeError("takeoff did not reach %.0f m" % a.alt)
        pos = self.pump(0.2)
        while pos is None:
            pos = self.pump(0.2)
        center = np.array([pos.x, pos.y, -a.alt])
        # Hold at the start point of the path while the wind settles.
        rng = np.random.default_rng(a.seed)
        if a.traj == "fig8":
            path = Fig8(center, amp=a.amp, period=a.period, heading_deg=a.path_heading)
            duration = a.laps * a.period
            score_from = (a.laps - a.score_laps) * a.period
        else:
            path = RandomWaypoints(center, rng, a.duration)
            duration, score_from = a.duration, a.warm_s
        p0, _, _ = path(0.0)
        self.send(p0, np.zeros(3), np.zeros(3))
        self.wait_vehicle_s(a.hold_s)
        # Fly the path.
        self.recording = True
        t0 = self.t_ms
        next_send = t0
        lag = []
        while self.t_ms - t0 < duration * 1000:
            self.pump(0.01)
            if self.t_ms >= next_send:
                lag.append(self.t_ms - next_send)
                p, v, acc = path((self.t_ms - t0) / 1000.0)
                self.send(p, v, acc)
                next_send += 1000.0 / SEND_HZ
                while next_send <= self.t_ms:
                    next_send += 1000.0 / SEND_HZ
        self.recording = False
        return path, t0, duration, score_from, np.array(lag)

    def send(self, p, v, acc):
        self.m.mav.set_position_target_local_ned_send(
            0, self.m.target_system, self.m.target_component, mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            TYPE_MASK_PVA_YAW, p[0], p[1], p[2], v[0], v[1], v[2], acc[0], acc[1], acc[2], 0.0, 0.0)


def score(samples, path, t0, score_from, duration):
    S = np.array(samples, dtype=float)
    t = (S[:, 0] - t0) / 1000.0
    sel = (t >= score_from) & (t <= duration)
    P = S[sel, 1:4]
    C = np.array([path(tt)[0] for tt in t[sel]])
    e = P - C
    eh = np.linalg.norm(e[:, :2], axis=1)
    e3 = np.linalg.norm(e, axis=1)
    return dict(n=int(sel.sum()), mean_h_m=float(eh.mean()), mean_3d_m=float(e3.mean()),
                rms_h_m=float(np.sqrt((eh ** 2).mean())), max_h_m=float(eh.max()),
                mean_d_m=float(np.abs(e[:, 2]).mean())), t, C


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--binary", required=True)
    ap.add_argument("--ap-dir", required=True, help="ArduPilot tree (for copter.parm)")
    ap.add_argument("--out", required=True)
    ap.add_argument("--instance", type=int, default=2)
    ap.add_argument("--speedup", type=float, default=10)
    ap.add_argument("--wind", type=float, default=0.0, help="steady wind speed, m/s")
    ap.add_argument("--wind-dir", type=float, default=0.0, help="direction the wind comes FROM, deg")
    ap.add_argument("--turb", type=float, default=0.0, help="SIM_WIND_TURB, m/s")
    ap.add_argument("--traj", choices=["fig8", "random"], default="fig8")
    ap.add_argument("--amp", type=float, default=12.0)
    ap.add_argument("--period", type=float, default=24.0)
    ap.add_argument("--path-heading", type=float, default=0.0)
    ap.add_argument("--laps", type=int, default=3)
    ap.add_argument("--score-laps", type=int, default=2)
    ap.add_argument("--duration", type=float, default=120.0, help="random trajectory length, s")
    ap.add_argument("--warm-s", type=float, default=10.0)
    ap.add_argument("--alt", type=float, default=20.0)
    ap.add_argument("--hold-s", type=float, default=10.0)
    ap.add_argument("--boot-wait-s", type=float, default=40.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--nfly-enable", type=int, default=0)
    ap.add_argument("--nfly-mode", type=int, default=0)
    ap.add_argument("--param", action="append", default=[], help="extra NAME=VALUE")
    ap.add_argument("--stock-binary", action="store_true", help="binary built without the Neural-Fly library: no NFLY_ params")
    a = ap.parse_args(argv)
    a.out = os.path.abspath(a.out)
    if os.path.exists(os.path.join(a.out, "result.json")):
        print("done already:", a.out)
        return 0
    f = Flight(a)
    t_wall = time.time()
    f.start()
    try:
        path, t0, duration, score_from, lag = f.fly()
    finally:
        f.stop()
    metrics, t, C = score(f.samples, path, t0, score_from, duration)
    S = np.array(f.samples, dtype=float)
    np.savez_compressed(os.path.join(a.out, "track.npz"), t_ms=S[:, 0], pos=S[:, 1:4], vel=S[:, 4:7], t0_ms=t0)
    res = dict(args=vars(a), params=f.params, metrics=metrics, wall_s=time.time() - t_wall,
               send_lag_ms=dict(mean=float(lag.mean()), max=float(lag.max())),
               nfly_text=[x for x in f.text if "NFLY" in x[1]])
    with open(os.path.join(a.out, "result.json"), "w") as fh:
        json.dump(res, fh, indent=1)
    print("%s: h %.3f m, 3D %.3f m, lag %.0f/%.0f ms, %.0f s wall" % (
        a.out, metrics["mean_h_m"], metrics["mean_3d_m"], lag.mean(), lag.max(), res["wall_s"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
