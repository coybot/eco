"""
VIO near-ground handover: take off and land on another position source, and
let the EKF use the VIO only while the camera is well clear of the ground.

WHY
---
cuVSLAM on the down-looking D435i loses scale and attitude when the ground is
close to the camera, and a track that STARTED close to the ground stays wrong
after the climb (drone/sim/results/vio_cuvslam/RESULTS.md: 11.5 m error from
0.25 m, 19.6 m from 0.4 m; 0.28 m from 0.6 m, 0.043 m from 1.0 m). So:

  * EKF source set 1 (the FC's boot default) is the near-ground source:
    optical flow + downward rangefinder for horizontal velocity, baro height,
    compass yaw. drone/platforms/orin/params/gps_denied_vio_handover.param.
  * EKF source set 2 is the VIO (ExternalNav position, velocity, yaw).
  * Climbing through `up_m` (camera height above ground): restart the
    sidecar's tracker (a fresh world, started clear of the ground), wait until
    the bridge has been healthy for `settle_s` and the VIO's horizontal speed
    agrees with the EKF's, map the VIO's world onto the EKF's own position and
    heading (VioBridge.set_anchor), then MAV_CMD_SET_EKF_SOURCE_SET 2.
  * Descending through `down_m`, or the bridge going unhealthy at any height:
    MAV_CMD_SET_EKF_SOURCE_SET 1 at once. An unhealthy VIO never becomes the
    source, and stops being it within one tick (default 0.05 s) of the bridge
    saying so.
  * No fresh rangefinder reading: no height-driven switch either way (the
    flow source needs the rangefinder too, so dropping to it would not help);
    health still forces set 1.

  * The FC in a landing mode (`landing_modes`, default LAND): set 1 at once,
    at any height, sent like a health loss (no lock, no ACK), and no switch up
    until the mode changes. Reason (SITL bars (c3), (c4), drone/sim/results/
    vio_cuvslam/RESULTS.md): switching at 1.0 m left the EKF ~1 s of flow before
    touchdown. Its velocity error from the VIO period, divided by the ~0.1 m
    height above ground, gave flow innovations past the gate; EKF3 stopped
    fusing flow, the velocity ran away, LAND leaned up to 29 deg to follow it
    and the land detector never declared landed (no auto-disarm).
  * Back to set 2 after an in-flight drop with no tracker restart (the
    sidecar's reset counter unchanged since the anchor): keep the anchor
    (`keep_anchor`, default on). The VIO's world is the one already mapped
    onto the EKF; the EKF, which drifted on flow meanwhile, takes the VIO's
    position at the switch (EK3_SRC_OPTIONS 0 in the param file). Re-anchoring
    instead copies that flow drift, heading included, onto the VIO (SITL bar
    (c4) seed 25). A new reset counter is a new world: anchor again.

Camera height = downward rangefinder reading + `rangefinder_to_camera_m`
(the camera's height above the ground minus the rangefinder's reading, both
measured with the aircraft on the ground; 0 if they sit level).

THRESHOLDS (decided from the near-ground data above)
  up_m 1.5    the tracker restarts at >= 1.5 m: 1.5x the height at which a
              track was accurate (1.0 m, 0.043 m worst error), 2.5x the
              lowest height that worked at all (0.6 m)
  down_m 1.0  back to set 1 below 1.0 m: the lowest height measured as
              accurate. The 0.5 m band stops a hover near one threshold from
              switching back and forth.

Python 3.8 (the companion's).
"""
from __future__ import annotations

import math
import threading
import time
from typing import Callable, List, Optional, Sequence, Tuple

try:
    import vio_bridge as vb
except ImportError:   # installed as a package
    from . import vio_bridge as vb

FALLBACK, WAIT_VIO, VIO = 'fallback', 'wait_vio', 'vio'
MAV_SENSOR_ROTATION_PITCH_270 = 25        # downward rangefinder
MAV_CMD_SET_MESSAGE_INTERVAL = 511


def _log(msg):
    print(f"vio_handover: {msg}", flush=True)


class HandoverConfig:
    KEYS = ('enabled', 'up_m', 'down_m', 'settle_s', 'max_speed_diff_mps', 'fallback_set',
            'vio_set', 'rangefinder_to_camera_m', 'max_range_age_s', 'restart_tracker',
            'control_port', 'restart_timeout_s', 'tick_s', 'rangefinder_id', 'landing_modes',
            'keep_anchor')

    def __init__(self, enabled: bool = False, up_m: float = 1.5, down_m: float = 1.0,
                 settle_s: float = 2.0, max_speed_diff_mps: float = 0.5, fallback_set: int = 1,
                 vio_set: int = 2, rangefinder_to_camera_m: float = 0.0, max_range_age_s: float = 0.5,
                 restart_tracker: bool = True, control_port: int = vb.VIO_UDP_DEFAULT_PORT + 1,
                 restart_timeout_s: float = 15.0, tick_s: float = 0.05,
                 rangefinder_id: Optional[int] = None, landing_modes=('LAND',),
                 keep_anchor: bool = True):
        if not 0.0 < down_m < up_m:
            raise ValueError("vio.handover: need 0 < down_m < up_m")
        if fallback_set not in (1, 2, 3) or vio_set not in (1, 2, 3) or fallback_set == vio_set:
            raise ValueError("vio.handover: fallback_set and vio_set must be different sets 1..3")
        self.enabled = bool(enabled)
        self.up_m, self.down_m = float(up_m), float(down_m)
        self.settle_s = float(settle_s)
        self.max_speed_diff_mps = float(max_speed_diff_mps)
        self.fallback_set, self.vio_set = int(fallback_set), int(vio_set)
        self.rangefinder_to_camera_m = float(rangefinder_to_camera_m)
        self.max_range_age_s = float(max_range_age_s)
        self.restart_tracker = bool(restart_tracker)
        self.control_port = int(control_port)
        self.restart_timeout_s = float(restart_timeout_s)
        self.tick_s = float(tick_s)
        # DISTANCE_SENSOR.id to read (the RNGFNDn instance, 0-based); None = the
        # newest downward reading of any. Set it when more than one rangefinder
        # faces down, or the camera height mixes sensors.
        self.rangefinder_id = None if rangefinder_id is None else int(rangefinder_id)
        # FC modes (drone_sdk names) that select set 1 at once, at any height, and
        # hold it: the EKF then lands on flow it has fused for the whole descent.
        self.landing_modes = tuple(str(m).upper() for m in (landing_modes or ()))
        # back on the VIO after a dropout the tracker survived (its reset counter
        # unchanged since the last anchor): keep that anchor instead of
        # re-anchoring onto the EKF, which navigated on flow + compass meanwhile.
        self.keep_anchor = bool(keep_anchor)

    @classmethod
    def from_dict(cls, d: Optional[dict]) -> 'HandoverConfig':
        d = dict(d or {})
        unknown = set(d) - set(cls.KEYS)
        if unknown:
            raise ValueError(f"vio.handover: unknown keys {sorted(unknown)}; allowed {sorted(cls.KEYS)}")
        return cls(**d)


class DroneSdkFc:
    """What the handover needs from the flight controller, over drone_sdk's
    link: the downward rangefinder, the EKF's position / velocity / heading,
    and the source-set command. Reads pymavlink's caches; if nothing else is
    reading the link they go stale, so it pumps the link itself then."""

    def __init__(self, sdk=None):
        if sdk is None:
            try:
                import drone_sdk as sdk
            except ImportError:
                from . import drone_sdk as sdk
        self.sdk = sdk
        self._asked = 0.0

    def _ask_streams(self):
        now = time.monotonic()
        if now - self._asked < 10.0:
            return
        self._asked = now

        def ask(m):
            # DISTANCE_SENSOR, ATTITUDE, LOCAL_POSITION_NED at 20 Hz
            for mid in (132, 30, 32):
                m.mav.command_long_send(m.target_system, m.target_component,
                                        MAV_CMD_SET_MESSAGE_INTERVAL, 0, mid, 50000, 0, 0, 0, 0, 0)
        try:
            vb.drone_sdk_sender()(ask)
        except Exception as e:
            _log(f"could not ask for telemetry: {e!r}")

    def _fresh(self, kind, max_age):
        self._ask_streams()
        msg = self.sdk._fc_cached(kind, max_age=max_age)
        if msg is None:
            self.sdk._pump(0.05)
            msg = self.sdk._fc_cached(kind, max_age=max_age)
        return msg

    def mode(self, max_age: float = 3.0) -> Optional[str]:
        """The FC's flight mode (drone_sdk's names, e.g. 'LAND'), or None if no
        fresh heartbeat."""
        msg = getattr(self.sdk, '_fc_heartbeat', None)
        if msg is None or time.time() - getattr(msg, '_timestamp', 0) > max_age:
            return None
        try:
            return str(self.sdk._mode_string(msg)).upper()
        except Exception:
            return None

    def range_m(self, max_age: float, sensor_id: Optional[int] = None) -> Optional[float]:
        r = self.sdk.get_downward_range(max_age_s=max_age, sensor_id=sensor_id)
        if r is None:
            self.sdk._pump(0.05)
            r = self.sdk.get_downward_range(max_age_s=max_age, sensor_id=sensor_id)
        return r

    def ekf(self) -> Optional[Tuple[Tuple[float, float, float], Tuple[float, float, float], float]]:
        """((n, e, d) m, (vn, ve, vd) m/s, yaw rad) or None."""
        lp = self._fresh('LOCAL_POSITION_NED', 0.3)
        att = self._fresh('ATTITUDE', 0.3)
        if lp is None or att is None:
            return None
        return (lp.x, lp.y, lp.z), (lp.vx, lp.vy, lp.vz), att.yaw

    def set_source_set(self, n: int) -> bool:
        """MAV_CMD_SET_EKF_SOURCE_SET, waiting for the FC's ACK. True if accepted."""
        return bool(self.sdk._set_ekf_source_set(n))

    def send_source_set(self, n: int):
        """The same command, sent at once and not acknowledged: it does not wait
        for drone_sdk's receive lock, which a take-off or landing call can hold
        for seconds. For dropping the VIO the moment it goes unhealthy."""
        vb.drone_sdk_sender()(lambda m: m.mav.command_long_send(
            m.target_system, m.target_component, vb.MAV_CMD_SET_EKF_SOURCE_SET, 0, n, 0, 0, 0, 0, 0, 0))


def yaw_of(r_nb) -> float:
    return math.atan2(r_nb[1][0], r_nb[0][0])


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def anchor_onto_ekf(bridge, raw, ekf):
    """Rotate and shift the VIO's world so its newest pose is the EKF's.
    Only while the EKF does not use this odometry. Returns (yaw rad, offset)."""
    (pn, pe, pd), _, yaw_ekf = ekf
    dyaw = wrap_pi(yaw_ekf - yaw_of(raw.r_nb))
    c, s = math.cos(dyaw), math.sin(dyaw)
    p = raw.pos
    off = (pn - (c * p[0] - s * p[1]), pe - (s * p[0] + c * p[1]), pd - p[2])
    bridge.set_anchor(dyaw, off)
    return dyaw, off


def speed_diff(raw, ekf) -> Optional[float]:
    """|horizontal speed of the VIO - of the EKF|, m/s, or None without a VIO velocity."""
    if raw.vel is None:
        return None
    v_raw = vb.mat_vec(raw.r_nb, raw.vel)              # NED-ish, VIO heading
    return abs(math.hypot(v_raw[0], v_raw[1]) - math.hypot(ekf[1][0], ekf[1][1]))


class VioHandover:
    """The state machine above. Call step() (tests) or start() its thread."""

    def __init__(self, bridge: vb.VioBridge, cfg: HandoverConfig, fc=None,
                 sidecar_epoch: Optional[Callable[[], Optional[int]]] = None,
                 restart_sidecar: Optional[Callable[[int], None]] = None,
                 clock: Callable[[], float] = time.monotonic, log: Callable[[str], None] = _log):
        self.bridge, self.cfg = bridge, cfg
        self.fc = fc if fc is not None else DroneSdkFc()
        self._epoch = sidecar_epoch or (lambda: None)
        self._restart = restart_sidecar or (
            lambda rid: vb.send_vio_control(vb.VIO_CMD_RESTART, cfg.control_port, rid))
        self._clock, self._log = clock, log
        self.state = FALLBACK
        self.on_set = None              # source set the FC last accepted from us
        self.camera_height_m = None
        self.events = []                # (t, what, detail) - also for the SITL test
        self._need_restart = True       # the tracker last ran near (or on) the ground
        self._restart_id = 0
        self._restart_t = None
        self._restart_epoch = None
        self._anchor_epoch = None       # the sidecar's reset counter when the anchor was set
        self._healthy_since = None
        self._speed_ok_since = None
        self._last_cmd_t = -1e9
        self._lock = threading.Lock()
        self._thread = None
        self._stop = threading.Event()
        self.switches = {'to_vio': 0, 'to_fallback': 0, 'refused': 0, 'restarts': 0}
        if hasattr(bridge, 'add_health_listener'):
            bridge.add_health_listener(self._on_bridge_health)

    def _on_bridge_health(self, ok: bool, reason: str):
        """The bridge's thread, the moment its watchdog trips. Must not wait
        for self._lock: the tick may be blocked reading the MAVLink link."""
        if ok or self.state != VIO:
            return
        self._send_fallback(f"VIO unhealthy: {reason}")

    def _send_fallback(self, why: str):
        """Leave the VIO without waiting for drone_sdk's link lock or an ACK; the
        tick confirms the set with an ACKed command later."""
        self.state = FALLBACK
        self.switches['to_fallback'] += 1
        self._healthy_since = self._speed_ok_since = None
        self._last_cmd_t = self._clock()
        self.on_set = 0                  # sent, not acknowledged: the tick confirms it with an ACK
        try:
            self.fc.send_source_set(self.cfg.fallback_set)
            self._event(f"source set {self.cfg.fallback_set} sent", why=why,
                        camera_height_m=None if self.camera_height_m is None else round(self.camera_height_m, 2))
        except Exception as e:
            self._event(f"source set {self.cfg.fallback_set} send failed", error=repr(e))

    # -- helpers ---------------------------------------------------------------
    def _event(self, what, **detail):
        self.events.append((round(self._clock(), 3), what, detail))
        self._log(f"{what} {detail if detail else ''}")

    def _height(self) -> Optional[float]:
        r = self.fc.range_m(self.cfg.max_range_age_s, self.cfg.rangefinder_id)
        h = None if r is None else r + self.cfg.rangefinder_to_camera_m
        self.camera_height_m = h
        return h

    def _command(self, n: int, why: str) -> bool:
        now = self._clock()
        self._last_cmd_t = now
        ok = self.fc.set_source_set(n)
        if ok:
            self.on_set = n
        else:
            self.switches['refused'] += 1
        self._event(f"source set {n} {'accepted' if ok else 'REFUSED'}", why=why,
                    camera_height_m=None if self.camera_height_m is None else round(self.camera_height_m, 2))
        return ok

    def _to_fallback(self, why: str, restart_next: bool):
        # leave VIO whatever the FC answers: a refusal is retried every second
        # by the fallback branch of _step
        self._command(self.cfg.fallback_set, why)
        self.state = FALLBACK
        self.switches['to_fallback'] += 1
        self._need_restart = self._need_restart or restart_next
        self._healthy_since = self._speed_ok_since = None

    # -- the machine -----------------------------------------------------------
    def step(self) -> str:
        with self._lock:
            return self._step()

    def _step(self) -> str:
        now = self._clock()
        cfg = self.cfg
        healthy = self.bridge.healthy
        if self.state == VIO and not healthy:
            # first, before anything that waits on the MAVLink link
            self._to_fallback(f"VIO unhealthy: {self.bridge.health()['reason']}", restart_next=False)
            return self.state
        mode_fn = getattr(self.fc, 'mode', None)
        mode = mode_fn() if (cfg.landing_modes and mode_fn is not None) else None
        landing = mode is not None and mode in cfg.landing_modes
        if self.state == VIO and landing:
            # also before anything that waits on the link: the landing call holds it
            self._send_fallback(f"FC in {mode}: land on set {cfg.fallback_set}")
            self._need_restart = True
            return self.state
        h = self._height()
        if self.on_set is None:
            # make sure the FC is on the near-ground source (its boot default anyway)
            if now - self._last_cmd_t > 1.0:
                self._command(cfg.fallback_set, 'start-up')
            return self.state

        if self.state == VIO:
            if h is not None and h < cfg.down_m:
                self._to_fallback(f"camera {h:.2f} m < {cfg.down_m} m", restart_next=True)
            elif self.on_set != cfg.vio_set and now - self._last_cmd_t > 1.0:
                self._command(cfg.vio_set, 'retry')
            return self.state

        if self.on_set != cfg.fallback_set and now - self._last_cmd_t > 1.0:
            self._command(cfg.fallback_set, 'retry')       # the FC refused the switch down
        if h is not None and h < cfg.down_m:
            self._need_restart = True                      # the tracker is near the ground again
        if self.state == FALLBACK:
            if h is None or h < cfg.up_m or landing:
                return self.state
            self.state = WAIT_VIO
            self._healthy_since = self._speed_ok_since = None
            if cfg.restart_tracker and self._need_restart:
                self._request_restart(now, h)
            else:
                self._event('waiting for VIO', camera_height_m=round(h, 2))
            return self.state

        # WAIT_VIO
        if landing or (h is not None and h < cfg.down_m):
            self.state = FALLBACK
            self._event('climb abandoned', camera_height_m=round(h, 2))
            return self.state
        if self._restart_t is not None:
            epoch = self._epoch()
            if epoch is not None and epoch != self._restart_epoch:
                self._restart_t = None
                self._need_restart = False
                self._event('tracker restarted', sidecar_reset_counter=epoch)
            elif now - self._restart_t > cfg.restart_timeout_s:
                self._request_restart(now, h)
                return self.state
            else:
                return self.state
        if not healthy:
            self._healthy_since = self._speed_ok_since = None
            return self.state
        if self._healthy_since is None:
            self._healthy_since = now
        ekf = self.fc.ekf()
        raw = self.bridge.latest_raw()
        if ekf is None or raw is None:
            return self.state
        diff = self._speed_diff(raw, ekf)
        if diff is None or diff > cfg.max_speed_diff_mps:
            self._speed_ok_since = None
            return self.state
        if self._speed_ok_since is None:
            self._speed_ok_since = now
        if now - self._healthy_since < cfg.settle_s or now - self._speed_ok_since < cfg.settle_s:
            return self.state
        epoch = self._epoch()
        if (cfg.keep_anchor and epoch is not None and epoch == self._anchor_epoch
                and self.bridge.anchor is not None):
            # same tracker world as at the last anchor: keep it; the EKF takes
            # the VIO's position at the switch (EK3_SRC_OPTIONS 0: no FC alignment)
            self._event('anchor kept', sidecar_reset_counter=epoch)
        else:
            self._anchor(raw, ekf)
            self._anchor_epoch = epoch
        if self._command(cfg.vio_set, f"VIO healthy {now - self._healthy_since:.1f} s, "
                                      f"speed agrees within {diff:.2f} m/s"):
            self.state = VIO
            self.switches['to_vio'] += 1
            if not self.bridge.healthy:      # went unhealthy while the command was in flight
                self._to_fallback(f"VIO unhealthy: {self.bridge.health()['reason']}", restart_next=False)
        return self.state

    def _request_restart(self, now, h):
        self._restart_id += 1
        self._restart_epoch = self._epoch()
        self._restart_t = now
        self.switches['restarts'] += 1
        try:
            self._restart(self._restart_id)
            self._event('tracker restart requested', id=self._restart_id,
                        camera_height_m=None if h is None else round(h, 2))
        except Exception as e:
            self._event('tracker restart request failed', error=repr(e))

    _speed_diff = staticmethod(speed_diff)

    def _anchor(self, raw, ekf):
        dyaw, off = anchor_onto_ekf(self.bridge, raw, ekf)
        self._event('anchored', yaw_deg=round(math.degrees(dyaw), 2), offset=[round(v, 3) for v in off])

    # -- reporting / thread ----------------------------------------------------
    def health(self) -> dict:
        return {'state': self.state, 'sourceSet': self.on_set,
                'cameraHeightM': None if self.camera_height_m is None else round(self.camera_height_m, 2),
                'switches': dict(self.switches)}

    def start(self):
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name='vio-handover', daemon=True)
        self._thread.start()

    def stop(self, timeout: float = 2.0):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout)
        self._thread = None

    def _run(self):
        while not self._stop.is_set():
            try:
                self.step()
            except Exception as e:
                self._log(f"tick failed: {e!r}")
            self._stop.wait(self.cfg.tick_s)


# ---------------------------------------------------------------------------
# VIO first, optical flow as the fallback (gps_denied_flow_fallback.param)
# ---------------------------------------------------------------------------
INIT, READY = 'init', 'ready'


class FallbackConfig:
    KEYS = ('enabled', 'fallback_set', 'vio_set', 'settle_s', 'max_speed_diff_mps',
            'keep_anchor', 'auto_return', 'tick_s')

    def __init__(self, enabled: bool = False, fallback_set: int = 2, vio_set: int = 1,
                 settle_s: float = 2.0, max_speed_diff_mps: float = 0.5, keep_anchor: bool = True,
                 auto_return: bool = True, tick_s: float = 0.05):
        if fallback_set not in (1, 2, 3) or vio_set not in (1, 2, 3) or fallback_set == vio_set:
            raise ValueError("vio.fallback: fallback_set and vio_set must be different sets 1..3")
        self.enabled = bool(enabled)
        self.fallback_set, self.vio_set = int(fallback_set), int(vio_set)
        self.settle_s = float(settle_s)
        self.max_speed_diff_mps = float(max_speed_diff_mps)
        self.keep_anchor = bool(keep_anchor)
        self.auto_return = bool(auto_return)
        self.tick_s = float(tick_s)

    @classmethod
    def from_dict(cls, d: Optional[dict]) -> 'FallbackConfig':
        d = dict(d or {})
        unknown = set(d) - set(cls.KEYS)
        if unknown:
            raise ValueError(f"vio.fallback: unknown keys {sorted(unknown)}; allowed {sorted(cls.KEYS)}")
        return cls(**d)


class VioFallback:
    """The VIO is the source from take-off (set `vio_set`, the FC's boot
    default 1); flow is the fallback (`fallback_set` 2). The companion owns the
    VIO's anchor, as in VioHandover; the FC does no alignment of its own
    (EK3_SRC_OPTIONS 0).

      * At start the EKF has used the VIO since boot: its world is the VIO's
        (no anchor). Once the VIO is healthy, select `vio_set` (ACKed); the
        sidecar's reset counter then is the anchor's.
      * VIO unhealthy: set `fallback_set` at once, sent without the link lock
        (the bridge's own thread), then confirmed with an ACKed command.
      * Healthy again for `settle_s`, with the VIO's horizontal speed within
        `max_speed_diff_mps` of the EKF's: decide the anchor while the EKF is
        still on flow. Same reset counter as the anchor (the tracker survived):
        keep it, and the EKF takes the VIO's position at the switch back
        (posxy_source_reset; with bit 1 off nothing moves the VIO onto the
        flow-drifted EKF). A new counter (a restart or a re-chain after a loss;
        a new world): anchor the VIO onto the EKF's position and heading,
        because ExternalNav yaw would otherwise snap to the new world's.
      * Then back to `vio_set` (`auto_return`), or wait in READY for the
        operator (RC switch or MAV_CMD_SET_EKF_SOURCE_SET) with the anchor
        already set.
    """

    def __init__(self, bridge: vb.VioBridge, cfg: FallbackConfig, fc=None,
                 sidecar_epoch: Optional[Callable[[], Optional[int]]] = None,
                 clock: Callable[[], float] = time.monotonic, log: Callable[[str], None] = _log):
        self.bridge, self.cfg = bridge, cfg
        self.fc = fc if fc is not None else DroneSdkFc()
        self._epoch = sidecar_epoch or (lambda: None)
        self._clock, self._log = clock, log
        self.state = INIT
        self.on_set = None
        self.events = []
        self._anchor_epoch = None
        self._healthy_since = None
        self._speed_ok_since = None
        self._last_cmd_t = -1e9
        self._lock = threading.Lock()
        self._thread = None
        self._stop = threading.Event()
        self.switches = {'to_vio': 0, 'to_fallback': 0, 'refused': 0}
        if hasattr(bridge, 'add_health_listener'):
            bridge.add_health_listener(self._on_bridge_health)

    def _event(self, what, **detail):
        self.events.append((round(self._clock(), 3), what, detail))
        self._log(f"{what} {detail if detail else ''}")

    def _on_bridge_health(self, ok: bool, reason: str):
        if ok or self.state not in (VIO, READY):
            return
        self._send_fallback(f"VIO unhealthy: {reason}")

    def _send_fallback(self, why: str):
        self.state = FALLBACK
        self.switches['to_fallback'] += 1
        self._healthy_since = self._speed_ok_since = None
        self._last_cmd_t = self._clock()
        self.on_set = 0                  # sent, not acknowledged: the tick confirms it
        try:
            self.fc.send_source_set(self.cfg.fallback_set)
            self._event(f"source set {self.cfg.fallback_set} sent", why=why)
        except Exception as e:
            self._event(f"source set {self.cfg.fallback_set} send failed", error=repr(e))

    def _command(self, n: int, why: str) -> bool:
        self._last_cmd_t = self._clock()
        ok = self.fc.set_source_set(n)
        if ok:
            self.on_set = n
        else:
            self.switches['refused'] += 1
        self._event(f"source set {n} {'accepted' if ok else 'REFUSED'}", why=why)
        return ok

    def step(self) -> str:
        with self._lock:
            return self._step()

    def _step(self) -> str:
        now = self._clock()
        cfg = self.cfg
        healthy = self.bridge.healthy
        if self.state in (VIO, READY) and not healthy:
            self._send_fallback(f"VIO unhealthy: {self.bridge.health()['reason']}")
            return self.state
        if self.state == INIT:
            # the FC's boot default is set 1; select vio_set anyway, ACKed, so that
            # on_set says what the FC accepted (re-selecting the active set resets nothing)
            if healthy and now - self._last_cmd_t > 1.0 and self._command(cfg.vio_set, 'start-up'):
                self._anchor_epoch = self._epoch()
                self.state = VIO
                self._event('VIO is the source from boot', sidecar_reset_counter=self._anchor_epoch)
            return self.state
        if self.state in (VIO, READY):
            return self.state

        # FALLBACK: make sure the FC is on flow (ACKed), then wait for the VIO
        if self.on_set != cfg.fallback_set:
            # 0: sent at once, confirm now; -1: refused, retry every second
            if self.on_set == 0 or now - self._last_cmd_t > 1.0:
                if not self._command(cfg.fallback_set, 'confirm' if self.on_set == 0 else 'retry'):
                    self.on_set = -1
            return self.state
        if not healthy:
            self._healthy_since = self._speed_ok_since = None
            return self.state
        if self._healthy_since is None:
            self._healthy_since = now
        ekf = self.fc.ekf()
        raw = self.bridge.latest_raw()
        if ekf is None or raw is None:
            return self.state
        diff = speed_diff(raw, ekf)
        if diff is None or diff > cfg.max_speed_diff_mps:
            self._speed_ok_since = None
            return self.state
        if self._speed_ok_since is None:
            self._speed_ok_since = now
        if now - self._healthy_since < cfg.settle_s or now - self._speed_ok_since < cfg.settle_s:
            return self.state
        epoch = self._epoch()
        if cfg.keep_anchor and epoch is not None and epoch == self._anchor_epoch:
            self._event('anchor kept', sidecar_reset_counter=epoch)
        else:
            dyaw, off = anchor_onto_ekf(self.bridge, raw, ekf)
            self._anchor_epoch = epoch
            self._event('anchored', yaw_deg=round(math.degrees(dyaw), 2),
                        offset=[round(v, 3) for v in off], sidecar_reset_counter=epoch)
        if not cfg.auto_return:
            self.state = READY
            self._event('ready: anchor set, waiting for the operator to select set '
                        f'{cfg.vio_set}')
            return self.state
        if self._command(cfg.vio_set, f"VIO healthy {now - self._healthy_since:.1f} s, "
                                      f"speed agrees within {diff:.2f} m/s"):
            self.state = VIO
            self.switches['to_vio'] += 1
            if not self.bridge.healthy:
                self._send_fallback(f"VIO unhealthy: {self.bridge.health()['reason']}")
        return self.state

    def health(self) -> dict:
        return {'state': self.state, 'sourceSet': self.on_set, 'switches': dict(self.switches)}

    def start(self):
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name='vio-fallback', daemon=True)
        self._thread.start()

    def stop(self, timeout: float = 2.0):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout)
        self._thread = None

    def _run(self):
        while not self._stop.is_set():
            try:
                self.step()
            except Exception as e:
                self._log(f"tick failed: {e!r}")
            self._stop.wait(self.cfg.tick_s)
