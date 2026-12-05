"""vio_handover: the VIO becomes the EKF's source only clear of the ground and
only while healthy, and the FC goes back to the near-ground source (set 1) on
descent or at the first unhealthy tick.

Run: cd eco && python3 -m pytest drone/common/tests/test_vio_handover.py -v
"""

import math
import sys
import time
import types
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import vio_bridge as vb  # noqa: E402
import vio_handover as vh  # noqa: E402

IDENTITY = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


class Clock:
    def __init__(self, t=100.0):
        self.t = t

    def __call__(self):
        return self.t


class FakeFc:
    def __init__(self):
        self.range = 0.0
        self.ekf_state = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0)
        self.sets = []
        self.refuse = False
        self.range_ids = []
        self.fc_mode = 'GUIDED'
        self.sent = []

    def mode(self):
        return self.fc_mode

    def range_m(self, max_age, sensor_id=None):
        self.range_ids.append(sensor_id)
        return self.range

    def ekf(self):
        return self.ekf_state

    def set_source_set(self, n):
        self.sets.append(n)
        return not self.refuse

    def send_source_set(self, n):          # no ACK, no link lock
        self.sets.append(n)


class FakeBridge:
    def __init__(self):
        self.healthy = True
        self.raw = vb._Converted(t=0.0, pos=(0.0, 0.0, 0.0), r_nb=IDENTITY, q=(1.0, 0.0, 0.0, 0.0),
                                 vel=(0.0, 0.0, 0.0), rates=None, pose_cov=None, twist_cov=None,
                                 quality=90, arrived=0.0)
        self.anchors = []
        self.listeners = []

    def add_health_listener(self, fn):
        self.listeners.append(fn)

    def trip(self, reason='position jumped 0.6 m without a reset'):
        self.healthy = False
        for fn in self.listeners:
            fn(False, reason)

    def health(self):
        return {'reason': 'ok' if self.healthy else 'stalled'}

    def latest_raw(self):
        return self.raw

    def set_anchor(self, yaw, off):
        self.anchors.append((yaw, off))

    @property
    def anchor(self):
        return self.anchors[-1] if self.anchors else None


class Rig:
    """A handover with fakes; epoch = the sidecar's reset counter."""

    def __init__(self, **cfg):
        self.clock, self.fc, self.bridge = Clock(), FakeFc(), FakeBridge()
        self.epoch, self.restarts = 0, []
        self.h = vh.VioHandover(self.bridge, vh.HandoverConfig(enabled=True, **cfg), fc=self.fc,
                                sidecar_epoch=lambda: self.epoch,
                                restart_sidecar=self.restarts.append, clock=self.clock,
                                log=lambda s: None)

    def tick(self, n=1, dt=0.05):
        for _ in range(n):
            self.clock.t += dt
            self.h.step()
        return self.h.state

    def climb_to_vio(self):
        self.tick()                               # start-up: set 1
        self.fc.range = 1.6
        self.tick()
        assert self.h.state == vh.WAIT_VIO and self.restarts
        self.epoch += 1                           # the sidecar restarted its tracker
        self.tick(50)                             # 2.5 s > settle_s
        assert self.h.state == vh.VIO


def test_start_up_puts_the_fc_on_the_near_ground_set():
    r = Rig()
    r.tick()
    assert r.fc.sets == [1] and r.h.state == vh.FALLBACK


def test_no_switch_below_the_up_threshold():
    r = Rig()
    r.tick()
    r.fc.range = 1.49
    r.tick(100)
    assert r.fc.sets == [1] and r.h.state == vh.FALLBACK and not r.restarts


def test_climb_restarts_the_tracker_then_switches_after_settling():
    r = Rig()
    r.tick()
    r.fc.range = 1.6
    r.tick()
    assert r.restarts == [1] and r.h.state == vh.WAIT_VIO
    r.tick(100)                                   # no new tracker yet: keep waiting
    assert r.h.state == vh.WAIT_VIO and r.fc.sets == [1]
    r.epoch += 1
    r.tick(38)                                    # 1.9 s healthy: not yet
    assert r.h.state == vh.WAIT_VIO
    r.tick(5)
    assert r.h.state == vh.VIO and r.fc.sets == [1, 2] and len(r.bridge.anchors) == 1


def test_an_unhealthy_vio_never_becomes_the_source():
    r = Rig()
    r.tick()
    r.fc.range = 2.0
    r.tick()
    r.epoch += 1
    for i in range(400):                          # healthy 1.5 s, sick 0.05 s, again and again
        r.bridge.healthy = (i % 31) != 30
        r.tick()
    assert r.fc.sets == [1] and r.h.state == vh.WAIT_VIO


def test_unhealthy_in_flight_drops_to_set_1_at_once_and_comes_back_without_a_restart():
    r = Rig()
    r.climb_to_vio()
    r.bridge.healthy = False
    r.tick()
    assert r.fc.sets[-1] == 1 and r.h.state == vh.FALLBACK
    r.bridge.healthy = True
    r.tick(50)
    assert r.h.state == vh.VIO and r.fc.sets[-1] == 2
    assert r.restarts == [1]                      # still high: the tracker was not near the ground
    assert len(r.bridge.anchors) == 1             # same tracker world: the anchor is kept
    assert any(e[1] == 'anchor kept' for e in r.h.events)


def test_dropout_with_a_tracker_reset_re_anchors():
    r = Rig()
    r.climb_to_vio()
    r.bridge.healthy = False
    r.tick()
    r.epoch += 1                                  # the tracker re-chained its world meanwhile
    r.bridge.healthy = True
    r.tick(50)
    assert r.h.state == vh.VIO and len(r.bridge.anchors) == 2


def test_keep_anchor_off_re_anchors_after_every_dropout():
    r = Rig(keep_anchor=False)
    r.climb_to_vio()
    r.bridge.healthy = False
    r.tick()
    r.bridge.healthy = True
    r.tick(50)
    assert r.h.state == vh.VIO and len(r.bridge.anchors) == 2


def test_descent_drops_to_set_1_and_the_next_climb_restarts_the_tracker():
    r = Rig()
    r.climb_to_vio()
    r.fc.range = 1.2                              # inside the band: stay
    r.tick(20)
    assert r.h.state == vh.VIO
    r.fc.range = 0.95
    r.tick()
    assert r.h.state == vh.FALLBACK and r.fc.sets[-1] == 1
    r.fc.range = 0.3
    r.tick(10)
    r.fc.range = 1.6
    r.tick()
    assert r.restarts == [1, 2]


def test_speed_disagreement_blocks_the_switch():
    r = Rig()
    r.tick()
    r.fc.range = 2.0
    r.tick()
    r.epoch += 1
    r.fc.ekf_state = ((0.0, 0.0, -2.0), (1.0, 0.0, 0.0), 0.0)     # EKF says 1 m/s, VIO 0
    r.tick(100)
    assert r.h.state == vh.WAIT_VIO and r.fc.sets == [1]
    r.fc.ekf_state = ((0.0, 0.0, -2.0), (0.3, 0.0, 0.0), 0.0)
    r.tick(50)
    assert r.h.state == vh.VIO


def test_no_rangefinder_means_no_height_switch_but_health_still_counts():
    r = Rig()
    r.tick()
    r.fc.range = None
    r.tick(100)
    assert r.h.state == vh.FALLBACK
    r.climb_to_vio()
    r.fc.range = None
    r.tick(20)
    assert r.h.state == vh.VIO
    r.bridge.healthy = False
    r.tick()
    assert r.h.state == vh.FALLBACK


def test_refused_switch_down_is_retried():
    r = Rig()
    r.climb_to_vio()
    r.fc.refuse = True
    r.fc.range = 0.5
    r.tick()
    assert r.h.state == vh.FALLBACK and r.h.on_set == 2
    n = len(r.fc.sets)
    r.tick(25)                                     # > 1 s
    assert len(r.fc.sets) > n and r.fc.sets[-1] == 1
    r.fc.refuse = False
    r.tick(25)
    assert r.h.on_set == 1


def test_lost_restart_is_asked_again():
    r = Rig(restart_timeout_s=5.0)
    r.tick()
    r.fc.range = 2.0
    r.tick()
    r.tick(110)
    assert r.restarts == [1, 2]


def test_rangefinder_offset_is_the_camera_height():
    r = Rig(rangefinder_to_camera_m=0.25)
    r.tick()
    r.fc.range = 1.3                               # camera at 1.55 m
    r.tick()
    assert r.h.state == vh.WAIT_VIO and r.h.camera_height_m == pytest.approx(1.55)


def test_config_rejects_typos_and_bad_thresholds():
    with pytest.raises(ValueError):
        vh.HandoverConfig.from_dict({'up': 2.0})
    with pytest.raises(ValueError):
        vh.HandoverConfig(up_m=1.0, down_m=1.5)
    with pytest.raises(ValueError):
        vh.HandoverConfig(fallback_set=2, vio_set=2)
    c = vh.HandoverConfig.from_dict({'enabled': True})
    assert (c.up_m, c.down_m, c.fallback_set, c.vio_set) == (1.5, 1.0, 1, 2)


# -- the anchor, through the real bridge ------------------------------------------

class FakeMav:
    def __init__(self):
        self.sent = []

    def __getattr__(self, name):
        if name.endswith('_send'):
            return lambda *a, **k: self.sent.append((name[:-5], a))
        raise AttributeError(name)


def test_anchor_makes_the_vio_pose_the_ekfs_and_leaves_body_velocity_alone():
    clock, mav = Clock(), FakeMav()
    m = types.SimpleNamespace(mav=mav)
    bridge = vb.VioBridge(vb.FrameConvention('FRD', 'FRD', velocity_frame='child'), sender=lambda fn: fn(m),
                          clock=clock, recover_samples=1, log=lambda s: None)
    # the VIO's world: 40 deg off the EKF's, origin elsewhere
    yaw_vio = math.radians(-25.0)
    q = vb.matrix_to_quat(vb.euler_to_matrix(0.02, -0.03, yaw_vio))
    bridge.submit(vb.OdomSample(t=clock.t, position=(1.0, 2.0, -1.5), orientation=q, velocity=(0.4, 0.1, 0.0)))
    bridge.step()
    ekf = ((10.0, -3.0, -1.6), (0.0, 0.0, 0.0), math.radians(15.0))
    h = vh.VioHandover(bridge, vh.HandoverConfig(enabled=True), fc=FakeFc(), log=lambda s: None)
    h._anchor(bridge.latest_raw(), ekf)
    clock.t += 0.05
    bridge.submit(vb.OdomSample(t=clock.t, position=(1.0, 2.0, -1.5), orientation=q, velocity=(0.4, 0.1, 0.0)))
    bridge.step()
    name, a = mav.sent[-1]
    assert name == 'odometry'
    assert a[3:6] == pytest.approx(ekf[0], abs=1e-9)
    r, p, y = vb.matrix_to_euler(vb.quat_to_matrix(a[6]))
    assert (r, p, y) == pytest.approx((0.02, -0.03, ekf[2]), abs=1e-9)
    assert a[7:10] == pytest.approx((0.4, 0.1, 0.0), abs=1e-9)          # body frame: unchanged
    assert a[-3] == mav.sent[0][1][-3] + 1                                 # sent as a reset
    assert bridge.health()['last_position_ned'] == pytest.approx(ekf[0], abs=1e-9)


def test_control_datagram_round_trip_and_garbage():
    raw = vb.encode_vio_control(vb.VIO_CMD_RESTART, 77)
    assert len(raw) == vb.VIO_CTL_SIZE == 12
    assert vb.decode_vio_control(raw) == (vb.VIO_CMD_RESTART, 77)
    for bad in (raw[:-1], b'CVIO' + raw[4:], raw[:5] + b'\x09' + raw[6:]):
        with pytest.raises(ValueError):
            vb.decode_vio_control(bad)


def test_config_starts_the_handover_and_refuses_conflicts():
    cfg = {'enabled': True, 'udp_port': 0, 'handover': {'enabled': True, 'control_port': 0}}
    rt = vb.start_from_config(cfg, sender=lambda fn: None, log=lambda s: None, handover_fc=FakeFc())
    try:
        assert rt.handover is not None and 'handover' in rt.health()
    finally:
        rt.stop()
    with pytest.raises(ValueError):
        vb.start_from_config({'enabled': True, 'source': 'ros2', 'handover': {'enabled': True}},
                             log=lambda s: None)
    with pytest.raises(ValueError):
        vb.start_from_config({'enabled': True, 'udp_port': 0, 'fallback_source_set': 2,
                              'handover': {'enabled': True}}, sender=lambda fn: None, log=lambda s: None)
    with pytest.raises(ValueError):
        vb.start_from_config({'enabled': True, 'udp_port': 0, 'fallback': {'enabled': True},
                              'handover': {'enabled': True}}, sender=lambda fn: None, log=lambda s: None)


def test_health_loss_drops_the_vio_on_the_bridge_thread_without_a_tick():
    # the tick can be stuck behind drone_sdk's link lock (a landing call holds it):
    # in SITL a 0.3 s health loss on descent went unanswered that way
    r = Rig()
    r.climb_to_vio()
    n = len(r.fc.sets)
    r.bridge.trip()                                  # no r.tick()
    assert r.h.state == vh.FALLBACK and r.fc.sets[n:] == [1]
    assert r.h.events[-1][1] == 'source set 1 sent'
    r.bridge.healthy = True
    r.tick(25)                                       # > 1 s: confirmed with an ACKed command
    assert r.h.on_set == 1 and r.fc.sets[-1] == 1


def test_health_loss_while_not_on_the_vio_sends_nothing():
    r = Rig()
    r.tick()
    n = len(r.fc.sets)
    r.bridge.trip()
    assert r.fc.sets[n:] == [] and r.h.state == vh.FALLBACK


def test_handover_reads_the_configured_rangefinder_id():
    fc = FakeFc()
    h = vh.VioHandover(FakeBridge(), vh.HandoverConfig(enabled=True, rangefinder_id=0),
                       fc=fc, log=lambda s: None)
    h.step()
    assert fc.range_ids and set(fc.range_ids) == {0}
    assert vh.HandoverConfig.from_dict({"rangefinder_id": 1}).rangefinder_id == 1
    assert vh.HandoverConfig().rangefinder_id is None


def test_drone_sdk_downward_range_by_sensor_id(monkeypatch):
    import drone_sdk
    from pymavlink.dialects.v20 import ardupilotmega as mavlink
    monkeypatch.setattr(drone_sdk, "_downward_range", None)
    monkeypatch.setattr(drone_sdk, "_downward_ranges", {})

    def ds(sensor_id, cm):
        m = mavlink.MAVLink_distance_sensor_message(0, 8, 3000, cm, 0, sensor_id, 25, 0)
        m._timestamp = time.time()
        return m
    drone_sdk._on_message(None, ds(0, 250))     # the ARK, RNGFND1
    drone_sdk._on_message(None, ds(1, 40))      # another downward sensor, newer
    assert drone_sdk.get_downward_range() == 0.40
    assert drone_sdk.get_downward_range(sensor_id=0) == 2.50
    assert drone_sdk.get_downward_range(sensor_id=1) == 0.40
    assert drone_sdk.get_downward_range(sensor_id=2) is None


def test_land_mode_drops_to_set_1_at_any_height_and_holds_it():
    r = Rig()
    r.climb_to_vio()
    r.fc.range = 3.0                              # well above down_m
    r.fc.fc_mode = 'LAND'
    r.tick()
    assert r.h.state == vh.FALLBACK and r.fc.sets[-1] == 1
    assert any(e[1] == "source set 1 sent" and "LAND" in e[2]["why"] for e in r.h.events)
    r.tick(100)                                   # still LAND, still high: no climb back
    assert r.h.state == vh.FALLBACK and r.fc.sets.count(2) == 1
    r.fc.fc_mode = 'GUIDED'                       # landing aborted: up again, new tracker
    r.tick()
    assert r.h.state == vh.WAIT_VIO and r.restarts == [1, 2]


def test_land_mode_rule_can_be_turned_off_and_unknown_mode_is_ignored():
    r = Rig(landing_modes=[])
    r.climb_to_vio()
    r.fc.range = 3.0
    r.fc.fc_mode = 'LAND'
    r.tick(5)
    assert r.h.state == vh.VIO
    r2 = Rig()
    r2.climb_to_vio()
    r2.fc.fc_mode = None                          # no fresh heartbeat
    r2.tick(5)
    assert r2.h.state == vh.VIO


# -- VIO first, flow as the fallback (VioFallback) ---------------------------------
class FallbackRig:
    def __init__(self, **cfg):
        self.clock, self.fc, self.bridge = Clock(), FakeFc(), FakeBridge()
        self.epoch = 3
        self.f = vh.VioFallback(self.bridge, vh.FallbackConfig(enabled=True, **cfg), fc=self.fc,
                                sidecar_epoch=lambda: self.epoch, clock=self.clock, log=lambda s: None)

    def tick(self, n=1, dt=0.05):
        for _ in range(n):
            self.clock.t += dt
            self.f.step()
        return self.f.state

    def drop(self):
        self.bridge.trip('stalled: no sample for 0.27 s')   # the bridge's thread, no tick
        assert self.f.state == vh.FALLBACK and self.fc.sets[-1] == 2 and self.f.on_set == 0


def test_fallback_starts_on_the_vio_with_one_acked_command_and_no_anchor():
    r = FallbackRig()
    r.bridge.healthy = False
    r.tick(5)
    assert r.f.state == vh.INIT and r.fc.sets == []
    r.bridge.healthy = True
    r.tick(5)
    assert r.f.state == vh.VIO and r.fc.sets == [1] and r.f.on_set == 1 and r.bridge.anchors == []


def test_fallback_drops_to_flow_at_once_and_confirms_with_an_ack():
    r = FallbackRig()
    r.tick()
    r.drop()
    r.tick()
    assert r.fc.sets == [1, 2, 2] and r.f.on_set == 2


def test_fallback_return_with_the_tracker_surviving_keeps_the_boot_world():
    r = FallbackRig()
    r.tick()
    r.drop()
    r.tick(10)
    assert r.f.state == vh.FALLBACK               # still unhealthy
    r.bridge.healthy = True
    r.tick(30)                                    # 1.5 s < settle_s
    assert r.f.state == vh.FALLBACK
    r.tick(20)
    assert r.f.state == vh.VIO and r.fc.sets[-1] == 1
    assert r.bridge.anchors == []                 # the EKF takes the VIO's position
    assert any(e[1] == 'anchor kept' and e[2]['sidecar_reset_counter'] == 3 for e in r.f.events)


def test_fallback_return_after_a_tracker_reset_anchors_onto_the_ekf():
    r = FallbackRig()
    r.tick()
    r.drop()
    r.epoch += 1                                  # a new world
    r.fc.ekf_state = ((5.0, -2.0, -3.0), (0.0, 0.0, 0.0), math.radians(30.0))
    r.bridge.healthy = True
    r.tick(50)
    assert r.f.state == vh.VIO and len(r.bridge.anchors) == 1
    yaw, off = r.bridge.anchors[0]
    assert yaw == pytest.approx(math.radians(30.0)) and off == pytest.approx((5.0, -2.0, -3.0))
    # a second dropout in the same new world keeps that anchor
    r.drop()
    r.bridge.healthy = True
    r.tick(50)
    assert r.f.state == vh.VIO and len(r.bridge.anchors) == 1


def test_fallback_without_a_reset_counter_always_anchors():
    r = FallbackRig()
    r.epoch = None
    r.tick()
    r.drop()
    r.bridge.healthy = True
    r.tick(50)
    assert r.f.state == vh.VIO and len(r.bridge.anchors) == 1


def test_fallback_speed_disagreement_blocks_the_return():
    r = FallbackRig()
    r.tick()
    r.drop()
    r.bridge.healthy = True
    r.fc.ekf_state = ((0.0, 0.0, 0.0), (2.0, 0.0, 0.0), 0.0)
    r.tick(100)
    assert r.f.state == vh.FALLBACK and r.fc.sets[-1] == 2


def test_fallback_manual_return_waits_with_the_anchor_set():
    r = FallbackRig(auto_return=False)
    r.tick()
    r.drop()
    r.epoch += 1
    r.bridge.healthy = True
    r.tick(50)
    assert r.f.state == vh.READY and r.fc.sets[-1] == 2 and len(r.bridge.anchors) == 1
    r.bridge.trip()                               # lost again before the operator returned
    assert r.f.state == vh.FALLBACK


def test_fallback_refused_fallback_is_retried_every_second():
    r = FallbackRig()
    r.tick()
    r.fc.refuse = True
    r.drop()
    r.tick()                                      # confirm: refused
    n = len(r.fc.sets)
    r.tick(10)                                    # 0.5 s
    assert len(r.fc.sets) == n
    r.tick(12)
    assert len(r.fc.sets) == n + 1


def test_fallback_config_and_runtime():
    with pytest.raises(ValueError):
        vh.FallbackConfig.from_dict({'fallback_set': 1})          # same as vio_set
    with pytest.raises(ValueError):
        vh.FallbackConfig.from_dict({'fallbak_set': 2})
    rt = vb.start_from_config({'enabled': True, 'udp_port': 0, 'fallback_source_set': 2},
                              sender=lambda fn: None, log=lambda s: None, handover_fc=FakeFc())
    try:
        assert isinstance(rt.handover, vh.VioFallback) and rt.handover.cfg.fallback_set == 2
        assert rt.bridge.fallback_source_set is None              # the controller switches, not the bridge
    finally:
        rt.stop()
