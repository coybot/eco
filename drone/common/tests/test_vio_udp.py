"""vio_bridge's sidecar link: the UDP wire format, UdpOdometrySource, and the
`vio:` config section that starts it all from the daemon.

The sidecar (vio_cuvslam.py) sends the LEFT IR camera's optical frame in a
gravity-aligned world (z down) with world-frame velocity; the config's
convention (world FRD, child OPTICAL, mount [0, -90, 0]) must turn that into
the aircraft's own attitude for a camera looking straight down with the top
of the image toward the nose. These tests pin that with poses whose answer is
known by hand, through a real localhost socket.

Run: cd eco && python3 -m pytest drone/common/tests/test_vio_udp.py -v
"""

import math
import socket
import sys
import time
import types
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import vio_bridge as vb  # noqa: E402

D = math.radians


class FakeMav:
    def __init__(self):
        self.sent = []

    def __getattr__(self, name):
        if name.endswith('_send'):
            return lambda *a, **k: self.sent.append((name[:-5], a))
        raise AttributeError(name)


class Clock:
    def __init__(self, t=100.0):
        self.t = t

    def __call__(self):
        return self.t


def sender_for(mav):
    m = types.SimpleNamespace(mav=mav)
    return lambda fn: fn(m)


def down_convention():
    return vb.FrameConvention('FRD', 'OPTICAL', mount_rpy_deg=(0.0, -90.0, 0.0), velocity_frame='world')


def camera_quat_for_body(r_nb):
    """The optical frame's orientation in the world for a body attitude r_nb,
    for the down-looking camera: optical x = body right, y = body back,
    z = body down."""
    r_body_opt = ((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))
    return vb.matrix_to_quat(vb.mat_mul(r_nb, r_body_opt))


def dgram(seq, t, pos=(0.0, 0.0, 0.0), q=None, vel=(0.0, 0.0, 0.0), **kw):
    q = q if q is not None else camera_quat_for_body(vb.IDENTITY)
    return vb.VioDatagram(seq=seq, t_valid=t, t_sent=t + 0.004, position=pos, orientation=q,
                          velocity=vel, pose_var=(1e-4,) * 3 + (1e-5,) * 3, quality=90, **kw)


# -- wire format -------------------------------------------------------------------

def test_round_trip_keeps_every_field():
    d = vb.VioDatagram(seq=7, t_valid=12.5, t_sent=12.51, position=(1.0, -2.0, 3.0),
                       orientation=(0.5, 0.5, -0.5, 0.5), velocity=(0.1, 0.2, -0.3),
                       angular_velocity=None, pose_var=(1e-3, 2e-3, 3e-3, 1e-4, 2e-4, 3e-4),
                       quality=63, reset_counter=4, reset=True, lost=False, track_ms=1.25)
    raw = vb.encode_vio_datagram(d)
    assert len(raw) == vb.VIO_UDP_SIZE == 140
    back = vb.decode_vio_datagram(raw)
    assert back.seq == 7 and back.reset_counter == 4 and back.reset and not back.lost
    assert back.quality == 63
    assert back.t_valid == 12.5 and back.t_sent == 12.51
    assert back.position == pytest.approx((1.0, -2.0, 3.0))
    assert back.orientation == pytest.approx((0.5, 0.5, -0.5, 0.5))
    assert back.velocity == pytest.approx((0.1, 0.2, -0.3), abs=1e-7)
    assert back.angular_velocity is None                  # NaN on the wire = none
    assert back.pose_var == pytest.approx((1e-3, 2e-3, 3e-3, 1e-4, 2e-4, 3e-4), rel=1e-6)
    assert back.track_ms == pytest.approx(1.25)


def test_unknown_fields_travel_as_none():
    d = vb.VioDatagram(seq=1, t_valid=1.0, t_sent=1.0, position=(0, 0, 0), orientation=(1, 0, 0, 0),
                       lost=True, quality=-1)
    back = vb.decode_vio_datagram(vb.encode_vio_datagram(d))
    assert back.velocity is None and back.pose_var is None and back.lost and back.quality == -1


@pytest.mark.parametrize('mangle', [
    lambda b: b[:-1],                                   # short
    lambda b: b + b'\0',                                # long
    lambda b: b'XVIO' + b[4:],                          # magic
    lambda b: b[:4] + bytes([2]) + b[5:],               # version
])
def test_decode_rejects_anything_else(mangle):
    raw = vb.encode_vio_datagram(dgram(1, 1.0))
    with pytest.raises(ValueError):
        vb.decode_vio_datagram(mangle(raw))


# -- frames: what the FC receives for a down-looking camera -------------------------

def run_source(datagrams, clock, mav, **bridge_kw):
    bridge_kw.setdefault('recover_samples', 1)
    b = vb.VioBridge(down_convention(), sender=sender_for(mav), clock=clock,
                     log=lambda s: None, **bridge_kw)
    src = vb.UdpOdometrySource(b, port=0, clock=clock)
    try:
        for d in datagrams:
            clock.t = max(clock.t, d.t_valid + 0.005)
            src.handle(vb.encode_vio_datagram(d))
            b.step()
    finally:
        src.stop()
    return b, src


def odoms(mav):
    return [a for n, a in mav.sent if n == 'odometry']


def test_level_nose_north_is_identity_attitude():
    clock, mav = Clock(), FakeMav()
    run_source([dgram(1, 100.0, pos=(1.0, 2.0, -3.0), vel=(2.0, 0.0, 0.0))], clock, mav)
    (a,) = odoms(mav)
    assert a[1] == vb.MAV_FRAME_LOCAL_FRD and a[2] == vb.MAV_FRAME_BODY_FRD
    assert a[3:6] == pytest.approx((1.0, 2.0, -3.0))              # world FRD == NED: unchanged
    assert a[6] == pytest.approx([1.0, 0.0, 0.0, 0.0], abs=1e-12)  # q body -> NED
    assert a[7:10] == pytest.approx((2.0, 0.0, 0.0), abs=1e-12)     # forward in the body


@pytest.mark.parametrize('roll,pitch,yaw', [(0, 0, 90), (10, 0, 0), (0, 15, 0), (5, -8, -135)])
def test_body_attitude_and_velocity_recovered(roll, pitch, yaw):
    r_nb = vb.euler_to_matrix(D(roll), D(pitch), D(yaw))
    v_ned = (1.0, -0.5, 0.2)
    clock, mav = Clock(), FakeMav()
    run_source([dgram(1, 100.0, q=camera_quat_for_body(r_nb), vel=v_ned)], clock, mav)
    (a,) = odoms(mav)
    got = vb.matrix_to_euler(vb.quat_to_matrix(a[6]))
    assert got == pytest.approx((D(roll), D(pitch), D(yaw)), abs=1e-9)
    v_body = vb.mat_vec(vb.mat_T(r_nb), v_ned)
    assert a[7:10] == pytest.approx(v_body, abs=1e-6)   # f32 on the wire


# -- the source's behaviour --------------------------------------------------------

def test_lost_datagrams_are_not_submitted_and_the_watchdog_trips():
    clock, mav = Clock(), FakeMav()
    good = [dgram(i, 100.0 + i / 30) for i in range(1, 6)]
    b, src = run_source(good, clock, mav, stall_timeout_s=0.25)
    assert b.healthy
    lost = vb.VioDatagram(seq=6, t_valid=clock.t + 0.03, t_sent=clock.t + 0.03, position=(0, 0, 0),
                          orientation=(1, 0, 0, 0), lost=True, quality=-1)
    src.handle(vb.encode_vio_datagram(lost))
    assert src.stats['lost_flagged'] == 1 and src.stats['submitted'] == 5
    clock.t += 0.3
    b.step()
    assert not b.healthy and 'stalled' in b.health()['reason']


def test_sender_reset_bumps_the_fc_reset_counter():
    clock, mav = Clock(), FakeMav()
    ds = [dgram(1, 100.0), dgram(2, 100.033),
          # a relocalisation: the frame jumps 3 m - flagged, so it must go out as a reset
          dgram(3, 100.066, pos=(3.0, 0.0, 0.0), reset=True, reset_counter=1),
          dgram(4, 100.1, pos=(3.0, 0.0, 0.0), reset_counter=1)]
    b, _ = run_source(ds, clock, mav)
    counters = [a[-3] for a in odoms(mav)]
    assert counters == [0, 0, 1, 1]
    assert b.healthy


def test_unflagged_jump_is_refused():
    clock, mav = Clock(), FakeMav()
    ds = [dgram(1, 100.0), dgram(2, 100.033), dgram(3, 100.066, pos=(3.0, 0.0, 0.0))]
    b, _ = run_source(ds, clock, mav)
    assert len(odoms(mav)) == 2 and not b.healthy and 'jumped' in b.health()['reason']


def test_future_stamp_is_clamped_to_now():
    clock = Clock(50.0)
    d = vb.decode_vio_datagram(vb.encode_vio_datagram(dgram(1, 51.0)))
    assert vb.datagram_to_sample(d, clock()).t == 50.0


def test_seq_gaps_and_garbage_are_counted():
    clock, mav = Clock(), FakeMav()
    b, src = run_source([dgram(1, 100.0), dgram(3, 100.066)], clock, mav)
    assert src.stats['seq_gaps'] == 1
    src2 = vb.UdpOdometrySource(b, port=0, clock=clock)
    try:
        assert not src2.handle(b'not a datagram')
        assert src2.stats['bad'] == 1
    finally:
        src2.stop()


def test_real_socket_delivers_to_the_bridge():
    mav = FakeMav()
    b = vb.VioBridge(down_convention(), sender=sender_for(mav), log=lambda s: None, recover_samples=1)
    src = vb.UdpOdometrySource(b, port=0)
    try:
        tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        t = time.monotonic()
        tx.sendto(vb.encode_vio_datagram(dgram(1, t, pos=(0.5, 0.0, -1.0))), ('127.0.0.1', src.port))
        end = time.monotonic() + 2.0
        while src.stats['submitted'] == 0 and time.monotonic() < end:
            time.sleep(0.01)
        assert src.stats['submitted'] == 1
        b.step()
        assert odoms(mav)[0][3:6] == pytest.approx((0.5, 0.0, -1.0))
        tx.close()
    finally:
        src.stop()


def test_udp_source_requires_world_velocity():
    b = vb.VioBridge(vb.FrameConvention('FRD', 'OPTICAL'), sender=lambda fn: None, log=lambda s: None)
    with pytest.raises(ValueError):
        vb.UdpOdometrySource(b, port=0)


def test_binds_loopback_only():
    b = vb.VioBridge(down_convention(), sender=lambda fn: None, log=lambda s: None)
    src = vb.UdpOdometrySource(b, port=0)
    try:
        assert src.sock.getsockname()[0] == '127.0.0.1'
    finally:
        src.stop()


# -- config ---------------------------------------------------------------------

def test_disabled_or_missing_section_starts_nothing():
    assert vb.start_from_config(None) is None
    assert vb.start_from_config({}) is None
    assert vb.start_from_config({'enabled': False, 'udp_port': 1}) is None


def test_example_config_section_starts_and_streams():
    import yaml
    example = Path(__file__).resolve().parents[1] / 'config.yaml.example'
    cfg = dict(yaml.safe_load(example.read_text())['vio'])
    assert cfg['enabled'] is False                     # shipped off
    cfg.update(enabled=True, udp_port=0)
    mav = FakeMav()
    rt = vb.start_from_config(cfg, sender=sender_for(mav), log=lambda s: None)
    try:
        c = rt.bridge.convention
        assert (c.world, c.child, c.mount_rpy_deg, c.velocity_frame) == ('FRD', 'OPTICAL', (0.0, -90.0, 0.0), 'world')
        tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        t0 = time.monotonic()
        for i in range(12):
            t = time.monotonic()
            tx.sendto(vb.encode_vio_datagram(dgram(i + 1, t, pos=(0.01 * i, 0.0, 0.0))),
                      ('127.0.0.1', rt.source.port))
            time.sleep(1 / 30)
        end = time.monotonic() + 2.0
        while not odoms(mav) and time.monotonic() < end:
            time.sleep(0.01)
        tx.close()
        h = rt.health()
        assert h['healthy'] and h['sent'] >= 1 and odoms(mav)
        assert h['latencyMs'] == pytest.approx(4.0, abs=0.5) and time.monotonic() - t0 < 5
    finally:
        rt.stop()


def test_bad_watchdog_key_fails_loudly():
    with pytest.raises(ValueError):
        vb.start_from_config({'enabled': True, 'udp_port': 0, 'watchdog': {'stall_timeout': 1}},
                             sender=lambda fn: None, log=lambda s: None)
    with pytest.raises(ValueError):
        vb.start_from_config({'enabled': True, 'source': 'serial'}, log=lambda s: None)


def test_sample_without_velocity_goes_as_position_only():
    # ArduPilot 4.7.1 hands ODOMETRY velocity to the EKF without a NaN check
    clock, mav = Clock(), FakeMav()
    run_source([dgram(1, 100.0, vel=None), dgram(2, 100.033, vel=(0.1, 0.0, 0.0))], clock, mav)
    kinds = [n for n, _ in mav.sent]
    assert kinds == ['vision_position_estimate', 'odometry']
    assert all(math.isfinite(v) for v in odoms(mav)[0][7:10])


def test_a_covariance_arducopter_would_sqrt_negative_goes_as_unknown():
    # 4.7.1 handle_odometry: sqrtf(c0+c6+c11), sqrtf(c15+c18+c20) unchecked unless c0 is NaN;
    # SITL traps the FE_INVALID and aborts
    def c6(pos, ang):
        return [[(pos if i < 3 else ang) if i == j else 0.0 for j in range(6)] for i in range(6)]
    good = vb.pose_cov_for_fc(c6(1e-4, 1e-5))
    assert good[0] == 1e-4 and good[15] == 1e-5
    for bad in (c6(-1e-4, 1e-5), c6(1e-4, -1e-5), c6(float('nan'), 1e-5), c6(1e-4, float('inf'))):
        out = vb.pose_cov_for_fc(bad)
        assert math.isnan(out[0]) and len(out) == 21
    assert math.isnan(vb.pose_cov_for_fc(None)[0])


def test_hold_submits_nothing_but_keeps_the_newest_datagram():
    clock, mav = Clock(), FakeMav()
    clock.t = 100.0
    b = vb.VioBridge(down_convention(), sender=sender_for(mav), clock=clock, log=lambda s: None,
                     recover_samples=1)
    src = vb.UdpOdometrySource(b, port=0, clock=clock)
    try:
        src.hold(1.0)
        d = dgram(1, 100.0)
        assert src.handle(vb.encode_vio_datagram(d)) is False
        assert src.stats['held'] == 1 and src.last is not None and src.stats['submitted'] == 0
        clock.t = 101.5
        assert src.handle(vb.encode_vio_datagram(dgram(2, 101.4))) is True
    finally:
        src.stop()
