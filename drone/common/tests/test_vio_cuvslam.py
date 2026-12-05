"""vio_cuvslam (the cuVSLAM sidecar): the parts that need no GPU or camera.

The levelled world it sends must, through the daemon's default convention
(world FRD, child OPTICAL, mount [0, -90, 0]), give the aircraft's real
attitude with heading 0 = the nose at start; the IMU merge must interpolate
accel onto gyro times in order; still-detection must tolerate gyro bias but
not motion. The tracker itself (cuvslam) is exercised by the EuRoC replay
(drone/sim/vio_euroc_replay.py) on a GPU box.

Run: cd eco && python3 -m pytest drone/common/tests/test_vio_cuvslam.py -v
"""

import math
import sys
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import vio_bridge as vb  # noqa: E402
import vio_cuvslam as vc  # noqa: E402

D = math.radians
# down camera, image top toward the nose: optical x = body right, y = body back, z = body down
R_BODY_CAM = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])


def M(r):
    return np.array(r, float)


def body_attitude_seen_by_fc(R_L_cam):
    conv = vb.FrameConvention('FRD', 'OPTICAL', mount_rpy_deg=(0, -90, 0), velocity_frame='world')
    return M(conv.attitude(vc.quat_wxyz(R_L_cam)))


@pytest.mark.parametrize('roll,pitch,yaw', [(0, 0, 0), (0, 0, 70), (3, -4, -120), (8, 5, 179)])
def test_levelled_down_camera_gives_body_attitude_with_heading_zero_at_start(roll, pitch, yaw):
    # truth: the aircraft sits at (roll, pitch, yaw); cuVSLAM's world is the camera at start
    R_ned_body = M(vb.euler_to_matrix(D(roll), D(pitch), D(yaw)))
    R_ned_cam0 = R_ned_body @ R_BODY_CAM
    g_cam = R_ned_cam0.T @ np.array([0.0, 0.0, 1.0])          # gravity seen by the camera
    R_w_rig = np.eye(3)                                         # world = rig at start
    R_L_w = vc.level_rotation(R_w_rig @ g_cam, R_w_rig @ [0, 0, 1.0], R_w_rig @ [0, -1.0, 0])
    att = body_attitude_seen_by_fc(R_L_w @ R_w_rig)
    r, p, y = vb.matrix_to_euler(tuple(map(tuple, att)))
    assert (math.degrees(r), math.degrees(p)) == pytest.approx((roll, pitch), abs=1e-6)
    assert math.degrees(y) == pytest.approx(0.0, abs=0.5)      # heading 0 = the nose at start
    # later: the aircraft yawed 30 deg right and moved; the levelled world is frozen
    R_ned_body2 = M(vb.euler_to_matrix(0, 0, D(yaw + 30)))
    R_w_rig2 = R_ned_cam0.T @ (R_ned_body2 @ R_BODY_CAM)       # cuVSLAM: rig now in world (= cam0)
    att2 = body_attitude_seen_by_fc(R_L_w @ R_w_rig2)
    r2, p2, y2 = vb.matrix_to_euler(tuple(map(tuple, att2)))
    assert math.degrees(r2) == pytest.approx(0.0, abs=1e-6) and math.degrees(p2) == pytest.approx(0.0, abs=1e-6)
    assert math.degrees(y2) == pytest.approx(30.0, abs=0.5)


def test_forward_camera_levels_on_the_lens_axis():
    # forward camera: optical z = body forward, x = right, y = down
    R_body_cam = np.array([[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
    g_cam = R_body_cam.T @ np.array([0.0, 0.0, 1.0])
    R_L_w = vc.level_rotation(g_cam, np.array([0, 0, 1.0]), np.array([0, -1.0, 0]))
    conv = vb.FrameConvention('FRD', 'OPTICAL', mount_rpy_deg=(0, 0, 0), velocity_frame='world')
    assert np.allclose(M(conv.attitude(vc.quat_wxyz(R_L_w))), np.eye(3), atol=1e-9)


def still(n=200, gyro_bias=(0.02, -0.07, 0.03), accel=(0.0, -9.81, 0.0), noise=0.01, seed=0, dt_ns=5_000_000):
    rng = np.random.default_rng(seed)
    return [vc.ImuSample(i * dt_ns, np.array(gyro_bias) + rng.normal(0, noise, 3),
                         np.array(accel) + rng.normal(0, noise * 5, 3)) for i in range(n)]


def test_still_detection_tolerates_bias_but_not_motion():
    lv = vc.Leveller()
    for s in still():
        lv.add(s)
    g = lv.gravity_imu()
    assert g is not None and np.allclose(g, [0, 1, 0], atol=0.02)    # gravity points along +y (down)
    lv = vc.Leveller()
    for i, s in enumerate(still()):
        s.gyro = s.gyro + np.array([0.0, 0.0, 0.3 * math.sin(i * 0.2)])   # turning
        lv.add(s)
    assert lv.gravity_imu() is None
    lv = vc.Leveller()
    for i, s in enumerate(still()):
        s.accel = s.accel + np.array([2.0 * math.sin(i * 0.3), 0, 0])     # shaken
        lv.add(s)
    assert lv.gravity_imu() is None
    lv = vc.Leveller()
    for s in still(n=30):                                                 # not enough yet
        lv.add(s)
    assert lv.gravity_imu() is None


def test_imu_combiner_interpolates_accel_onto_gyro_times_in_order():
    c = vc.ImuCombiner()
    out = []
    out += c.add_accel(0, (0.0, 0.0, 0.0))
    out += c.add_gyro(1_000_000, (1.0, 0.0, 0.0))      # waits: no accel after it yet
    assert out == []
    out += c.add_gyro(3_000_000, (2.0, 0.0, 0.0))
    out += c.add_accel(4_000_000, (4.0, 0.0, 0.0))     # releases both
    assert [s.t_ns for s in out] == [1_000_000, 3_000_000]
    assert out[0].accel[0] == pytest.approx(1.0) and out[1].accel[0] == pytest.approx(3.0)
    assert out[1].gyro[0] == 2.0
    # an accel stream that stopped: the gyro sample goes out with the newest accel after max_wait
    late = c.add_gyro(5_000_000, (0.0, 0.0, 0.0))
    late += c.add_gyro(5_000_000 + c.max_wait_ns + 1, (0.0, 0.0, 0.0))
    assert [s.t_ns for s in late][:1] == [5_000_000] and late[0].accel[0] == pytest.approx(4.0)


def test_sender_datagram_decodes_to_what_was_tracked():
    import socket
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(('127.0.0.1', 0))
    rx.settimeout(2.0)
    tx = vc.UdpPoseSender(rx.getsockname()[1])
    R = M(vb.euler_to_matrix(0.1, -0.2, 0.3))
    p = vc.VioPose(t_ns=1, t_mono=123.5, position=np.array([1.0, 2.0, -3.0]), R_world_cam=R,
                   velocity=np.array([0.5, 0.0, 0.0]), pose_var=[1e-4] * 6, quality=88,
                   reset_counter=2, reset=True, lost=False, track_ms=1.5)
    tx.send(p)
    d = vb.decode_vio_datagram(rx.recv(4096))
    assert d.seq == 1 and d.t_valid == 123.5 and d.reset and d.reset_counter == 2 and d.quality == 88
    assert np.allclose(M(vb.quat_to_matrix(d.orientation)), R, atol=1e-12)
    assert np.allclose(d.position, [1, 2, -3]) and np.allclose(d.velocity, [0.5, 0, 0])
    tx.send(vc.VioPose(t_ns=2, t_mono=124.0, why='tracking lost'))
    d2 = vb.decode_vio_datagram(rx.recv(4096))
    assert d2.lost and d2.quality == -1 and d2.seq == 2
    rx.close()


def test_imu_noise_from_config_rejects_typos():
    n = vc.ImuNoise.from_dict({'gyroscope_noise_density': 1e-3})
    assert n.gyroscope_noise_density == 1e-3 and n.accelerometer_random_walk == 3.0e-3
    with pytest.raises(ValueError):
        vc.ImuNoise.from_dict({'gyro_noise': 1e-3})


def test_hover_leveller_ignores_vibration_but_not_turning():
    # after a restart in flight: rotor vibration gives a big gyro spread (SITL: ~1.85 rad/s std)
    def hover(turn=0.0, seed=3):
        rng = np.random.default_rng(seed)
        vib = lambda t, f: 2.6 * math.sin(2 * math.pi * f * t)          # noqa: E731  (1.85 rad/s rms)
        return [vc.ImuSample(i * 5_000_000, np.array([vib(i * 0.005, 37.0), vib(i * 0.005, 41.0), turn])
                             + rng.normal(0, 0.02, 3),
                             np.array([0.05, -9.81, 0.02]) + rng.normal(0, 0.3, 3)) for i in range(220)]
    strict = vc.Leveller()
    hl = vc.Leveller(window_s=1.0, max_gyro_std=math.inf, max_gyro_mean=0.25, max_accel_dev=0.6, max_accel_std=1.5)
    for s in hover():
        strict.add(s)
        hl.add(s)
    assert strict.gravity_imu() is None
    g = hl.gravity_imu()
    assert g is not None and math.degrees(math.acos(float(g @ np.array([0, 1.0, 0])))) < 1.0
    hl = vc.Leveller(window_s=1.0, max_gyro_std=math.inf, max_gyro_mean=0.25, max_accel_dev=0.6, max_accel_std=1.5)
    for s in hover(turn=0.5):
        hl.add(s)
    assert hl.gravity_imu() is None
