"""depthnav_policy: depth resampling, frames, the controller wrapper and its config.

The policy itself needs the (unpublished) ONNX; tests that run it are skipped
without it. Place it with: cd drone/models && python setup_models.py --depthnav-onnx PATH

Run: python3 -m pytest drone/common/tests/test_depthnav_policy.py -v
"""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import depthnav_policy as dp  # noqa: E402
import world3d as w3  # noqa: E402
from l5_core import Agent, Observation  # noqa: E402
from vehicle_class import get_class  # noqa: E402

ONNX = Path(__file__).resolve().parents[2] / "models" / dp.DEFAULT_ONNX


class FakePolicy:
    """Records what it was fed; returns a fixed [thrust(3), yaw] in the START frame."""

    def __init__(self, action):
        self.action = np.asarray(action, dtype=np.float64)
        self.calls = []
        self.resets = 0

    def reset(self):
        self.resets += 1

    def step(self, depth, state, target):
        self.calls.append((np.array(depth), np.array(state), np.array(target)))
        return self.action.copy()


def _obs():
    return Observation("a", np.zeros(3, np.float32), 0.0, [], np.zeros(45, np.float32),
                       10.0, 1.0, [])


def _agent(pos=(0, 0, 2), yaw=0.0, goal=(10, 0, 2), vel=(0, 0, 0)):
    a = Agent(id="a", vclass=get_class("quadcopter"), pos=np.array(pos, np.float32),
              yaw=yaw, goal=None if goal is None else np.array(goal, np.float32))
    a.vel = np.asarray(vel, np.float32)
    return a


# --------------------------------------------------------------------------- resampling
def test_camera_constants_match_depthnav():
    assert (dp.DN_H, dp.DN_W) == (72, 128)
    assert math.degrees(dp.DN_VFOV) == pytest.approx(57.86, abs=0.05)


def test_resample_same_camera_is_identity():
    rng = np.random.default_rng(0)
    img = rng.uniform(0.5, 9.0, (72, 128))
    out = dp.resample_depth(img, dp.DN_FX, dp.DN_FY, dp.DN_CX, dp.DN_CY)
    assert np.allclose(out, img, atol=1e-5)


def test_resample_invalid_near_far_read_far():
    img = np.full((72, 128), 3.0)
    img[0, 0] = 0.0
    img[1, 1] = np.nan
    img[2, 2] = 0.01        # nearer than near
    img[3, 3] = 25.0        # beyond far
    out = dp.resample_depth(img, dp.DN_FX, dp.DN_FY, dp.DN_CX, dp.DN_CY, near=0.05, far=10.0)
    for i in range(4):
        assert out[i, i] == pytest.approx(10.0)
    assert out[10, 10] == pytest.approx(3.0)


def test_resample_d435i_plane_and_thin_pole_survive_downsampling():
    # 848x480 D435i-like source: a wall at 4 m, with a 1-px-wide pole at 2 m
    fx = 424 / math.tan(math.radians(87) / 2)
    src = np.full((480, 848), 4.0)
    src[:, 500] = 2.0
    out = dp.resample_depth(src, fx, fx, 424, 240)
    assert np.median(out) == pytest.approx(4.0, abs=1e-3)
    # the pole maps to one depthnav column, at its own depth (min splat keeps it)
    col = int(math.floor(dp.DN_FX * (500.5 - 424) / fx + dp.DN_CX))
    assert np.all(out[5:-5, col] == pytest.approx(2.0, abs=1e-3))
    # depthnav's 89 deg is wider than 87: the outermost columns see nothing -> far
    assert np.all(out[:, 0] == pytest.approx(10.0))


def test_resample_pitched_mount_matches_direct_render():
    """A D435i pitched 15 deg down, resampled, equals depthnav's own (level) camera
    rendered directly, wherever both see the scene."""
    boxes = [w3.Box3D(5, 0.5, 2, 0.5, 1.0, 1.0), w3.Box3D(7, -2, 1.5, 0.5, 0.5, 1.5)]
    rwb = w3.body_rotation(0.3)
    pitch = math.radians(-15)
    src = w3.depth_image((0, 0, 2), rwb, boxes, width=424, height=240,
                         fx=212 / math.tan(math.radians(43.5)), mount_pitch=pitch)
    src[src == 0] = np.nan
    fx = 212 / math.tan(math.radians(43.5))
    got = dp.resample_depth(src, fx, fx, 212, 120, mount_pitch_rad=pitch)
    ref = w3.depth_image((0, 0, 2), rwb, boxes, width=128, height=72, fx=dp.DN_FX)
    ref[(ref == 0) | (ref > 10)] = 10.0
    # everything depthnav's camera sees within 10 m, the resampled image sees too
    assert not np.any((ref < 10.0) & (got >= 10.0))
    both = (ref < 10.0) & (got < 10.0)
    assert both.mean() > 0.35
    diff = np.abs(got - ref)[both]
    assert np.median(diff) < 0.05             # min over a pixel's footprint vs its centre ray
    assert np.percentile(diff, 90) < 0.25


# --------------------------------------------------------------------------- world3d images
def test_depth_image_centre_ground_and_yaw():
    b = [w3.Box3D(5, 0, 2, 0.5, 1, 1)]
    img = w3.depth_image((0, 0, 2), w3.body_rotation(0.0), b)
    assert img[w3.D435I_H // 2, w3.D435I_W // 2] == pytest.approx(4.5, abs=1e-4)
    # bottom row hits the ground plane in front
    assert 3.0 < img[-1, w3.D435I_W // 2] < 4.5
    # facing away from the box: only ground below the horizon, nothing above it
    img = w3.depth_image((0, 0, 2), w3.body_rotation(math.pi), b)
    assert np.all(img[: w3.D435I_H // 2] == 0.0)
    # no ground: nothing at all
    img = w3.depth_image((0, 0, 2), w3.body_rotation(math.pi), b, ground_z=None)
    assert np.all(img == 0.0)


def test_depth_image_noise_is_seeded():
    b = [w3.Box3D(5, 0, 2, 0.5, 1, 1)]
    a1 = w3.depth_image((0, 0, 2), w3.body_rotation(0), b, noise_std=0.02, noise_k=0.005,
                        dropout=0.02, rng=np.random.default_rng(3))
    a2 = w3.depth_image((0, 0, 2), w3.body_rotation(0), b, noise_std=0.02, noise_k=0.005,
                        dropout=0.02, rng=np.random.default_rng(3))
    clean = w3.depth_image((0, 0, 2), w3.body_rotation(0), b)
    assert np.array_equal(a1, a2)
    assert 0.0 < np.mean(np.abs(a1 - clean)[(a1 > 0) & (clean > 0)]) < 0.2


# --------------------------------------------------------------------------- attitude
def test_quaternion_and_attitude():
    assert np.allclose(dp.quat_wxyz(np.eye(3)), [1, 0, 0, 0])
    q = dp.quat_wxyz(dp._rot_z(math.pi / 2))
    assert np.allclose(q, [math.cos(math.pi / 4), 0, 0, math.sin(math.pi / 4)])
    r = dp.attitude_from_thrust(np.array([0, 0, 9.81]), 0.7)
    assert np.allclose(r, dp._rot_z(0.7), atol=1e-9)
    # thrust tilted forward-east: body z leans east, x stays east-ish
    r = dp.attitude_from_thrust(np.array([2.0, 0, 9.81]), 0.0)
    assert r[0, 2] > 0.1 and r[0, 0] > 0.9 and abs(np.linalg.det(r) - 1) < 1e-9


# --------------------------------------------------------------------------- controller
def test_controller_frames_and_integration():
    """Goal due north while facing north: START frame x = north. Thrust (1, 0, g) in
    START = 1 m/s^2 north -> after one 0.1 s tick, 0.1 m/s body-forward, no yaw."""
    pol = FakePolicy([1.0, 0.0, dp.GRAVITY, 0.0])
    img = np.full((72, 128), 10.0, np.float32)
    ctl = dp.DepthnavController(policy=pol, image_fn=lambda: img, control_dt=0.1)
    a = ctl(_agent(yaw=math.pi / 2, goal=(0, 10, 2)), _obs())
    assert len(pol.calls) == 5                         # 0.1 s / depthnav's 0.02 s
    _, state, target = pol.calls[0]
    assert np.allclose(state[:4], [1, 0, 0, 0], atol=1e-6)   # body == START frame
    assert np.allclose(state[4:], 0, atol=1e-9)
    assert np.allclose(target, [3.0, 0, 0, 0.1], atol=1e-6)  # capped at quad 3 m/s; 1/10 m
    assert a[0] == pytest.approx(0.1, abs=1e-6)
    assert np.allclose(a[1:], 0, atol=1e-6)


def test_controller_yaw_command_and_caps():
    # policy wants heading +90 deg in START (goal straight ahead east): turn left
    pol = FakePolicy([50.0, 0.0, dp.GRAVITY, math.pi / 2])
    ctl = dp.DepthnavController(policy=pol, image_fn=lambda: np.full((72, 128), 10.0),
                                control_dt=0.1, leash_mps=1.0)
    ag = _agent()
    a = ctl(ag, _obs())
    vc = get_class("quadcopter")
    assert a[3] == pytest.approx(vc.max_yaw_rate_radps)       # 4 * pi/2 capped at 1.5
    assert np.linalg.norm(a[:3]) <= vc.max_speed_mps + 1e-6   # speed cap
    # leash: the vehicle did not move, so the reference restarts within 1 m/s of 0
    pol.action = np.array([0.0, 0.0, dp.GRAVITY, 0.0])
    a = ctl(ag, _obs())
    assert np.linalg.norm(a[:3]) == pytest.approx(1.0, abs=1e-6)


def test_controller_altitude_floor_and_blind_hover():
    pol = FakePolicy([0.0, 0.0, 0.0, 0.0])                     # free fall
    imgs = [np.full((72, 128), 10.0)]
    ctl = dp.DepthnavController(policy=pol, image_fn=lambda: imgs[0], control_dt=0.1)
    a = ctl(_agent(pos=(0, 0, 0.5)), _obs())
    assert a[2] == 0.0                                         # below the 0.8 m floor
    imgs[0] = None
    a = ctl(_agent(), _obs())
    assert np.all(a == 0.0)


def test_descent_is_limited_so_the_aircraft_stops_at_the_floor():
    pol = FakePolicy([0.0, 0.0, 0.0, 0.0])                     # free fall: wants to descend
    ctl = dp.DepthnavController(policy=pol, image_fn=lambda: np.full((72, 128), 10.0),
                                control_dt=0.1)
    assert ctl.max_descent_mps(0.8) == 0.0 and ctl.max_descent_mps(0.3) == 0.0
    lim = [ctl.max_descent_mps(z) for z in (1.0, 1.5, 2.5, 4.0)]
    assert all(b > a > 0 for a, b in zip(lim, lim[1:]))
    a = ctl(_agent(pos=(0, 0, 1.2), vel=(0, 0, -2.0)), _obs())
    assert a[2] == pytest.approx(-ctl.max_descent_mps(1.2), abs=1e-6)
    # worst case for every height: start at that limit, still accelerating down at full
    # rate, under the fitted response (tau 0.2 s, 1 m/s^2, 2 m/s^3): stays above the floor
    for z0 in (1.0, 1.5, 2.5, 4.0, 6.0):
        v, acc, z, dt = -ctl.max_descent_mps(z0), -1.0, z0, 0.005
        for _ in range(4000):
            acc += float(np.clip((0.0 - v) / 0.2 - acc, -2.0 * dt, 2.0 * dt))
            acc = float(np.clip(acc, -1.0, 1.0))
            v += acc * dt
            z += v * dt
            assert z > 0.8 - 0.03, z0
    # descent_decel_mps2=None: the old rule (stop only below the floor)
    old = dp.DepthnavController(policy=FakePolicy([0.0] * 4), descent_decel_mps2=None,
                                image_fn=lambda: np.full((72, 128), 10.0), control_dt=0.1)
    assert old.max_descent_mps(1.0) == float("inf") and old.max_descent_mps(0.5) == 0.0


def test_controller_new_goal_resets_episode():
    pol = FakePolicy([0.0, 0.0, dp.GRAVITY, 0.0])
    ctl = dp.DepthnavController(policy=pol, image_fn=lambda: np.full((72, 128), 10.0))
    ctl(_agent(goal=(10, 0, 2)), _obs())
    n1 = pol.resets
    ctl(_agent(goal=(10, 0, 2)), _obs())
    assert pol.resets == n1                      # same goal: same episode
    ctl(_agent(goal=(0, 10, 2)), _obs())
    assert pol.resets > n1                       # new goal: new episode
    assert ctl._psi0 == pytest.approx(math.pi / 2)


def test_controller_reads_depth_frames(monkeypatch):
    class Frame:
        depth = np.full((480, 848), 3000, np.uint16)
        scale_m = 0.001
        fx = fy = 424 / math.tan(math.radians(43.5))
        ppx, ppy = 424.0, 240.0
        stamp = 100.0
    now = [100.2]
    pol = FakePolicy([0.0, 0.0, dp.GRAVITY, 0.0])
    ctl = dp.DepthnavController(policy=pol, frame_source=lambda: Frame, clock=lambda: now[0])
    ctl(_agent(), _obs())
    assert np.median(pol.calls[-1][0]) == pytest.approx(3.0, abs=1e-3)
    now[0] = 101.0                                             # stale -> hover, no policy call
    n = len(pol.calls)
    assert np.all(ctl(_agent(), _obs()) == 0.0) and len(pol.calls) == n


# --------------------------------------------------------------------------- config
def test_build_controller_selection():
    from l5_core import reactive_goto_controller
    c = dp.build_controller(None)
    assert c.__qualname__ == reactive_goto_controller().__qualname__
    assert dp.build_controller({"type": "potential_field"}).__qualname__ == c.__qualname__
    with pytest.raises(ValueError):
        dp.build_controller({"type": "nope"})
    with pytest.raises(FileNotFoundError):
        dp.build_controller({"type": "depthnav", "onnx": "/nonexistent/x.onnx"},
                            frame_source=lambda: None)


def test_fallback_config_controller():
    import autonomy_fallback as af
    assert af.FallbackConfig.from_dict({}).controller is None
    assert af.FallbackConfig.from_dict({"controller": {"type": "potential_field"}}).controller is None
    cfg = af.FallbackConfig.from_dict({"controller": {"type": "depthnav", "onnx": "models/x.onnx"}},
                                      base_dir="/opt/d")
    assert cfg.controller == {"type": "depthnav", "onnx": "/opt/d/models/x.onnx"}
    with pytest.raises(ValueError):
        af.FallbackConfig.from_dict({"controller": {"type": "rl"}})


def test_runtime_takes_a_controller():
    from onboard_l5 import OnboardL5Runtime, Pose

    class T:
        def pose(self):
            return Pose(np.array([0, 0, 2.0]), 0.0, np.zeros(3))

    class S:
        def scan(self):
            return np.full(45, 10.0, np.float32)

    class P:
        def peers(self):
            return []

    class A:
        def send(self, action, vclass, dt):
            self.last = action

    seen = []

    def ctl(agent, obs):
        seen.append(obs.goal_dist)
        return np.array([0.5, 0, 0, 0], np.float32)

    rt = OnboardL5Runtime("a", "quadcopter", [5, 0, 2], T(), S(), P(), A(), use_smart=False,
                          controller=ctl)
    out = rt.step(0.1)
    assert seen == [pytest.approx(5.0)] and out[0] == pytest.approx(0.5)


def _descending_runtime(controller):
    """A runtime at 1.5 m, sinking at 0.5 m/s toward a goal 5 m ahead, smart layer on."""
    from onboard_l5 import OnboardL5Runtime, Pose

    class T:
        def pose(self):
            return Pose(np.array([0, 0, 1.5]), 0.0, np.array([0.5, 0.0, -0.5]))

    class S:
        def scan(self):
            return np.full(45, 10.0, np.float32)

    class P:
        def peers(self):
            return []

    class A:
        def send(self, action, vclass, dt):
            self.last = action

    return OnboardL5Runtime("a", "quadcopter", [8, 0, 1.0], T(), S(), P(), A(),
                            use_smart=True, controller=controller)


def test_low_alt_climb_guard_is_off_for_depthnav_only():
    duck = np.array([0.5, 0.0, -0.5, 0.0], np.float32)     # fly low on purpose

    def pf_like(agent, obs):                               # no owns_altitude_floor
        return duck.copy()

    class DnLike:
        owns_altitude_floor = True

        def __call__(self, agent, obs):
            return duck.copy()

    rt = _descending_runtime(pf_like)
    assert rt.smart_low_alt_guard is True
    assert rt.step(0.1)[2] > 0.0                           # guard climbs: unchanged behaviour

    rt = _descending_runtime(DnLike())
    assert rt.smart_low_alt_guard is False
    assert rt.step(0.1)[2] == pytest.approx(-0.5)          # depthnav's descent passes through

    assert dp.DepthnavController.owns_altitude_floor is True
    from l5_core import reactive_goto_controller
    assert not getattr(reactive_goto_controller(), "owns_altitude_floor", False)
    assert _descending_runtime(None).smart_low_alt_guard is True   # default controller


def test_smart_layer_gate_only_removes_the_low_alt_climb():
    from l5_smart import AgentSnapshot, RuleBasedSmart, WorldState

    def kinds(guard, pos, vel, conf=1.0):
        a = AgentSnapshot(id="a", pos=pos, vel=vel, goal=[30.0, 0.0, 1.0], alive=True,
                          sensor_ok=True, confidence=conf, vclass="quadcopter",
                          low_alt_guard=guard)
        smart = RuleBasedSmart()
        ws = WorldState(t=0.0, agents=[a], targets=[], interventions=0,
                        comms_delivery_rate=1.0, active_injects=[])
        return [(d.kind, d.value) for d in smart.tick(ws)]

    low_sinking = ([0.0, 0.0, 1.5], [1.0, 0.0, -0.5])
    assert ("climb", 4.0) in kinds(True, *low_sinking)
    assert all(k != "climb" for k, _ in kinds(False, *low_sinking))
    # everything else is the same with the gate off
    assert kinds(False, *low_sinking, conf=0.3) == kinds(True, *low_sinking, conf=0.3)
    high = ([0.0, 0.0, 5.0], [1.0, 0.0, -0.5])
    assert kinds(False, *high) == kinds(True, *high)


# --------------------------------------------------------------------------- real policy
@pytest.mark.skipif(not ONNX.exists(), reason="depthnav ONNX not placed in drone/models")
def test_real_policy_flies_toward_open_goal():
    pytest.importorskip("onnxruntime")
    ctl = dp.DepthnavController(onnx_path=ONNX, image_fn=lambda: np.full((72, 128), 10.0),
                                control_dt=0.1)
    ag = _agent(goal=(8, 0, 2))
    pos = np.array([0.0, 0.0, 2.0])
    for _ in range(40):
        ag.pos = pos.astype(np.float32)
        a = ctl(ag, _obs())
        c, s = math.cos(ag.yaw), math.sin(ag.yaw)
        v = np.array([c * a[0] - s * a[1], s * a[0] + c * a[1], a[2]])
        ag.vel = v.astype(np.float32)
        pos = pos + v * 0.1
        ag.yaw += float(a[3]) * 0.1
    assert pos[0] > 4.0 and abs(pos[2] - 2.0) < 1.0


def test_align_first_hovers_and_turns_before_the_policy_runs():
    pol = FakePolicy([0.0, 0.0, dp.GRAVITY, 0.0])
    ctl = dp.DepthnavController(policy=pol, image_fn=lambda: np.full((72, 128), 10.0))
    ag = _agent(yaw=math.pi, goal=(10, 0, 2))            # facing away from the goal
    a = ctl(ag, _obs())
    assert np.allclose(a[:3], 0) and abs(a[3]) == pytest.approx(1.5) and not pol.calls
    ag.yaw = 0.2                                         # inside 0.35 rad: fly
    ctl(ag, _obs())
    assert len(pol.calls) == 5
    off = dp.DepthnavController(policy=FakePolicy([0, 0, dp.GRAVITY, 0]), align_first_rad=None,
                                image_fn=lambda: np.full((72, 128), 10.0))
    off(_agent(yaw=math.pi), _obs())
    assert len(off.policy.calls) == 5
