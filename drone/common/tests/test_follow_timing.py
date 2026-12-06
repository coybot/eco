"""Following behind a slow detector, and following the RIGHT one: capture-time dating, dated
seeds, verified re-locks, commands sized to how long they stand, ground-plane placement.

Each of these was a failure measured in the sub-250 follow bench (the SDK's own follow on
Godot, with the real YOLOv8n / YOLO-World / Qwen3-VL-2B models paced to each board):

1. A seed handed over seconds late (a 3.3 s Pi detection, or a VLM that took 3 s to
   confirm the target) was matched to whatever stood nearest the old spot: a bystander.
2. A blocking detect() held the last yaw-rate command for 3.3 s and the drone spun.
3. A sighting dated by its arrival rather than its capture put the target where it was,
   now, and halved the velocity estimate.
4. After a coast, the dead-reckoned prediction ran into a look-alike inside the gate and
   the lock moved to it with nobody checking.
5. Range from box height (level camera assumed) was ~2 m off from a pitched camera; the
   box's foot on the ground was within 0.1 m.
"""

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from backends import Detection, HardwareBackend, world_from_ground_pixel, world_from_range_bearing  # noqa: E402
from follow import (  # noqa: E402
    FollowExecutor, TargetObservation, TargetTracker, TrackerParams,
)
from vehicle_class import get_class  # noqa: E402

T0 = 1000.0
QUAD = get_class("quadcopter")


def _obs(x, y, seen_at=None, label="person", confidence=0.9, bbox=None):
    return TargetObservation(label=label, confidence=confidence, world_xy=(x, y),
                             seen_at=seen_at, bbox=bbox)


# --------------------------------------------------------------- dated seed
def test_dated_seed_with_velocity_beats_a_bystander_near_the_old_spot():
    # Seen at (3, 0) running +x at 3 m/s; one second later he is at (6, 0) and a bystander
    # stands 1 m from where he was.
    seen = [_obs(3.5, 1.0), _obs(6.0, 0.0)]

    legacy = TargetTracker(TrackerParams.for_vehicle(QUAD))
    legacy.lock("person", seed=(3.0, 0.0))
    legacy.update(seen, now=T0 + 1.0)
    assert legacy.track.position == (3.5, 1.0), "legacy pick: nearest the stale seed"

    dated = TargetTracker(TrackerParams.for_vehicle(QUAD))
    dated.lock("person", seed=(3.0, 0.0), seed_seen_at=T0, seed_velocity=(3.0, 0.0))
    assert dated.state == "tracking" and dated.track.last_seen_at == T0
    dated.update(seen, now=T0 + 1.0)
    assert abs(dated.track.position[0] - 6.0) < 1.0 and abs(dated.track.position[1]) < 0.5


def test_lock_without_seed_time_is_unchanged():
    tracker = TargetTracker()
    tracker.lock("person", seed=(3.0, 0.0))
    assert tracker.track is None and tracker.state == "acquiring"


# --------------------------------------------------------------- capture-time dating
def test_sightings_are_dated_by_capture_not_arrival():
    params = TrackerParams(association_radius=3.0, position_alpha=1.0, velocity_alpha=1.0,
                           max_speed=10.0)
    tracker = TargetTracker(params)
    tracker.lock("person")
    tracker.update([_obs(0.0, 0.0, seen_at=T0)], now=T0 + 3.3)
    # Captured 1 s after the first, delivered 3.3 s after its own capture.
    tracker.update([_obs(1.0, 0.0, seen_at=T0 + 1.0)], now=T0 + 4.3)
    assert tracker.track.last_seen_at == T0 + 1.0
    assert abs(tracker.track.velocity[0] - 1.0) < 1e-6, "1 m in 1 s, not 1 m in 3.3 s"


def test_a_capture_time_never_runs_backwards():
    tracker = TargetTracker(TrackerParams(position_alpha=1.0, velocity_alpha=1.0))
    tracker.lock("person")
    tracker.update([_obs(0.0, 0.0, seen_at=T0 + 2.0)], now=T0 + 2.0)
    tracker.update([_obs(0.2, 0.0, seen_at=T0 + 1.0)], now=T0 + 3.0)   # out of order
    assert tracker.track.last_seen_at >= T0 + 2.0


def test_coasting_and_loss_run_on_the_real_clock():
    tracker = TargetTracker(TrackerParams(lose_after=10.0))
    tracker.lock("person")
    tracker.update([_obs(0.0, 0.0, seen_at=T0)], now=T0)
    tracker.update([], now=T0 + 11.0)
    assert tracker.state == "lost"


# --------------------------------------------------------------- verified re-locks
def test_after_a_coast_even_a_gated_candidate_must_pass_verify():
    asked = []

    def reject(obs):
        asked.append(obs)
        return None

    tracker = TargetTracker(TrackerParams.for_vehicle(QUAD), verify=reject)
    tracker.lock("person")
    tracker.update([_obs(3.0, 0.0)], now=T0)
    tracker.update([_obs(3.2, 0.0)], now=T0 + 3.0)      # inside the 3 m gate, after a 3 s coast
    assert len(asked) == 1
    assert tracker.rejected_reacquisitions == 1
    assert tracker.state == "coasting" and tracker.track.position == (3.0, 0.0)


def test_fresh_gated_sightings_do_not_call_verify():
    calls = []
    tracker = TargetTracker(TrackerParams.for_vehicle(QUAD),
                            verify=lambda o: calls.append(o) or o)
    tracker.lock("person")
    tracker.update([_obs(3.0, 0.0)], now=T0)
    tracker.update([_obs(3.3, 0.0)], now=T0 + 0.25)
    assert calls == [] and tracker.state == "tracking"


def test_verify_may_hand_back_a_fresher_sighting_and_keeps_the_lock_id():
    def carried_forward(obs):
        # The check took 1.5 s; the caller carried the confirmed box forward to its newest frame.
        return _obs(obs.world_xy[0] + 4.0, obs.world_xy[1], seen_at=T0 + 4.5)

    tracker = TargetTracker(TrackerParams.for_vehicle(QUAD), verify=carried_forward)
    tracker.lock("person")
    tracker.update([_obs(3.0, 0.0)], now=T0)
    lock_id = tracker.track.id
    tracker.update([_obs(10.0, 0.0, seen_at=T0 + 3.0)], now=T0 + 3.0)
    assert tracker.verified_reacquisitions == 1 and tracker.unverified_reacquisitions == 0
    assert tracker.track.id == lock_id
    assert tracker.track.position == (14.0, 0.0) and tracker.track.last_seen_at == T0 + 4.5


# --------------------------------------------------------------- hold-sized commands
class _SlowDetectBackend:
    """detect() takes `delay` seconds of a fake clock, like a Pi running YOLOv8n."""

    def __init__(self, delay, target, pose=(0.0, 0.0, 8.0, 0.0)):
        self.t, self.delay, self.target, self.pose = T0, delay, target, pose
        self.drives = []

    def clock(self):
        return self.t

    def get_pose(self):
        return self.pose

    def detect(self):
        captured = self.t
        self.t += self.delay
        return [Detection(label="person", score=0.9, world_xyz=(*self.target, 0.0),
                          captured_at=captured)]

    def drive(self, airspeed, yaw_rate, climb=0.0):
        self.drives.append((airspeed, yaw_rate))

    def log_event(self, kind, data):
        pass


def _last_command(delay, target):
    be = _SlowDetectBackend(delay, target)
    ex = FollowExecutor(be, QUAD, "person", seed=target, seed_seen_at=T0, clock=be.clock)
    ex.step()
    return be.drives[-1], ex


def test_a_command_held_for_a_slow_detect_does_not_turn_past_the_target():
    target = (6.0, 6.0)                         # 45 deg off the nose, 8.5 m away
    (speed, yaw_rate), ex = _last_command(3.3, target)
    assert ex.hold_s >= 3.3 - 1e-9
    assert abs(yaw_rate) * 3.3 <= math.radians(45) + 1e-6, "held 3.3 s it would overshoot"


def test_a_command_held_for_a_slow_detect_does_not_fly_through_the_standoff():
    target = (12.0, 0.0)
    (speed, _), ex = _last_command(3.3, target)
    range_error = ex.last_output.range_error
    assert speed * 3.3 <= range_error + 1e-6


def test_a_fast_loop_commands_exactly_as_before():
    target = (6.0, 6.0)
    (speed_fast, yaw_fast), _ = _last_command(0.0, target)
    assert abs(yaw_fast) == min(2.0 * math.radians(45), QUAD.max_yaw_rate_radps) or \
        abs(abs(yaw_fast) - min(2.0 * math.radians(45), QUAD.max_yaw_rate_radps)) < 1e-6


# --------------------------------------------------------------- ground-plane placement
def test_ground_pixel_centre_ray_lands_at_the_depression_range():
    # 45 deg down from 10 m: the image centre meets the ground 10 m ahead.
    p = world_from_ground_pixel((0.0, 0.0, 10.0, 0.0), 320, 240, 640, 480, 90.0, -45.0)
    assert abs(p[0] - 10.0) < 1e-6 and abs(p[1]) < 1e-6
    # The bottom row, 45 deg further down, is straight below.
    p = world_from_ground_pixel((0.0, 0.0, 10.0, 0.0), 320, 480, 640, 480, 90.0, -45.0)
    assert abs(p[0]) < 1e-6
    # Yawed to face north, the same pixel is 10 m north.
    p = world_from_ground_pixel((0.0, 0.0, 10.0, math.pi / 2), 320, 240, 640, 480, 90.0, -45.0)
    assert abs(p[0]) < 1e-6 and abs(p[1] - 10.0) < 1e-6


def test_ground_pixel_left_of_centre_is_to_the_left():
    p = world_from_ground_pixel((0.0, 0.0, 10.0, 0.0), 100, 240, 640, 480, 90.0, -45.0)
    assert p[1] > 0.0


def test_ground_pixel_rejects_the_horizon_and_beyond_range():
    pose = (0.0, 0.0, 8.0, 0.0)
    assert world_from_ground_pixel(pose, 320, 0, 640, 480, 70.0, -35.0) is None
    assert world_from_ground_pixel(pose, 320, 60, 640, 480, 70.0, -35.0, max_range_m=40.0) is None
    assert world_from_ground_pixel(pose, 320, 60, 640, 480, 70.0, -35.0) is not None


# --------------------------------------------------------------- HardwareBackend
class _PDet:
    def __init__(self, bbox):
        self.label, self.confidence, self.bbox = "person", 0.8, bbox
        self.distance_m, self.direction_deg = 12.0, -10.0


class _Perception:
    def __init__(self, frame):
        self.frame = frame

    def get_current_frame(self):
        return self.frame

    def detect(self, frame):
        return [_PDet((300, 200, 340, 300))]


class _Nav:
    use_ros = True

    def get_pose(self):
        return (5.0, 2.0, 8.0, 0.3)


class _Frame:
    shape = (480, 640, 3)


def test_hardware_backend_without_camera_geometry_is_unchanged():
    be = HardwareBackend(perception=_Perception(_Frame()), nav=_Nav())
    d = be.detect()[0]
    assert d.world_xyz == world_from_range_bearing(_Nav().get_pose(), 12.0, math.radians(10.0))
    assert d.captured_at is not None and be.last_frame is not None


def test_hardware_backend_with_camera_geometry_places_the_box_foot():
    be = HardwareBackend(perception=_Perception(_Frame()), nav=_Nav(),
                         camera_pitch_deg=-35.0, camera_vfov_deg=70.0, camera_mount=(0.17, -0.01))
    d = be.detect()[0]
    assert d.world_xyz == world_from_ground_pixel(_Nav().get_pose(), 320.0, 300, 640, 480,
                                                  70.0, -35.0, 0.17, -0.01, 40.0)


# --------------------------------------------------------------- reasoning_loop wiring
def test_follow_verifier_only_for_attributed_targets():
    import numpy as np
    from reasoning_loop import MissionLoop, _crop_for_check

    class _VLM:
        def __init__(self, reply):
            self.reply = reply

        def is_available(self):
            return True

        def ask(self, image, question, max_tokens=200):
            assert image.shape[0] > 0 and "red jacket" in question
            return self.reply

    class _Be:
        def __init__(self):
            self.last_frame = np.zeros((480, 640, 3), dtype=np.uint8)

        def log_event(self, kind, data):
            pass

    class _Loop:
        def __init__(self, reply):
            self._vlm_obj = _VLM(reply)

        def _get_vlm(self):
            return self._vlm_obj

    make = MissionLoop._follow_verifier
    assert make(_Loop("yes"), "person", "person", _Be()) is None, "nothing a VLM could add"
    assert make(_Loop("yes"), "person in a red jacket", "person", object()) is None, "no frame kept"

    obs = _obs(3.0, 0.0, bbox=(300, 200, 330, 260))
    assert make(_Loop("Yes."), "person in a red jacket", "person", _Be())(obs) is obs
    assert make(_Loop("no"), "person in a red jacket", "person", _Be())(obs) is None
    assert _crop_for_check(None, (0, 0, 1, 1)) is None
