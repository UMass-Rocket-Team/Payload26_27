"""Deterministic Component A evidence/geometry fixtures; no ROS imports."""

from dataclasses import FrozenInstanceError, replace
import math
from pathlib import Path
import random

import pytest
import yaml

from rover_navigation.reference import (
    Evidence, Pose2, ReferenceConfig, ReferenceError, ReferenceSession, RigidPose,
    planar_pose,
)


CONFIG = Path(__file__).resolve().parents[2] / 'config/navigation/reference.yaml'
NS = 1_000_000_000
BASE = 10 * NS


@pytest.fixture
def config():
    return ReferenceConfig(**yaml.safe_load(CONFIG.read_text()))


def rigid(x=2.0, y=-3.0, yaw=0.0):
    return RigidPose((x, y, 0.0), (0.0, 0.0, math.sin(yaw/2), math.cos(yaw/2)))


def evidence(t=BASE, pose=None, **changes):
    pose = pose or rigid()
    result = Evidence(t, t, 'localization-1', 'odom', 'base_link', pose,
                      (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), t, 'odom', 'base_link', pose)
    return replace(result, **changes)


def clocks(t=BASE):
    return dict(ros_ns=t, monotonic_ns=t)


def settled(config, pose=None):
    session = ReferenceSession(config)
    for dt in (0, 100_000_000, 200_000_000):
        session.observe(evidence(BASE + dt, pose), **clocks(BASE + dt))
    return session, BASE + 200_000_000


def started(config, pose=None):
    session, t = settled(config, pose)
    reference = session.start('mission-1', **clocks(t))
    return session, reference, t


def test_no_auto_start_or_start_without_data(config):
    session = ReferenceSession(config)
    with pytest.raises(ReferenceError, match='no valid'):
        session.start('mission-1', **clocks())
    session.observe(evidence(), **clocks())
    with pytest.raises(ReferenceError, match='explicit new start'):
        session.current(**clocks())
    with pytest.raises(ReferenceError, match='dwell'):
        session.start('mission-1', **clocks())


@pytest.mark.parametrize('yaw', [0, math.pi/2, -math.pi/2, math.pi, 3.12, -3.12])
def test_exact_transform_left_and_heading_wrap(config, yaw):
    session, ref, t = started(config, rigid(4.0, -2.0, yaw))
    point = ref.to_odom(Pose2(1, 2, 0.2))
    assert point.x == pytest.approx(4 + math.cos(yaw) - 2*math.sin(yaw), abs=1e-12)
    assert point.y == pytest.approx(-2 + math.sin(yaw) + 2*math.cos(yaw), abs=1e-12)
    assert -math.pi <= point.yaw < math.pi
    assert math.sin(point.yaw) == pytest.approx(math.sin(yaw + 0.2), abs=1e-12)
    left = ref.to_odom(Pose2(0, 1, 0))
    assert left.x - ref.origin.x == pytest.approx(-math.sin(yaw), abs=1e-12)
    assert left.y - ref.origin.y == pytest.approx(math.cos(yaw), abs=1e-12)
    assert session.current(**clocks(t)) is ref


def test_seeded_roundtrip_and_no_second_transform(config):
    rng = random.Random(221226)
    max_error = 0.0
    for _ in range(200):
        session, ref, t = started(config, rigid(rng.uniform(-20, 20), rng.uniform(-20, 20),
                                               rng.uniform(-math.pi, math.pi)))
        mission = Pose2(rng.uniform(-10, 10), rng.uniform(-10, 10), rng.uniform(-math.pi, math.pi))
        path = session.bind_path([mission], **clocks(t))
        assert path.mission_points == (mission,)
        assert path.odom_points == (ref.to_odom(mission),)
        back = ref.to_mission(path.odom_points[0])
        max_error = max(max_error, math.hypot(back.x - mission.x, back.y - mission.y))
        assert math.sin(back.yaw) == pytest.approx(math.sin(mission.yaw), abs=1e-12)
    assert max_error < 1e-12


def test_horizontal_forward_projection_with_roll_and_pitch(config):
    # Intrinsic roll=0.3, pitch=0.4, yaw=0.7; tilted poses are projected, not flattened first.
    r, p, y = 0.3/2, 0.4/2, 0.7/2
    q = (math.sin(r)*math.cos(p)*math.cos(y)-math.cos(r)*math.sin(p)*math.sin(y),
         math.cos(r)*math.sin(p)*math.cos(y)+math.sin(r)*math.cos(p)*math.sin(y),
         math.cos(r)*math.cos(p)*math.sin(y)-math.sin(r)*math.sin(p)*math.cos(y),
         math.cos(r)*math.cos(p)*math.cos(y)+math.sin(r)*math.sin(p)*math.sin(y))
    pose = planar_pose(RigidPose((1, 2, 3), q), config)
    assert pose == Pose2(1, 2, pose.yaw)
    assert pose.yaw == pytest.approx(0.7, abs=1e-12)


def test_duplicate_start_and_pause_resume_keep_origin(config):
    session, ref, t = started(config)
    path = session.bind_path([Pose2(0, 0, 0), Pose2(1, 0, 0)], **clocks(t))
    for name in ('mission-1', 'different-mission'):
        with pytest.raises(ReferenceError, match='duplicate start'):
            session.start(name, **clocks(t))
    session.pause(**clocks(t))
    assert session.paused
    t += 100_000_000
    session.observe(evidence(t, rigid(6, 7, 1)), **clocks(t))
    assert session.resume(**clocks(t)) is ref
    assert not session.paused
    session.validate_path(path, **clocks(t))
    assert ref.origin == Pose2(2, -3, 0)
    with pytest.raises(FrozenInstanceError):
        ref.origin = Pose2(0, 0, 0)
    with pytest.raises(FrozenInstanceError):
        path.odom_points = ()


@pytest.mark.parametrize('changes,reason', [
    ({'frame': 'map'}, 'frame'),
    ({'child_frame': ''}, 'frame'),
    ({'tf_frame': 'world'}, 'frame'),
    ({'tf_child_frame': 'imu_link'}, 'frame'),
    ({'tf_stamp_ns': BASE - 1}, 'stamp'),
    ({'stamp_ns': 0}, 'positive'),
    ({'receipt_ns': 0}, 'positive'),
    ({'localization_epoch': ''}, 'epoch'),
    ({'linear': (float('nan'), 0, 0)}, 'nonfinite'),
    ({'angular': (0, float('inf'), 0)}, 'nonfinite'),
    ({'linear': (0, 0)}, 'dimensions'),
    ({'pose': RigidPose((float('inf'), 0, 0), (0, 0, 0, 1))}, 'nonfinite'),
    ({'pose': RigidPose((0, 0, 0), (0, 0, 0, 0))}, 'normalized'),
    ({'pose': RigidPose((0, 0, 0), (0, 0, 0, 2))}, 'normalized'),
    ({'tf_pose': rigid(2.00001)}, 'position mismatch'),
    ({'tf_pose': rigid(yaw=0.001)}, 'orientation mismatch'),
])
def test_invalid_evidence_rejected(config, changes, reason):
    session = ReferenceSession(config)
    with pytest.raises(ReferenceError, match=reason):
        session.observe(evidence(**changes), **clocks())
    with pytest.raises(ReferenceError):
        session.start('mission-1', **clocks())


def test_near_vertical_forward_projection_rejected(config):
    pose = RigidPose((0, 0, 0), (0, math.sqrt(0.5), 0, math.sqrt(0.5)))
    session = ReferenceSession(config)
    with pytest.raises(ReferenceError, match='horizontal projection'):
        session.observe(evidence(pose=pose), **clocks())


def test_quaternion_sign_equivalent_tf(config):
    pose = rigid(yaw=0.8)
    session = ReferenceSession(config)
    session.observe(evidence(pose=pose, tf_pose=replace(pose, orientation=tuple(-q for q in pose.orientation))),
                    **clocks())


@pytest.mark.parametrize('axis,velocity', [('linear', (0.011, 0, 0)),
                                         ('linear', (0, 0, 0.011)),
                                         ('angular', (0, 0, 0.031)),
                                         ('angular', (0.031, 0, 0))])
def test_stationary_requires_all_velocity_components(config, axis, velocity):
    session, t = settled(config)
    t += 1
    session.observe(evidence(t, **{axis: velocity}), **clocks(t))
    with pytest.raises(ReferenceError, match='dwell'):
        session.start('mission-1', **clocks(t))
    for dt in (100_000_000, 200_000_000, 300_000_000):
        session.observe(evidence(t + dt), **clocks(t + dt))
    session.start('mission-1', **clocks(t + 300_000_000))


def test_waiting_does_not_accumulate_stationary_dwell(config):
    session = ReferenceSession(config)
    session.observe(evidence(), **clocks())
    with pytest.raises(ReferenceError, match='dwell'):
        session.start('mission-1', **clocks(BASE + 200_000_000))


def test_replay_advancing_stamps_without_receipt_dwell_cannot_start(config):
    session = ReferenceSession(config)
    for dt in (0, 100_000_000, 200_000_000):
        session.observe(evidence(BASE + dt, receipt_ns=BASE + dt//100),
                        ros_ns=BASE + dt, monotonic_ns=BASE + dt//100)
    with pytest.raises(ReferenceError, match='dwell'):
        session.start('mission-1', ros_ns=BASE + 200_000_000, monotonic_ns=BASE + 2_000_000)


@pytest.mark.parametrize('delta', [-1, 300_000_001])
def test_stale_future_pose_and_receipt(config, delta):
    for clock in ('ros_ns', 'monotonic_ns'):
        session = ReferenceSession(config)
        times = clocks()
        times[clock] += delta
        with pytest.raises(ReferenceError, match='stale or future'):
            session.observe(evidence(), **times)


@pytest.mark.parametrize('kind', ['clock', 'monotonic', 'stamp', 'receipt', 'duplicate', 'epoch', 'invalid', 'gap'])
def test_epoch_invalidation_never_silently_recenters(config, kind):
    session, ref, t = started(config)
    old_path = session.bind_path([Pose2(0, 0, 0)], **clocks(t))
    now = t + 100_000_000
    sample = evidence(now)
    times = clocks(now)
    if kind == 'clock':
        times['ros_ns'] = t - 1
        sample = evidence(t - 1, receipt_ns=now)
    elif kind == 'monotonic':
        times['monotonic_ns'] = t - 1
        sample = evidence(now, receipt_ns=t - 1)
    elif kind == 'stamp':
        sample = evidence(t - 1, receipt_ns=now)
    elif kind == 'receipt':
        sample = evidence(now, receipt_ns=t - 1)
    elif kind == 'duplicate':
        sample = evidence(t, receipt_ns=now)
    elif kind == 'epoch':
        sample = evidence(now, localization_epoch='localization-2')
    elif kind == 'invalid':
        sample = evidence(now, child_frame='bad')
    elif kind == 'gap':
        now = t + 300_000_001
        sample, times = evidence(now), clocks(now)
    with pytest.raises(ReferenceError):
        session.observe(sample, **times)
    assert session.invalid_reason
    # Acquire a clean new generation; availability alone cannot restore the origin.
    new_base = max(now, t) + 100_000_000
    epoch = 'localization-2' if kind == 'epoch' else 'localization-1'
    for dt in (0, 100_000_000, 200_000_000):
        current = new_base + dt
        session.observe(evidence(current, rigid(9, 8, 0.5), localization_epoch=epoch), **clocks(current))
    with pytest.raises(ReferenceError, match='explicit new start'):
        session.current(**clocks(current))
    new = session.start('mission-2', **clocks(current))
    assert new.epoch != ref.epoch
    assert new.origin == Pose2(9, 8, 0.5)
    with pytest.raises(ReferenceError, match='different reference epoch'):
        session.validate_path(old_path, **clocks(current))


def test_explicit_reset_notification_with_increasing_stamps(config):
    session, _, t = started(config)
    session.pause(**clocks(t))
    session.invalidate('upstream odometry reset notification')
    for dt in (100_000_000, 200_000_000, 300_000_000):
        session.observe(evidence(t + dt), **clocks(t + dt))
    with pytest.raises(ReferenceError, match='explicit new start'):
        session.resume(**clocks(t + 300_000_000))
    session.start('mission-2', **clocks(t + 300_000_000))


def test_paused_clock_and_missing_stream_expire_reference(config):
    session, _, t = started(config)
    with pytest.raises(ReferenceError, match='monotonic receipt'):
        session.current(ros_ns=t, monotonic_ns=t + 300_000_001)
    assert 'receipt' in session.invalid_reason
    with pytest.raises(ReferenceError):
        session.resume(ros_ns=t, monotonic_ns=t + 300_000_001)


@pytest.mark.parametrize('field,value', [('max_pose_age_s', 0), ('max_receipt_age_s', float('nan')),
                                       ('stationary_linear_mps', -1), ('stationary_dwell_s', True),
                                       ('odom_frame', ''), ('body_frame', 'odom'),
                                       ('body_frame', '/base_link'), ('min_heading_projection', 1),
                                       ('quaternion_norm_tolerance', 1)])
def test_invalid_config(config, field, value):
    with pytest.raises(ReferenceError):
        replace(config, **{field: value})


@pytest.mark.parametrize('values', [(float('nan'), 0, 0), (0, float('inf'), 0), (0, 0, float('-inf'))])
def test_nonfinite_path_pose(values):
    with pytest.raises(ReferenceError):
        Pose2(*values)


def test_empty_path_and_invalid_mission_id(config):
    session, t = settled(config)
    with pytest.raises(ReferenceError, match='mission ID'):
        session.start('', **clocks(t))
    session.start('mission-1', **clocks(t))
    with pytest.raises(ReferenceError, match='path requires'):
        session.bind_path([], **clocks(t))
