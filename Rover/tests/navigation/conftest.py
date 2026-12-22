"""Shared non-actuating Component B fixtures; configuration stays in YAML."""

import math
from pathlib import Path

import pytest
import yaml

from rover_navigation.reference import Evidence, ReferenceConfig, ReferenceSession, RigidPose
from rover_navigation.route_config import load_route_config


ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture
def route_config():
    return load_route_config(ROOT / 'config/navigation/lawnmower_fixture.yaml')


@pytest.fixture
def make_session():
    config = ReferenceConfig(**yaml.safe_load((ROOT / 'config/navigation/reference.yaml').read_text()))

    def make(x, y, yaw):
        session = ReferenceSession(config)
        pose = RigidPose((x, y, 0.0), (0.0, 0.0, math.sin(yaw/2), math.cos(yaw/2)))
        for t in (20_000_000_000, 20_100_000_000, 20_200_000_000):
            sample = Evidence(t, t, 'route-test-localization', 'odom', 'base_link', pose,
                              (0., 0., 0.), (0., 0., 0.), t, 'odom', 'base_link', pose)
            session.observe(sample, ros_ns=t, monotonic_ns=t)
        reference = session.start('route-test-mission', ros_ns=t, monotonic_ns=t)
        return session, reference, dict(ros_ns=t, monotonic_ns=t)

    return make
