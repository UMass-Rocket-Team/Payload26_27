"""B's paths use A's actual Jazzy adapter, separately per segment."""

from dataclasses import replace
import math

import pytest
from nav_msgs.msg import Path
from rclpy.serialization import deserialize_message, serialize_message

from rover_navigation.reference import ReferenceError, wrap
from rover_navigation.reference_ros import stamp_ns, to_ros_path
from rover_navigation.route import bind_route, generate_route


@pytest.mark.parametrize('direction', [-1, 1])
def test_segment_paths_serialize_with_tangent_yaw_and_distinct_corner_headings(route_config, make_session, direction):
    p = replace(route_config.parameters, lateral_direction=direction)
    route = generate_route('serialization', p, route_config.limits)
    session, ref, clocks = make_session(4.0, -2.0, 0.7)
    bound = bind_route(session, route, **clocks)
    messages = [deserialize_message(serialize_message(to_ros_path(session, s.path, **clocks)), Path)
                for s in bound.segments]
    assert [len(m.poses) for m in messages] == [49, 17, 49, 17, 49]
    for message, segment in zip(messages, bound.segments):
        assert message.header.frame_id == 'odom'
        assert stamp_ns(message.header.stamp) == ref.stamp_ns
        for pose, expected in zip(message.poses, segment.path.odom_points):
            assert pose.header == message.header
            assert pose.pose.position.x == expected.x
            assert pose.pose.position.y == expected.y
            q = pose.pose.orientation
            assert math.hypot(q.x, q.y, q.z, q.w) == pytest.approx(1, abs=1e-15)
            assert abs(wrap(2*math.atan2(q.z, q.w) - expected.yaw)) < 1e-12
    for before, after in zip(messages, messages[1:]):
        end, start = before.poses[-1].pose, after.poses[0].pose
        assert end.position == start.position
        before_yaw = 2*math.atan2(end.orientation.z, end.orientation.w)
        after_yaw = 2*math.atan2(start.orientation.z, start.orientation.w)
        assert abs(wrap(after_yaw - before_yaw)) == pytest.approx(math.pi/2)
    assert route.translation_length_m == 8.8


def test_old_route_segments_cannot_export_after_epoch_invalidation(route_config, make_session):
    session, _, clocks = make_session(0, 0, 0)
    bound = bind_route(session, generate_route('old-epoch', route_config.parameters, route_config.limits), **clocks)
    session.invalidate('localization reset')
    for segment in bound.segments:
        with pytest.raises(ReferenceError):
            to_ros_path(session, segment.path, **clocks)
