"""Internal FollowPath/Spin action adapter; never publishes drivetrain commands."""

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TwistStamped
from nav2_msgs.action import FollowPath, Spin
from rclpy.action import ActionClient

from .reference_ros import to_ros_path


class SegmentActionClient:
    def __init__(self, node, tracker, namespace):
        # C is deliberately isolated. D must review/remap command authority.
        if namespace != '/navigation_c_fixture':
            raise ValueError('Component C action adapter requires its isolated fixture namespace')
        self.node, self.tracker = node, tracker
        self.follow = ActionClient(node, FollowPath, namespace + '/follow_path')
        self.spin = ActionClient(node, Spin, namespace + '/spin')
        self.stop_publisher = node.create_publisher(TwistStamped, namespace + '/stop_requests', 1)
        self.handles, self.pending, self.cancel_pending = {}, set(), set()
        self.results, self.feedback, self.cancellations = [], [], []

    def dispatch(self, request, *, ros_ns, monotonic_ns):
        if request.kind == 'stop':
            message = TwistStamped()
            message.header.frame_id = self.tracker.session.config.body_frame
            message.header.stamp.sec, message.header.stamp.nanosec = divmod(ros_ns, 1_000_000_000)
            self.stop_publisher.publish(message)
            return
        if request.kind == 'cancel':
            self.cancel_pending.add(request.token)
            if request.token in self.handles:
                self._cancel(request.token)
            return
        if self.handles or self.pending:
            self.tracker.fault('prior action has not acknowledged terminal state', monotonic_ns)
            return
        client = self.follow if request.kind == 'follow_path' else self.spin
        if not client.server_is_ready():
            self.tracker.fault('action server unavailable', monotonic_ns)
            return
        if request.kind == 'follow_path':
            goal = FollowPath.Goal()
            goal.path = to_ros_path(self.tracker.session,
                                    self.tracker.route.segments[request.segment_index].path,
                                    ros_ns=ros_ns, monotonic_ns=monotonic_ns)
            goal.controller_id, goal.goal_checker_id, goal.progress_checker_id = 'FollowPath', 'stopped', 'progress'
        else:
            goal = Spin.Goal()
            goal.target_yaw = float(request.angle_rad)
            goal.time_allowance.sec, goal.time_allowance.nanosec = divmod(round(request.timeout_s*1e9), 1_000_000_000)
        self.pending.add(request.token)
        future = client.send_goal_async(goal, feedback_callback=lambda m: self.feedback.append(
            (request.token, self.node.get_clock().now().nanoseconds)))
        future.add_done_callback(lambda f: self._accepted(request.token, f))

    def _accepted(self, token, future):
        import time
        self.pending.discard(token)
        try:
            handle = future.result()
            if not handle.accepted:
                self.tracker.action_terminal(token, False, monotonic_ns=time.monotonic_ns())
                return
            self.handles[token] = handle
            handle.get_result_async().add_done_callback(lambda f: self._terminal(token, f))
            if token in self.cancel_pending:
                self._cancel(token)
        except Exception as exc:
            self.tracker.fault(f'action acceptance failed: {exc}', time.monotonic_ns())

    def _cancel(self, token):
        future = self.handles[token].cancel_goal_async()
        future.add_done_callback(lambda f: self.cancellations.append(
            dict(token=token, acknowledged=bool(f.result().goals_canceling))))

    def _terminal(self, token, future):
        import time
        self.handles.pop(token, None)
        self.cancel_pending.discard(token)
        try:
            response = future.result()
            code = getattr(response.result, 'error_code', 0)
            self.results.append(dict(token=token, status=response.status, error_code=code,
                                     receipt_monotonic_ns=time.monotonic_ns()))
            self.tracker.action_terminal(token, response.status == GoalStatus.STATUS_SUCCEEDED and code == 0,
                                         monotonic_ns=time.monotonic_ns())
        except Exception as exc:
            self.tracker.fault(f'action result failed: {exc}', time.monotonic_ns())

    def destroy(self):
        self.follow.destroy()
        self.spin.destroy()
