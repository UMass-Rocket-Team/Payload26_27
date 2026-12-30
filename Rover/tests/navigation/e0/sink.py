"""Disconnected E0 command sink. No velocity publisher or cached re-arming."""
import math
import time

import numpy as np
from diagnostic_msgs.msg import DiagnosticArray
from tf2_msgs.msg import TFMessage
from rover_map_bridge.msg import CheckedCommand, Snapshot


def stamp(t):
    if t.sec < 0 or t.nanosec >= 1_000_000_000:
        return 0
    return t.sec * 1_000_000_000 + t.nanosec


def key(message):
    return message.epoch, message.generation


def clear_corridor(grid, pose, twist):
    """Conservative disk around the padded footprint, swept along a 0.5 m arc."""
    radius = max(math.hypot(p.x, p.y) for p in grid.padded_footprint)
    p, q = pose.position, pose.orientation
    yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
    distance = .5 if twist.linear.x > 0 else 0.
    step = grid.resolution / 2
    arc = np.linspace(0., distance, math.ceil(distance/step)+1)
    curvature = twist.angular.z / twist.linear.x if distance else 0.
    angles = yaw + arc * curvature / 2
    travel = arc * np.sinc(arc * curvature / (2 * math.pi))
    x = (p.x + travel*np.cos(angles) - grid.origin_x) / grid.resolution
    y = (p.y + travel*np.sin(angles) - grid.origin_y) / grid.resolution
    # Cover every point between samples and the corners of each grid cell.
    r = (radius + (step/2 if distance else 0.)) / grid.resolution + math.sqrt(.5)
    if (x.min() <= r or y.min() <= r or x.max()+r >= grid.width or y.max()+r >= grid.height):
        return False
    left, right = math.floor(x.min()-r), math.ceil(x.max()+r)
    lower, upper = math.floor(y.min()-r), math.ceil(y.max()+r)
    data = np.asarray(grid.cells).reshape(grid.height, grid.width)
    rows, cols = np.nonzero(data[lower:upper, left:right] >= 253)
    for row, col in zip(rows, cols):
        if np.any((x-left-col-.5)**2 + (y-lower-row-.5)**2 <= r*r):
            return False
    return True


class Sink:
    def __init__(self, node, now):
        self.now = now
        self.grid = self.mirror = self.pose = self.active = None
        self.source = None
        self.health = {}
        self.last_key = (0, 0)
        self.last_command = 0
        self.last_clock = 0
        self.clock_wall = 0
        self.rewound = False
        self.events = []
        self.received = {}
        self.candidates = []
        node.create_subscription(Snapshot, '/perception/map_snapshot', self.update, 10)
        node.create_subscription(Snapshot, '/navigation/e0/applied', self.applied, 10)
        node.create_subscription(TFMessage, '/tf', self.transform, 50)
        node.create_subscription(DiagnosticArray, '/perception/pipeline_status', self.diagnostics, 1)
        for source in ('track', 'spin'):
            node.create_subscription(CheckedCommand, '/navigation/e0/'+source,
                                     lambda msg, name=source: self.command(name, msg), 10)
        node.create_timer(.01, self.tick)

    def revoke(self, reason):
        if self.active is not None:
            self.events.append(dict(event='withdraw', reason=reason, wall_ns=time.monotonic_ns(),
                                    generation=self.active.generation))
        self.active = None

    def update(self, message):
        received = time.monotonic_ns()
        self.revoke('map changed')
        self.grid = None
        if key(message) <= self.last_key:
            return
        self.last_key = key(message)
        if message.valid:
            self.grid = message
            self.received['grid'] = received
        self.events.append(dict(event='map', wall_ns=received, generation=message.generation,
                                valid=message.valid, blocked=bool(message.valid and 254 in message.cells)))

    def applied(self, message):
        self.mirror = message if message.valid else None
        self.received['mirror'] = time.monotonic_ns()
        if self.mirror != self.grid:
            self.revoke('mirror mismatch')

    def transform(self, message):
        for tf in message.transforms:
            if tf.header.frame_id == 'odom' and tf.child_frame_id == 'base_link':
                self.pose = tf
                self.received['tf'] = time.monotonic_ns()

    def diagnostics(self, message):
        for status in message.status:
            if status.name == 'perception/pipeline':
                self.health = {value.key: value.value for value in status.values}
                self.health['stamp'] = stamp(message.header.stamp)
                self.received['health'] = time.monotonic_ns()
                if self.health.get('state') != 'HEALTHY':
                    self.revoke('pipeline')

    def tick(self):
        now = self.now()
        if now < self.last_clock:
            self.rewound = True
        if now > self.last_clock:
            self.clock_wall = time.monotonic_ns()
        self.last_clock = now
        if self.active is not None and not self.current(self.active):
            self.revoke('expired or invalid')

    def current_map(self):
        now, wall = self.now(), time.monotonic_ns()
        if (self.rewound or now < self.last_clock or wall-self.clock_wall > 250_000_000
                or self.grid is None or self.grid != self.mirror or self.pose is None
                or self.health.get('state') != 'HEALTHY'):
            return False
        grid = self.grid
        if (grid.width != 600 or grid.height != 600 or grid.resolution != .02
                or len(grid.cells) != grid.width*grid.height or len(grid.padded_footprint) < 3
                or grid.base_frame != 'base_link' or grid.pose.header.frame_id != 'odom'
                or not all(math.isfinite(n) for n in (grid.origin_x, grid.origin_y))):
            return False
        if any(not math.isfinite(p.x) or not math.isfinite(p.y) or p.z != 0. for p in grid.padded_footprint):
            return False
        if any(wall-self.received[name] > 300_000_000 for name in ('grid', 'mirror', 'tf', 'health')):
            return False
        try:
            acquisition = int(self.health['last_valid_stamp_ns'])
        except (ValueError, KeyError):
            return False
        samples = [self.health['stamp'], acquisition, stamp(grid.observation_stamp),
                   stamp(grid.pose.header.stamp), stamp(grid.update_stamp),
                   stamp(self.pose.header.stamp)]
        if any(t <= 0 or not -50_000_000 <= now-t <= 300_000_000 for t in samples):
            return False
        return True

    def current(self, candidate):
        if not self.current_map() or key(candidate) != key(self.grid):
            return False
        now, wall = self.now(), time.monotonic_ns()
        if not -50_000_000 <= now-stamp(candidate.pose.header.stamp) <= 300_000_000:
            return False
        for position, q in ((candidate.pose.pose.position, candidate.pose.pose.orientation),
                            (self.pose.transform.translation, self.pose.transform.rotation)):
            if not all(math.isfinite(n) for n in (position.x, position.y, position.z)):
                return False
            if not abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.) <= 1e-6:
                return False
        cmd = candidate.command
        return (cmd.header.frame_id == 'base_link' and candidate.pose.header.frame_id == 'odom'
                and 0 <= now-stamp(cmd.header.stamp) <= 250_000_000
                and wall-self.received['command'] <= 250_000_000)

    def command(self, source, candidate):
        self.candidates.append((source, candidate))
        self.revoke('new candidate')
        if source != self.source:
            return
        cmd = candidate.command
        t = stamp(cmd.header.stamp)
        if t <= self.last_command:
            return
        self.last_command = t
        self.received['command'] = time.monotonic_ns()
        if not self.current(candidate):
            self.events.append(dict(event='reject', source=source, generation=candidate.generation,
                                    grid=key(self.grid) if self.grid else None,
                                    mirror=key(self.mirror) if self.mirror else None,
                                    frame=cmd.header.frame_id, age_ns=self.now()-t,
                                    health=self.health.get('state')))
            return
        v, w = cmd.twist.linear, cmd.twist.angular
        if (not 0 <= v.x <= .30 or not abs(w.z) <= .75 or any((v.y, v.z, w.x, w.y))
                or (source == 'spin' and v.x) or not (v.x or w.z)):
            return
        pose = candidate.pose.pose
        if not clear_corridor(self.grid, pose, cmd.twist):
            self.events.append(dict(event='blocked', source=source, generation=candidate.generation,
                                    wall_ns=time.monotonic_ns()))
            return
        if not self.current(candidate):
            return
        self.active = candidate
        self.events.append(dict(event='accept', source=source, generation=candidate.generation,
                                wall_ns=time.monotonic_ns(), stamp=t, v=v.x, w=w.z))
