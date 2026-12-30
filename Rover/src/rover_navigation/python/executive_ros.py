"""Executive-side ROS authority client. Only the independent selector can publish motion."""

import json

from geometry_msgs.msg import TwistStamped

from .authority import Command
from .authority_ros import AuthorityClient
from .autonomous import AutonomousSelector
from .reference_ros import stamp_ns


class ExecutiveAuthority(AutonomousSelector):
    """Track the executive's local evidence and send fenced requests to F.

    The local core observes selected output for liveness. It never forwards
    candidate velocities. An arm or terminal transition waits for the
    actual selector's response before the executive advances.
    """

    def __init__(self, node, config, clocks):
        super().__init__(config, lambda *_: None)
        self.client = AuthorityClient(node)
        self.clocks = clocks
        self.requests = []
        self.pending = {}
        self.acknowledged = set()
        self.selection = None
        self.stopping = False
        self.input = node.create_subscription(TwistStamped, '/rover/cmd_vel', self.selected, 10)

    def selected(self, msg):
        if not self.core.armed:
            return
        v, w = msg.twist.linear, msg.twist.angular
        if not any((v.x, v.y, v.z, w.x, w.y, w.z)):
            return
        try:
            command = Command(stamp_ns(msg.header.stamp), msg.header.frame_id,
                              (v.x, v.y, v.z), (w.x, w.y, w.z))
            self.core.receive(self.core.source, command, *self.clocks())
        except ValueError as exc:
            self.fail(str(exc), *self.clocks())

    def send(self, op, ros, mono, **fields):
        generation = fields.pop('generation', self.core.generation)
        future = self.client.request(op, generation, stamp_ns=ros, **fields)
        self.pending[op] = future
        entry = dict(op=op, generation=generation, stamp_ns=ros, issued=mono, **fields)
        self.requests.append(entry)

        def reply(done):
            self.pending.pop(op, None)
            now = self.clocks()
            entry['received'] = now[1]
            try:
                result = done.result().result
                entry.update(ok=result.successful, reason=result.reason)
                if not result.successful:
                    # A newer map requires a fresh decision, never a replay.
                    if op in ('arm', 'renew') and result.reason == 'map mismatch':
                        self.grant = None
                        return
                    self.fail(op + ': ' + result.reason, *now)
                    return
                status = json.loads(result.reason)
                if op == 'terminal' and not status['pending_action']:
                    self.acknowledged.add(('terminal', fields['action']))
                if status['fault']:
                    self.fail(status['fault'], *now)
                elif op == 'select':
                    if status['generation'] != self.core.generation or status['source'] != self.core.source:
                        self.fail('selector generation mismatch', *now)
                    else:
                        self.selection = status['generation']
                        # Evidence received before the remote selection cannot
                        # establish its post-selection dwell.
                        self.core.stationary_since = None
                elif op == 'arm':
                    if self.stopping or not status['armed']:
                        self.fail('arm invalidated before acknowledgement', *now)
                    else:
                        self.acknowledged.add(('arm', fields['action']))
            except (ValueError, RuntimeError, TypeError, KeyError, AttributeError) as exc:
                self.fail(str(exc), *now)

        future.add_done_callback(reply)

    def select(self, source, ros, mono):
        previous = self.core.generation
        generation = super().select(source, ros, mono)
        self.stopping = False
        self.send('select', ros, mono, generation=previous, source=source)
        return generation

    def arm(self, goal, ros, mono):
        if self.fault:
            return False
        key = ('arm', str(goal))
        if key in self.acknowledged:
            self.acknowledged.remove(key)
            return super().arm(goal, ros, mono)
        if self.selection == self.core.generation and 'arm' not in self.pending:
            self.send('arm', ros, mono, action=str(goal), epoch=self.snapshot.epoch,
                      map_generation=self.snapshot.generation)
        return None

    def renew(self, renewal, ros, mono):
        if self.stopping or 'renew' in self.pending:
            return True
        if not super().renew(renewal, ros, mono):
            return False
        binding = renewal.binding
        self.send('renew', renewal.stamp_ns, mono, action=str(binding.goal),
                  epoch=binding.map_key[0], map_generation=binding.map_key[1],
                  issued_ns=renewal.issued_ns)
        return True

    def stop(self, reason, ros, mono):
        if not self.stopping and (self.core.armed or self.core.pending_action or 'arm' in self.pending):
            self.send('revoke', ros, mono)
        self.stopping = True
        super().stop(reason, ros, mono)

    def terminal(self, goal, ros, mono):
        # Freeze renewals as soon as the action result arrives. Finish any
        # earlier renewal before sending the terminal acknowledgement.
        self.stopping = True
        key = ('terminal', str(goal))
        if key in self.acknowledged:
            self.acknowledged.remove(key)
            return super().terminal(goal, ros, mono)
        if not self.pending:
            self.send('terminal', ros, mono, generation=self.core.pending_action[0], action=str(goal))
        return False
