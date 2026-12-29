"""D's internal action/authority bridge for the controlled validation harness.

The harness supplies call/select/pump and canonical evidence; F will supply
the full executive. Never use callback tokens as velocity-message action IDs.
"""

import time

from .tracking_ros import SegmentActionClient


class AuthorizedActions(SegmentActionClient):
    def __init__(self, harness, namespace):
        super().__init__(harness.node, harness.tracker, namespace)
        self.rig = harness
        self.generations, self.finishing = {}, set()

    def dispatch(self, request, **clocks):
        if request.kind in ('follow_path', 'spin'):
            source = 'track' if request.kind == 'follow_path' else 'spin'
            self.rig.select(source)
            self.rig.wait_handover()
            self.rig.call('arm')
            self.rig.call('bind', action=str(request.token))
            self.generations[request.token] = self.rig.generation
        elif request.kind in ('stop', 'cancel'):
            status = self.rig.call('revoke')
            if request.kind == 'stop' and getattr(self.tracker, 'prototype_final_stop', False):
                if status['armed'] or status['pending_action'] is not None:
                    self.tracker.fault('terminal stop not acknowledged', time.monotonic_ns())
                else:
                    self.tracker.acknowledge_stop(self.rig.node.get_clock().now().nanoseconds,
                                                  time.monotonic_ns())
        super().dispatch(request, ros_ns=self.rig.now_ns, monotonic_ns=time.monotonic_ns())

    def observe_authority(self, status):
        token = self.tracker.active_token
        if token not in self.generations or token in self.finishing:
            return
        if not status['armed'] or status['generation'] != self.generations[token]:
            if status['source'] in ('manual', 'scripted', 'idle', 'disarmed'):
                self.tracker.cancel(monotonic_ns=time.monotonic_ns())
            else:
                self.tracker.fault('selector authority lost: ' + status['reason'], time.monotonic_ns())

    def _accepted(self, token, future):
        if future.exception() is None and not future.result().accepted:
            self._acknowledge(token, lambda: super(AuthorizedActions, self)._accepted(token, future))
        else:
            super()._accepted(token, future)

    def _terminal(self, token, future):
        self._acknowledge(token, lambda: super(AuthorizedActions, self)._terminal(token, future))

    def _acknowledge(self, token, continuation):
        self.finishing.add(token)
        future = self.rig.authority.request('terminal', self.generations[token], action=str(token))
        def done(future):
            if not future.result().result.successful:
                self.tracker.fault('selector refused terminal acknowledgment', time.monotonic_ns())
            else:
                continuation()
        future.add_done_callback(done)
