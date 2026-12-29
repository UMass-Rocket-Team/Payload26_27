"""Disarmed timing diagnostic. Use with the steady-time physics observer."""
import gc
import json
import sys
import time

import run_wheel_aid_gate as gate


class TimingRig(gate.WheelRig):
    def __init__(self, *args, **kwargs):
        self.trace = []
        super().__init__(*args, **kwargs)
        gc.callbacks.append(self.collection)

    def collection(self, phase, info):
        if phase == 'start':
            self.gc_start = time.monotonic_ns()
        elif hasattr(self, 'gc_start'):
            self.trace.append(dict(stream='gc', start=self.gc_start, end=time.monotonic_ns(),
                                   generation=info['generation']))

    def match(self, key):
        if key in self.odom_cache and key in self.tf_cache:
            self.trace.append(dict(stream='match', stamp=key, ready=time.monotonic_ns()))
        super().match(key)

    def start(self, start_actions=True):
        if start_actions:
            raise ValueError('timing diagnostic is disarmed only')
        super().start(start_actions=False)

    def record_delivery(self, stream, msg, info):
        now = time.monotonic_ns()
        wall = time.time_ns()
        stamp = msg.header.stamp
        self.trace.append(dict(stream=stream, stamp=stamp.sec*10**9+stamp.nanosec,
                               source=info['source_timestamp'], received=info['received_timestamp'],
                               callback=now, wall=wall))

    def enriched(self, msg, info):
        self.record_delivery('estimator', msg, info)
        super().enriched(msg)

    def odom(self, msg, info):
        self.record_delivery('body', msg, info)
        super().odom(msg)

    def pump(self, duration, check=True):
        # The fidelity stage calls pump(10.) once for its observation window.
        super().pump(40. if duration == 10. else duration, check=check)

    def save(self):
        start = time.monotonic_ns()
        super().save()
        self.trace.append(dict(stream='snapshot', start=start, end=time.monotonic_ns()))
        (self.folder/'delivery.json').write_text(json.dumps(self.trace.copy()))


if __name__ == '__main__':
    if sys.argv.count('--stage') != 1 or sys.argv[sys.argv.index('--stage')+1] != 'fidelity':
        raise SystemExit('requires --stage fidelity')
    gate.WheelRig = TimingRig
    gate.main()
