#!/usr/bin/env python3
"""Test-only launch prefix: observe existing selector/clock callback ordering.

No policy, clock, message, configuration or callback-order changes. Buffer
traces in memory until shutdown rather than doing per-callback file I/O.
"""

import json
import os
from pathlib import Path
import sys
import time

import rclpy.time_source
import rover_navigation.authority_ros as authority


CLOCKS = []
clock_callback = rclpy.time_source.TimeSource.clock_callback


def observe_clock(source, message):
    result = clock_callback(source, message)
    CLOCKS.append(dict(monotonic_ns=time.monotonic_ns(),
                       stamp_ns=message.clock.sec*10**9+message.clock.nanosec))
    return result


class ObservedSelector(authority.SelectorNode):
    def __init__(self, **kwargs):
        self.receipts = []
        super().__init__(**kwargs)

    def receive(self, source, message):
        row = dict(monotonic_ns=time.monotonic_ns(), source=source,
                   stamp_ns=message.header.stamp.sec*10**9+message.header.stamp.nanosec,
                   receipt_ros_ns=self.get_clock().now().nanoseconds,
                   last_applied_clock=CLOCKS[-1] if CLOCKS else None,
                   armed_before=self.core.armed)
        super().receive(source, message)
        row.update(armed_after=self.core.armed,reason=self.core.reason)
        self.receipts.append(row)

    def destroy_node(self):
        folder = Path(os.environ['D_SELECTOR_TRACE'])
        (folder/'selector-clock.json').write_text(json.dumps(CLOCKS))
        (folder/'selector-receipts.json').write_text(json.dumps(self.receipts,indent=2))
        return super().destroy_node()


if __name__=='__main__':
    assert sys.argv[1].endswith('/command_selector')
    sys.argv = sys.argv[1:]
    rclpy.time_source.TimeSource.clock_callback = observe_clock
    authority.SelectorNode = ObservedSelector
    authority.main()
