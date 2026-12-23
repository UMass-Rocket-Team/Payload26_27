#!/usr/bin/env python3
"""Run the unchanged C&C logging test, retaining raw logs and source timing.

Wrap publication/communicate only; no assertion, source timer, limiter or
gateway behavior is modified. A targeted pass never clears a prior suite fail.
"""

import argparse
import importlib.util
import json
import math
import os
from pathlib import Path
import re
import subprocess
import time
from types import SimpleNamespace

from ament_index_python.packages import get_package_prefix

ROOT=Path(__file__).resolve().parents[2]


def single(folder):
    folder.mkdir(parents=True,exist_ok=False)
    spec=importlib.util.spec_from_file_location('original_gateway_test',ROOT/'tests/rover_control/test_ros.py')
    test=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(test)
    os.environ['GATEWAY_EXECUTABLE']=str(Path(get_package_prefix('rover_control'))/'lib/rover_control/command_gateway')
    rows=[]
    class SavedProcess(subprocess.Popen):
        def communicate(self,*args,**kwargs):
            result=super().communicate(*args,**kwargs)
            (folder/'gateway.log').write_text(result[0] or '')
            return result
    test.subprocess=SimpleNamespace(Popen=SavedProcess,PIPE=subprocess.PIPE,STDOUT=subprocess.STDOUT)
    create_node=test.rclpy.create_node
    def traced_node(*args,**kwargs):
        node=create_node(*args,**kwargs)
        create_publisher=node.create_publisher
        def publisher(*args,**kwargs):
            underlying=create_publisher(*args,**kwargs)
            class ObservedPublisher:
                def publish(self,message):
                    rows.append(dict(monotonic_ns=time.monotonic_ns(),stamp_ns=message.header.stamp.sec*10**9+message.header.stamp.nanosec,
                                     v=message.twist.linear.x,w=message.twist.angular.z))
                    underlying.publish(message)
                def __getattr__(self,name):
                    return getattr(underlying,name)
            return ObservedPublisher()
        node.create_publisher=publisher
        return node
    test.rclpy.create_node=traced_node
    result=dict(status='INCOMPLETE')
    try:
        test.test_gateway_event_logs()
        result['status']='PASS'
    except AssertionError as exc:
        result.update(status='FAIL',reason=str(exc))
    finally:
        test.rclpy.create_node=create_node
        (folder/'source-publications.json').write_text(json.dumps(rows,indent=2))
    text=(folder/'gateway.log').read_text()
    valid=[r for r in rows if math.isfinite(r['v']) and math.isfinite(r['w'])]
    warnings=[]
    for line in text.splitlines():
        if 'No valid commands received' not in line:
            continue
        stamp=float(re.search(r'\[([0-9]+\.[0-9]+)\]',line).group(1))
        prior=[r for r in valid if r['stamp_ns']/1e9<=stamp]
        last=prior[-1] if prior else None
        following=[r for r in rows if r['stamp_ns']/1e9>stamp]
        warnings.append(dict(log=line,previous_valid=last,
            age_from_last_valid_publication_s=None if last is None else stamp-last['stamp_ns']/1e9,
            next_publication=following[0] if following else None))
    result.update(timeout_count=text.count('No valid commands received'),timeouts=warnings,
                  max_source_publication_gap_s=max((b['monotonic_ns']-a['monotonic_ns'])/1e9 for a,b in zip(rows,rows[1:])))
    (folder/'summary.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result,indent=2))
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    single(args.output)
