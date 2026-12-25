#!/usr/bin/env python3
"""Passive Linux thread-state samples during >20 ms traced publication spans.

No ROS participant, debugger, process suspension, or input changes. Run only as
an opt-in diagnostic alongside the bridge mmap journal and its callback TID file.
"""
import argparse
import ctypes
import json
import mmap
from pathlib import Path
import signal
import struct
import subprocess
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--capture-blocked-stack', action='store_true')
    parser.add_argument('--trace-stem',default='clock',choices=['clock','imu-publish','lidar-publish'])
    args = parser.parse_args()
    stem = args.trace_stem
    running = True

    def stop(*_):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    cpu_start, start = time.process_time_ns(), time.monotonic_ns()
    cursor, last, mapping, buffer = 0, None, None, None
    atomic = ctypes.CDLL('libatomic.so.1').__atomic_load_8
    atomic.argtypes = [ctypes.c_void_p, ctypes.c_int]
    atomic.restype = ctypes.c_uint64
    record = struct.Struct('<5Q')
    samples, loops, captured = 0, 0, False
    with (args.folder/(stem+'-thread-samples.jsonl')).open('x') as output:
        while running:
            loops += 1
            path = args.folder/(stem+'-trace.bin')
            if mapping is None and path.exists() and path.stat().st_size:
                with path.open('r+b') as source:
                    mapping = mmap.mmap(source.fileno(), 0)
                buffer = (ctypes.c_char * len(mapping)).from_buffer(mapping)
                address = ctypes.addressof(buffer)
            if mapping is not None:
                while cursor*record.size < len(mapping):
                    # Pair the producer's release commit with an acquire load.
                    sequence = atomic(address+cursor*record.size, 2)
                    if not sequence:
                        break
                    assert sequence == cursor+1, 'journal sequence mismatch'
                    last = record.unpack_from(mapping,cursor*record.size)
                    cursor += 1
                now = time.monotonic_ns()
                thread_path = args.folder/(stem+'-thread.txt')
                if last and last[1] in (1,2) and now-last[3]>20000000 and thread_path.exists():
                    threads = thread_path.read_text().splitlines()
                    for thread in threads:
                        pid, tid = map(int,thread.split())
                        proc = Path(f'/proc/{pid}/task/{tid}')
                        try:
                            stat = (proc/'stat').read_text()
                            fields = stat[stat.rfind(')')+2:].split()
                            data = dict(sample_start_ns=now, sample_end_ns=time.monotonic_ns(),
                                pid=pid, tid=tid, traced_thread_count=len(threads),
                                last_trace=dict(sequence=last[0],stage=last[1],stamp_ns=last[2],steady_ns=last[3],cpu_ns=last[4]),
                                state=fields[0],wchan=(proc/'wchan').read_text(),
                                schedstat=[int(x) for x in (proc/'schedstat').read_text().split()])
                            data['sample_end_ns'] = time.monotonic_ns()
                            output.write(json.dumps(data)+'\n')
                            output.flush()
                            samples += 1
                            if args.capture_blocked_stack and not captured and data['state']=='S' and now-last[3]>30000000:
                                captured = True
                                (args.folder/(stem+'-stack-trigger.json')).write_text(json.dumps(data,indent=2)+'\n')
                                debug_start = time.monotonic_ns()
                                with (args.folder/(stem+'-blocked-stack.log')).open('x') as debug_log:
                                    try:
                                        child = subprocess.run(['gdb','-q','--batch','-p',str(pid),
                                            '-ex','set pagination off','-ex','thread apply all bt 24','-ex','detach'],
                                            stdout=debug_log,stderr=subprocess.STDOUT,timeout=15)
                                        outcome = dict(returncode=child.returncode)
                                    except subprocess.TimeoutExpired:
                                        outcome = dict(error='debugger timeout; attachment may have extended stall')
                                outcome.update(start_ns=debug_start,end_ns=time.monotonic_ns(),
                                    interpretation='stack diagnosis only; debugger can extend publication stall and induce runtime failure')
                                (args.folder/(stem+'-stack-capture.json')).write_text(json.dumps(outcome,indent=2)+'\n')
                        except FileNotFoundError:
                            pass
            time.sleep(.005)
    if mapping is not None:
        del buffer
        mapping.close()
    report = dict(samples=samples,loops=loops,records_seen=cursor,
                  debugger_capture=captured,
                  cpu_ns=time.process_time_ns()-cpu_start,wall_ns=time.monotonic_ns()-start,
                  polling_period_s=.005,trigger_age_ns=20000000)
    (args.folder/(stem+'-thread-sampler-summary.json')).write_text(json.dumps(report,indent=2)+'\n')


if __name__ == '__main__':
    main()
