"""Full steady-time observation check for the disarmed tail of a drive."""
from contextlib import contextmanager
import gc


@contextmanager
def defer_full_collection():
    """Keep reference counting and young collections in the bounded recorder."""
    thresholds = gc.get_threshold()
    try:
        gc.set_threshold(*thresholds[:2], 2**31-1)
        yield
    finally:
        gc.set_threshold(*thresholds)


def observation(phases, poses, states):
    if [p['name'] for p in phases] != ['validation_start', 'zero_request', 'validation_end']:
        return dict(valid=False, reason='missing observation boundary')
    start, end = (p['monotonic_ns'] for p in phases[1:])
    rows = [p for p in poses if start <= p['receipt_ns'] <= end]
    times = [p['receipt_ns'] for p in rows]
    gaps = [b-a for a,b in zip([start, *times], [*times, end])]
    if any('ready_ns' not in p or p['ready_ns'] < p['receipt_ns'] for p in rows):
        return dict(valid=False, reason='missing or invalid matched pose timing')
    # Both odometry and the same-stamp transform must be available before
    # the previous receipt expires. Keep the original acquisition and receipt.
    usable = [p['ready_ns']-t for t,p in zip([start, *times],rows)]
    duration = end-start
    valid = (duration >= 6_000_000_000 and bool(times) and min(gaps) >= 0
             and max(gaps+usable) <= 300_000_000 and rows[-1]['ready_ns'] <= end and bool(states)
             and states[-1]['phase'] == 'COMPLETE' and states[-1]['stop_verified']
             and not any(s['phase'] == 'FAULT' for s in states))
    return dict(valid=valid, duration_ns=duration, samples=len(times), max_gap_ns=max(gaps),
                max_age_at_match_ns=max(usable, default=None))
