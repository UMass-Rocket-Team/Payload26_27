"""Sweep gateway tick phase with all original selector commands, including zeros."""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics
import subprocess

import yaml


ROOT = Path(__file__).resolve().parents[3]
WINDOW = 3_000_000_000


def windows(root):
    for path in sorted(root.glob('run*/test*/chain.json')):
        if path.parent.is_symlink():
            continue  # pytest's *current links alias the same recordings
        data = json.loads(path.read_text())
        for state, following in zip(data['states'], data['states'][1:]):
            start, phase = state[:2]
            if phase not in ('ALIGN_DETOUR', 'TRACK_DETOUR') or following[0] - start < WINDOW:
                continue
            yield path, data, start, phase == 'ALIGN_DETOUR'


def replay(executable, data, start, spin):
    end = start + WINDOW
    selected = [x for x in data['selected'] if start <= x['ns'] < end]
    ticks = [x for x in data['downstream'] if start <= x['ns'] < end]
    prior = {channel: next(x for x in reversed(data[channel]) if x['ns'] < start)
             for channel in ('selected', 'downstream')}
    for previous in prior.values():
        if previous['v'] or previous['w']:
            raise ValueError('Replay requires a zero initial target and output')
    if any(x['frame'] != 'base_link' or x['stamp'] <= 0 for x in selected):
        raise ValueError('Invalid command header')
    text = [f'{int(spin)} {len(selected)}']
    text.extend(f"{x['ns']-start} {x['v']} {x['w']}" for x in selected)
    text.append(str(len(ticks)+1))
    text.append(str(prior['downstream']['ns']-start))
    text.extend(str(x['ns']-start) for x in ticks)
    output = subprocess.run([executable], input='\n'.join(text), text=True,
                            check=True, capture_output=True)
    rows = list(csv.reader(output.stdout.splitlines()))
    if (rows[0][:2] != ['observed', '-1'] or any(
            [int(row[1]) for row in rows if row[0] == schedule] != list(range(0, 50_000_000, 100_000))
            for schedule in ('fixed', 'variable'))):
        raise ValueError('Incomplete sweep')
    axis = 'w' if spin else 'v'
    scale = 180/math.pi if spin else 1000
    observed = sum(x[axis]*(nxt['ns']-x['ns']) for x, nxt in
                   zip(ticks, ticks[1:]+[dict(ns=end)]))*scale/1e9
    return selected, observed, rows


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('recordings', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    config = yaml.safe_load((ROOT/'config/rover_control/cnc.yaml').read_text())
    limits = config['command_gateway']['ros__parameters']
    for field, expected in [('publish_rate_hz', 20.), ('source_timeout_sec', .25),
                            ('controller_timeout_sec', .5)]:
        if limits[field] != expected:
            raise ValueError('Unexpected gateway profile')
    for axis, bound in [('linear', .30), ('angular', .75)]:
        for kind in ('velocity', 'acceleration'):
            if limits[axis+'_'+kind] != dict(min=-bound, max=bound):
                raise ValueError('Unexpected gateway envelope')
    args.output.mkdir(parents=True, exist_ok=False)
    executable = args.output/'replay_gateway'
    subprocess.run(['g++', '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror',
                    '-I', ROOT/'src/rover_control/cpp', Path(__file__).with_suffix('.cpp'),
                    '-o', executable], check=True)
    summaries = []
    common = {schedule: set(range(0, 50_000_000, 100_000)) for schedule in ('fixed', 'variable')}
    with (args.output/'phases.csv').open('w') as stream:
        writer = csv.writer(stream)
        writer.writerow(['case', 'axis', 'schedule', 'phase_ns', 'progress_mm_or_deg', 'peak_si',
                         'moving_ticks', 'zero_target_ticks'])
        for path, data, start, spin in windows(args.recordings):
            name = '/'.join(path.parts[-3:-1])
            axis = 'spin' if spin else 'track'
            scale = 180/math.pi if spin else 1000
            threshold = 5 if spin else 50
            selected, observed, rows = replay(executable, data, start, spin)
            values = [abs(float(row[2])*scale) for row in rows]
            for row, progress in zip(rows, values):
                writer.writerow([name, axis, *row[:2], progress, *row[3:]])
                if row[0] in common and progress < threshold:
                    common[row[0]].discard(int(row[1]))
            phases = values[1::2]
            variable = values[2::2]
            maps = json.loads((path.parent/'sink.json').read_text())
            summary = dict(case=name, axis=axis, unit='deg' if spin else 'mm',
                           start_ns=start, targets=len(selected),
                           zeros=sum(not (x['v'] or x['w']) for x in selected),
                           maps=sum(x['event']=='map' and start <= x['wall_ns'] < start+WINDOW
                                    for x in maps),
                           observed=abs(observed), receipt_replay=values[0],
                           minimum=min(phases), median=statistics.median(phases),
                           maximum=max(phases), passing=sum(x >= threshold for x in phases),
                           variable_minimum=min(variable), variable_median=statistics.median(variable),
                           variable_maximum=max(variable), variable_passing=sum(x >= threshold for x in variable),
                           threshold=threshold)
            summaries.append(summary)
            print(name, axis, *(round(x, 3) for x in
                  [abs(observed), values[0], min(phases), statistics.median(phases), max(phases)]),
                  summary['passing'])
    if not summaries:
        raise ValueError('No complete progress windows')
    (args.output/'summary.json').write_text(json.dumps(summaries, indent=2))
    (args.output/'common_offsets_ns.json').write_text(json.dumps(
        {key: sorted(values) for key, values in common.items()}, indent=2))
    for schedule, offsets in common.items():
        print(schedule, 'common offsets', len(offsets), 'of 500')


if __name__ == '__main__':
    main()
