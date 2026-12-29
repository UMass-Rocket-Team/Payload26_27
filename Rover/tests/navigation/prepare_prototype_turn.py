"""Prepare one isolated Spin after two complete lane passes. Never starts ROS."""
import argparse
import subprocess
import sys
from pathlib import Path

from prepare_lane_prototype import NAV, REPAIR, read, save, sha, write
from score_lane_prototype import score


def prepare(base, direction):
    assert __debug__ and base.parent == NAV and base.name.startswith('d-prototype-')
    assert direction in ('left', 'right')
    first, second = [Path(str(base)+'-lane'+str(i)) for i in (1, 2)]
    for lane in (first, second):
        subprocess.run([sys.executable, '-B', str(REPAIR/'verify-recording.py'), str(lane)], check=True)
        assert score(lane) == read(lane/'prototype-score.json')
        assert score(lane)['status'] == 'PASS'
        assert read(lane/'preflight.json')['pins'] == read(base/'pinned.json')
    output = Path(str(base)+'-'+direction)
    output.mkdir()
    (output/'COLCON_IGNORE').touch()
    protocol = read(first/'protocol.json')
    protocol.update(scope=f'One isolated {direction} Spin. No translation or retry.',
                    preparation_sha256=sha(Path(__file__)))
    for name,key in [('preflight.py','preflight'),('run-once.py','runner'),
                     ('audit_lane.py','audit'),('export-scores.py','export')]:
        source = first/name
        assert sha(source) == protocol[key+'_sha256']
        script = source.read_text()
        if name == 'preflight.py':
            # Retain the full lane preflight and verify its command before
            # deriving the sole allowed Spin invocation.
            anchor = ' assert expect==cmd\n'
            assert script.count(anchor) == 1
            script = script.replace(anchor, anchor+f"""
 cmd[cmd.index('--stage')+1]={direction!r}
 cmd[cmd.index('--output')+1]=str(out/{direction!r})
 cmd.extend(['--lane-report',str(Path(str(e)+'-lane1')/'qualified-score.json')])
""")
        else:
            script = script.replace('first-lane', direction)
        if key == 'audit':
            anchor = "assert all(r['kind']!='spin' for r in requests)"
            assert script.count(anchor) == 1
            script = script.replace(anchor, """assert all(r['kind'] in ('spin','stop','cancel') for r in requests)
    assert sum(r['kind']=='spin' for r in requests)<=1""")
        write(output/name, script)
        protocol[key+'_sha256'] = sha(output/name)
    subprocess.run([sys.executable, '-B', str(output/'preflight.py')], check=True)
    initial = read(first/'preflight.json')
    command = initial['command']
    command[command.index('--stage')+1] = direction
    command[command.index('--output')+1] = str(output/direction)
    command.extend(['--lane-report', str(first/'qualified-score.json')])
    assert initial == read(output/'preflight.json')
    protocol.update(attempts=[direction], stage=direction, result_sha256=sha(output/'preflight.json'))
    save(output/'protocol.json', protocol)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('base', type=Path)
    parser.add_argument('direction', choices=['left','right'])
    args = parser.parse_args()
    prepare(args.base.resolve(), args.direction)
