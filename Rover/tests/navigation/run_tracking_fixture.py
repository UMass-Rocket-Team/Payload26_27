#!/usr/bin/env python3
"""Run Component C isolated stock Nav2 fixture; no drivetrain or Gazebo."""

import argparse
import json
from pathlib import Path

from tracking_fixture import run_validation, smoke


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--smoke', action='store_true', help='short startup/action probe only')
    args = parser.parse_args()
    try:
        summary = smoke(args.output) if args.smoke else run_validation(args.output)
    except Exception as exc:
        if args.output.exists():
            (args.output / 'failure.json').write_text(json.dumps(dict(status='FAIL', reason=str(exc)), indent=2))
        raise
    (args.output / 'summary.json').write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
