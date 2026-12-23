#!/usr/bin/env python3
"""Run D actual selector/gateway contracts or stock action sequence; no Gazebo."""
import argparse
import json
from pathlib import Path

from authority_fixture import action_validation, command_validation


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--actions', action='store_true')
    args = parser.parse_args()
    try:
        result = action_validation(args.output) if args.actions else command_validation(args.output)
    except Exception as exc:
        if args.output.exists():
            (args.output / 'failure.json').write_text(json.dumps(dict(status='FAIL', reason=str(exc))))
        raise
    (args.output / 'summary.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
