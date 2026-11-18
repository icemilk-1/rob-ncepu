"""Separate official-scene point-goal ledger using the shared benchmark runner."""

import argparse
import json
from datetime import datetime
from pathlib import Path

from benchmark_mujoco import ROOT, _run_matrix, _summarize, write_reports


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seeds', nargs='+', type=int, default=[42, 43, 45])
    parser.add_argument('--goal', nargs=2, type=float, default=[1.5, 1.0])
    parser.add_argument('--ppo-model', type=Path)
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    if args.ppo_model and not args.ppo_model.is_file():
        parser.error('PPO model does not exist')
    output = args.out or ROOT / 'navigation_benchmark/results' / ('official_scene_' + datetime.now().strftime('%Y%m%d_%H%M%S'))
    if (output / 'runs.json').exists():
        parser.error('Result directory already contains runs.json')
    records = _run_matrix(output, args.seeds, args.ppo_model, 'none', None,
                          scene='official_course', goal=args.goal)
    summary = dict(scene='official_course', course=False, goal_xy_m=args.goal,
                   controllers=_summarize(records),
                   scope='Point-goal velocity-level simulation; short route smoke benchmark')
    (output / 'summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
    write_reports(output, records, summary)
    print(json.dumps(summary, indent=2))
    return 0 if all(row.get('passed') for row in records) else 1


if __name__ == '__main__':
    raise SystemExit(main())
