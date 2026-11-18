"""Restore only this candidate's four files, preserving pre-existing dirty work.

Defaults to a read-only check. Never restarts services or sends robot commands.
"""
import argparse
import hashlib
import json
import time
from pathlib import Path
from p5_nav_compare import ROOT


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--apply',action='store_true')
    args=parser.parse_args()
    manifest=json.loads((args.run/'software_comparison.json').read_text(encoding='utf-8'))
    restores=[]
    for entry in manifest['changed_sources']:
        current=ROOT/entry['path'];frozen=args.run/'baseline/source'/entry['path']
        source=frozen.read_bytes();actual=current.read_bytes()
        if hashlib.sha256(source).hexdigest()!=entry['baseline_sha256']:
            raise RuntimeError('Frozen baseline hash mismatch: '+entry['path'])
        digest=hashlib.sha256(actual).hexdigest()
        if digest not in (entry['candidate_sha256'],entry['baseline_sha256']):
            raise RuntimeError('File changed outside this candidate; refuse overwrite: '+entry['path'])
        restores.append((entry,current,source,actual))
    if args.apply:
        backup=args.run/('rollback_backup_'+time.strftime('%Y%m%d_%H%M%S'))
        backup.mkdir(exist_ok=False)
        for entry,current,source,actual in restores:
            if current.read_bytes()!=actual:raise RuntimeError('Concurrent file modification: '+entry['path'])
            saved=backup/entry['path'];saved.parent.mkdir(parents=True,exist_ok=True);saved.write_bytes(actual)
            current.write_bytes(source)
    print(json.dumps({'verified_files':len(restores),'restored':args.apply,
        'runtime_reloaded':False,'robot_commands_sent':0,
        'note':'Source restoration does not change code already loaded in a running process.'}))


if __name__=='__main__':main()
