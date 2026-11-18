"""Inventory original P0/P1/P2 evidence without modifying any source artifact."""
import hashlib
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'navigation_benchmark/results/p3_1_diagnostics/regression/baseline_manifest.json'


def digest(path):
    value=hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda:stream.read(1024*1024),b''):
            value.update(block)
    return value.hexdigest()


def inventory():
    files=set()
    ledgers=[ROOT/'navigation_benchmark/results'/name/'runs.json'
             for name in ('unified_controller_course','unified_fault_matrix')]
    cases=[]
    for ledger in ledgers:
        files.add(ledger)
        for row in json.loads(ledger.read_text(encoding='utf-8')):
            cases.append([row['controller'],row['seed'],row['fault']])
            directory=Path(row['run_directory'])
            # Preserve every original artifact, including policy and source snapshots.
            files.update(path for path in directory.rglob('*') if path.is_file())
    files.update(ROOT/'docs/acceptance'/name for name in
                 ('map_start_diagnosis_20261115.json','stationary_localization_20261115.json'))
    return dict(cases=cases,file_count=len(files),artifacts=[
        dict(path=str(path.resolve()),bytes=path.stat().st_size,sha256=digest(path))
        for path in sorted(files)])


def verify(manifest_path=OUT):
    """Re-hash the frozen original set and report drift without rewriting it."""
    baseline=json.loads(manifest_path.read_text(encoding='utf-8'))
    changed=[]; missing=[]
    for item in baseline['artifacts']:
        path=Path(item['path'])
        if not path.is_file():
            missing.append(item['path']); continue
        size=path.stat().st_size
        sha=digest(path)
        if size!=item['bytes'] or sha!=item['sha256']:
            changed.append(dict(path=item['path'],baseline_bytes=item['bytes'],current_bytes=size,
                                baseline_sha256=item['sha256'],current_sha256=sha))
    return dict(passed=not missing and not changed,expected_files=baseline['file_count'],
                verified_files=baseline['file_count']-len(missing),missing=missing,changed=changed)


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--verify',action='store_true')
    args=parser.parse_args()
    if args.verify:
        result=verify()
        verification_path=OUT.parent/'baseline_verification.json'
        verification_path.write_text(json.dumps(result,indent=2),encoding='utf-8')
        print(json.dumps(result))
        raise SystemExit(0 if result['passed'] else 1)
    if OUT.exists():
        raise SystemExit('Baseline manifest already exists; refusing to replace it.')
    result=inventory(); OUT.parent.mkdir(parents=True,exist_ok=True)
    OUT.write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps(dict(cases=len(result['cases']),files=result['file_count'],manifest=str(OUT))))
