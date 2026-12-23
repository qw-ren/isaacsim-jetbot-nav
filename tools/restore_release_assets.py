#!/usr/bin/env python3
"""Restore only published demo movies and the exact candidate, without ROS/network."""
import argparse
import hashlib
import json
from pathlib import Path, PurePosixPath
import zipfile

ROOT = Path(__file__).resolve().parents[1]

def restore(zip_path, kind, repo):
    manifest = json.loads((ROOT/'experiments/release_20261223/RELEASE_ASSETS.json').read_text())
    asset_name = 'DEMO_MATERIALS_20261223_v3_COMPLETE.zip' if kind == 'demo' else 'PPO_HANDOFF_20261221.zip'
    proof = next(r for r in manifest['assets'] if r['name'] == asset_name)
    data = zip_path.read_bytes()
    if len(data) != proof['bytes'] or hashlib.sha256(data).hexdigest() != proof['sha256']:
        raise ValueError('Release archive does not match the published SHA-256 and size')
    rows = []
    with zipfile.ZipFile(zip_path) as archive:
        for item in archive.infolist():
            path = PurePosixPath(item.filename)
            if path.is_absolute() or '..' in path.parts or '\\' in item.filename:
                raise ValueError('Unsafe archive member')
            if kind == 'demo' and path.parts[0] == 'DEMO_MATERIALS' and path.suffix == '.mp4':
                rel = Path('experiments/demo_showcase_20261221', *path.parts[1:])
            elif kind == 'ppo' and path.parts[1:] == ('model', 'V67_selected_20000.pt'):
                rel = Path('experiments/ppo_native_20261221/received/model/V67_selected_20000.pt')
            else:
                continue
            target = repo / rel
            if repo not in target.resolve().parents:
                raise ValueError('Restoration target escapes repository')
            payload = archive.read(item)
            digest = hashlib.sha256(payload).hexdigest()
            if target.exists():
                if hashlib.sha256(target.read_bytes()).hexdigest() != digest:
                    raise ValueError('Existing different file is never overwritten: '+str(rel))
                state = 'already_verified'
            else:
                target.parent.mkdir(parents=True, exist_ok=True)
                with target.open('xb') as stream:
                    stream.write(payload)
                state = 'restored'
            rows.append(dict(path=str(rel), bytes=len(payload), sha256=digest, state=state))
    if not rows:
        raise ValueError('Expected media or model missing from verified release archive')
    return rows

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--demo-zip', type=Path)
    parser.add_argument('--ppo-zip', type=Path)
    parser.add_argument('--repo-root', type=Path, default=ROOT)
    args = parser.parse_args()
    if args.demo_zip is None and args.ppo_zip is None:
        parser.error('Provide --demo-zip and/or --ppo-zip from the matching Release')
    repo = args.repo_root.resolve()
    for kind, path in [('demo', args.demo_zip), ('ppo', args.ppo_zip)]:
        if path is not None:
            print(json.dumps(dict(kind=kind, files=restore(path, kind, repo)), indent=2))

if __name__ == '__main__':
    main()
