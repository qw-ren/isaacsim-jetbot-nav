"""Verify the delivered manifest without importing ROS or launching Isaac."""
import hashlib
import json
from pathlib import Path, PurePosixPath

ROOT = Path(__file__).resolve().parents[1]


def sha256(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b''):
            digest.update(chunk)
    return digest.hexdigest()


def verify(root, manifest):
    entries = json.loads(manifest.read_text(encoding='utf-8'))['files']
    seen = set()
    for entry in entries:
        relative = PurePosixPath(entry['path'])
        if relative.is_absolute() or '..' in relative.parts or str(relative) in seen:
            raise ValueError('Invalid/duplicate manifest path: '+str(relative))
        seen.add(str(relative))
        path = root.joinpath(*relative.parts).resolve()
        if not path.is_relative_to(root.resolve()):
            raise ValueError('Manifest path escapes root: '+str(relative))
        if (not path.is_file() or path.stat().st_size != entry['bytes'] or
                sha256(path) != entry['sha256']):
            raise ValueError('Manifest mismatch: '+str(relative))
    return len(entries)


if __name__ == '__main__':
    count = verify(ROOT, ROOT/'MANIFEST.json')
    print(f'PASS: {count} delivered files match byte size and SHA256. New runs are not manifest entries.')
