"""Package local reviewed showcase artifacts; no cloud/ROS/git operations."""
from pathlib import Path
import argparse,hashlib,json,zipfile
p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args();root=Path(__file__).resolve().parent
assert not a.output.exists(), 'Published packages are immutable; choose a new filename'
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
def files(d):return sorted(p for p in d.rglob('*')if p.is_file()and not p.is_symlink()and '__pycache__'not in p.parts and p.suffix not in ['.pyc','.zip','.tgz'])
def manifest(d):
 target=d/'MANIFEST.json';rows=[dict(path=str(f.relative_to(d)),bytes=f.stat().st_size,sha256=sha(f))for f in files(d)if f!=target];target.write_text(json.dumps(dict(files=rows),ensure_ascii=False,indent=2)+'\n')
# Bottom-up refresh keeps all nested file checksums consistent after source/doc edits.
dirs={p.parent for p in root.rglob('MANIFEST.json')if '__pycache__'not in p.parts};dirs.add(root)
for d in sorted(dirs,key=lambda d:len(d.parts),reverse=True):manifest(d)
rows=json.loads((root/'MANIFEST.json').read_text())['files'];a.output.parent.mkdir(parents=True,exist_ok=True)
with zipfile.ZipFile(a.output,'x',compression=zipfile.ZIP_DEFLATED,compresslevel=6)as z:
 for f in files(root):z.write(f,'DEMO_MATERIALS/'+str(f.relative_to(root)))
with zipfile.ZipFile(a.output)as z:
 assert z.testzip()is None
 actual=json.loads(z.read('DEMO_MATERIALS/MANIFEST.json'))['files'];assert actual==rows
 for row in rows:
  data=z.read('DEMO_MATERIALS/'+row['path']);assert len(data)==row['bytes']and hashlib.sha256(data).hexdigest()==row['sha256'],row['path']
 result=dict(package=a.output.name,bytes=a.output.stat().st_size,sha256=sha(a.output),manifest_files=len(rows),zip_entries=len(z.infolist()),all_files_verified=True)
a.output.with_suffix('.verified.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n');print(json.dumps(result))
