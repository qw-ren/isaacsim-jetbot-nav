from pathlib import Path
import json,hashlib,tarfile
root=Path('/home/admin/jetbot-warehouse');out=root/'ppo_candidate_20261221_01'
names=['ppo_native_Apreview_20261221_01','ppo_native_Apreview_20261221_02']
rows=[]
for name in names:
 case=root/'artifacts'/name
 assert (case/'RUNNER_RESULT.json').is_file()
 for p in sorted(case.rglob('*')):
  if p.is_file(): rows.append(dict(path=str(p.relative_to(root)),bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest()))
provenance=dict(note='Original recorder capture_source is stale for PPO cases. CASE navigation.extensions.control_source is authoritative. Simulator truth trajectory is evaluation only, never a PPO subscription.',runs=names,files=rows)
(out/'PREVIEW_01_MANIFEST.json').write_text(json.dumps(provenance,indent=2))
with tarfile.open(out/'PREVIEW_01.tgz','w:gz') as archive:
 for f in ('deploy_with_preview.py','speed_preview.py','run_preview_native.py','run_preview_native02.py','config_Apreview.json'):
  archive.add(out/f,arcname='integration/'+f)
 for entry in (out/'deployment/SHA256SUMS').read_text().splitlines():
  digest,relative=entry.split(maxsplit=1);relative=relative.lstrip('* ')
  f=out/'deployment'/relative;assert hashlib.sha256(f.read_bytes()).hexdigest()==digest
  archive.add(f,arcname='deployment/'+relative)
 archive.add(out/'deployment/SHA256SUMS',arcname='deployment/SHA256SUMS')
 archive.add(out/'PREVIEW_01_MANIFEST.json',arcname='MANIFEST.json')
 for name in names: archive.add(root/'artifacts'/name,arcname='artifacts/'+name)
p=out/'PREVIEW_01.tgz';(out/'PREVIEW_01_SHA.json').write_text(json.dumps(dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest()),indent=2))
print((out/'PREVIEW_01_SHA.json').read_text())
