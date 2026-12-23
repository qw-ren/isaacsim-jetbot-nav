from pathlib import Path
import json,hashlib,tarfile
root=Path('/home/admin/jetbot-warehouse');out=root/'ppo_candidate_20261221_01'
names=['ppo_native_Bdwb_20261221_01']
rows=[]
for name in names:
 case=root/'artifacts'/name
 assert (case/'RUNNER_RESULT.json').is_file()
 for p in sorted(case.rglob('*')):
  if p.is_file(): rows.append(dict(path=str(p.relative_to(root)),bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest()))
provenance=dict(note='Original recorder capture_source is stale for PPO cases. CASE navigation.extensions.control_source is authoritative. Simulator truth trajectory is evaluation only, never a PPO subscription.',runs=names,files=rows)
(out/'DWB_B_01_MANIFEST.json').write_text(json.dumps(provenance,indent=2))
with tarfile.open(out/'DWB_B_01.tgz','w:gz') as archive:
 archive.add(out/'DWB_B_01_MANIFEST.json',arcname='MANIFEST.json')
 for name in names: archive.add(root/'artifacts'/name,arcname='artifacts/'+name)
p=out/'DWB_B_01.tgz';(out/'DWB_B_01_SHA.json').write_text(json.dumps(dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest()),indent=2))
print((out/'DWB_B_01_SHA.json').read_text())
