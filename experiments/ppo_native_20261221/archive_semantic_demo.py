from pathlib import Path
import json,hashlib,tarfile
root=Path('/home/admin/jetbot-warehouse');out=root/'demo_semantic_20261221_01';case=root/'artifacts/demo_region_reload_20261221_01'
assert (case/'RUNNER_RESULT.json').is_file()
cfg=json.loads((case/'CASE.json').read_text());stored=Path(cfg['navigation']['semantic']['load_region_map'])
sets=[('artifacts/'+case.name,case),('stored_map',stored)]
rows=[]
for prefix,directory in sets:
 for p in sorted(directory.rglob('*')):
  if p.is_file():rows.append(dict(path=prefix+'/'+str(p.relative_to(directory)),bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest()))
(out/'EVIDENCE_MANIFEST.json').write_text(json.dumps(dict(files=rows,scope='Fresh persisted-map reload and native estimated navigation. Detector and map updates disabled. Simulator truth is evaluation only.'),indent=2))
with tarfile.open(out/'SEMANTIC_EVIDENCE.tgz','w:gz')as archive:
 for prefix,directory in sets:archive.add(directory,arcname=prefix)
 for name in ('config.json','RESULT.json','preview.log','execute.log','EVIDENCE_MANIFEST.json'):
  if (out/name).is_file():archive.add(out/name,arcname='session/'+name)
p=out/'SEMANTIC_EVIDENCE.tgz';r=dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest());(out/'EVIDENCE_SHA.json').write_text(json.dumps(r,indent=2));print(r)
