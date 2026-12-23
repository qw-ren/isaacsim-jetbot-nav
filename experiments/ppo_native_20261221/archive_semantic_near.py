from pathlib import Path
import json,hashlib,tarfile
root=Path('/home/admin/jetbot-warehouse');out=root/'demo_semantic_near_20261221_01/session';case=root/'artifacts/demo_region_near_20261221_01'
assert (case/'RUNNER_RESULT.json').is_file()
(out/'PROVENANCE_NOTE.json').write_text(json.dumps(dict(actual_query='到最近的箱子',scope_note='CASE scope and stop reason inherited far-target template wording; authoritative task request is near_preview01/near_execute01. No sensor, target, path or guard values were changed to correct that prose.'),ensure_ascii=False,indent=2))
cfg=json.loads((case/'CASE.json').read_text());stored=Path(cfg['navigation']['semantic']['load_region_map'])
sets=[('artifacts/'+case.name,case),('stored_map',stored)]
rows=[]
for prefix,directory in sets:
 for p in sorted(directory.rglob('*')):
  if p.is_file():rows.append(dict(path=prefix+'/'+str(p.relative_to(directory)),bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest()))
(out/'EVIDENCE_MANIFEST.json').write_text(json.dumps(dict(files=rows,scope='Fresh persisted-map reload and native estimated navigation. Detector and map updates disabled. Simulator truth is evaluation only.'),indent=2))
with tarfile.open(out/'SEMANTIC_NEAR_EVIDENCE.tgz','w:gz')as archive:
 for prefix,directory in sets:archive.add(directory,arcname=prefix)
 for name in ('config.json','RESULT.json','preview.log','execute.log','EVIDENCE_MANIFEST.json','PROVENANCE_NOTE.json'):
  if (out/name).is_file():archive.add(out/name,arcname='session/'+name)
p=out/'SEMANTIC_NEAR_EVIDENCE.tgz';r=dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest());(out/'SEMANTIC_NEAR_SHA.json').write_text(json.dumps(r,indent=2));print(r)
