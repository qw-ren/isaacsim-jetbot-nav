"""Archive completed owned CASEs only; per-file hashes and immutable stage filename."""
from pathlib import Path
import argparse,hashlib,json,tarfile
p=argparse.ArgumentParser();p.add_argument('--stage',choices=['seed','semantic','semantic_retry','video','video_today','dwb_grid13','native_b','seed_second'],required=True);a=p.parse_args()
base=Path('/home/admin/jetbot-warehouse');r=base/'demo_showcase_20261221_01'
names={'seed':['ppo_native_'+n+'_20261222_01' for n in ['Seed1001Raw','Seed1001DWB','Seed3001Raw','Seed3001DWB']], 'semantic':['demo_semantic_phrases_20261222_01'], 'semantic_retry':['demo_semantic_phrases_20261222_02'], 'video':['ppo_native_VideoRaw_20261222_01','ppo_native_VideoDWB_20261222_01'], 'video_today':['ppo_native_VideoRaw_20261223_01','ppo_native_VideoDWB_20261223_01'], 'seed_second':['ppo_native_Seed1001ValidDWB_20261222_01'], 'dwb_grid13':['ppo_native_VideoDWBGrid13_20261223_01'], 'native_b':['ppo_native_VideoBDWB_20261223_01']}[a.stage]
files=[]
for name in names:
 case=base/'artifacts'/name;assert (case/'RUNNER_RESULT.json').exists(),name+' not finished'
 files.extend(x for x in sorted(case.rglob('*'))if x.is_file() and not x.is_symlink()and '__pycache__'not in x.parts)
files.extend(x for x in sorted(r.glob('*'))if x.is_file()and x.suffix=='.py'and not x.name.startswith('ARCHIVE_'))
if a.stage.startswith('semantic'):
 session='semantic_phrases_20261222_02'if a.stage=='semantic_retry'else'semantic_phrases_20261222_01'
 files.extend(x for x in sorted((r/session).glob('*'))if x.is_file())
manifest=[dict(path=str(f.relative_to(base)),bytes=f.stat().st_size,sha256=hashlib.sha256(f.read_bytes()).hexdigest())for f in files]
m=r/('ARCHIVE_'+a.stage.upper()+'_MANIFEST.json');m.write_text(json.dumps(manifest,indent=2));out=r/('ARCHIVE_'+a.stage.upper()+'.tgz');assert not out.exists(),out
with tarfile.open(out,'w:gz')as t:
 for f in files:t.add(f,arcname=str(f.relative_to(base)),recursive=False)
 t.add(m,arcname='MANIFEST.json')
result=dict(archive=out.name,bytes=out.stat().st_size,sha256=hashlib.sha256(out.read_bytes()).hexdigest(),files=len(files),cases=names)
(r/('ARCHIVE_'+a.stage.upper()+'_RESULT.json')).write_text(json.dumps(result,indent=2));print(json.dumps(result),flush=True)
