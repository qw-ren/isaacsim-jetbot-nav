from pathlib import Path
import json,hashlib,tarfile,subprocess,sys
import numpy as np
r=Path('/home/admin/jetbot-warehouse/vision_map_20261216_01');d=r/'persistent02';art=r.parent/'artifacts'
def read(p):return json.loads(p.read_text())if p.exists()else None
survey=read(d/'SURVEY_RESULT.json');reload=read(d/'RELOAD_RESULT.json')
far=read(d/'far_trial03/RESULT.json')
assert survey is not None and reload is not None and far is not None,'Wait for owned tasks to terminate'
cases={'survey01':art/'region_survey_20261216_01','survey02':art/'region_survey_20261216_02','reload02':art/'region_reload_20261216_02','reload03':art/'region_reload_20261216_03'}
summary=dict(survey_passed=survey.get('navigation',{}).get('passed',False),reload_error=reload.get('error'),
    uses_robot_truth=False,full_warehouse_coverage=False,scope='Two north rack aisles; persistent visual semantic layer on existing navigation prior',scan_delivery={})
for label,c in cases.items():
 p=c/'scan_delivery.jsonl'
 if p.exists():
  rows=[json.loads(l)for l in p.read_text().splitlines()];gaps=np.diff([v['wall']for v in rows])
  summary['scan_delivery'][label]=dict(messages=len(rows),max_wall_gap_s=float(gaps.max())if len(gaps)else None)
for label in ['reload_far_preview01','reload_near_preview01','reload_near_execute01']:
 task=read(cases['reload02']/'semantic_tasks'/(label+'.json'))
 if task:
  summary[label]={k:task.get(k)for k in ['state','passed','goal','native_status','path_length_m','final_estimated_goal_error_m','final_estimated_yaw_error_rad','disarmed','selected_object','grounding']}
for label in ['far_preview03','far_execute03']:
 task=read(cases['reload03']/'semantic_tasks'/(label+'.json'))
 if task:summary[label]={k:task.get(k)for k in ['state','passed','goal','native_status','path_length_m','final_estimated_goal_error_m','final_estimated_yaw_error_rad','disarmed','selected_object','grounding']}
source=d/'survey_map';dest=cases['reload03']/'surface_region_map'
if(source/'MAP.json').exists()and(dest/'MAP.json').exists():
 a=read(source/'MAP.json');b=read(dest/'MAP.json');summary['reload_mapper']=read(dest/'ROS_RESULT.json')
 with np.load(source/'arrays.npz')as aa,np.load(dest/'arrays.npz')as bb:
  equal=sorted(aa.files)==sorted(bb.files)and all(np.array_equal(aa[k],bb[k])for k in aa.files)
 rowkeys=lambda m:[(o['object_id'],o['class_name'],o.get('navigation_anchor'),o['views'])for o in m['objects']]
 summary['reload_integrity']=dict(geometry_and_appearance_equal=equal,ids_anchors_observations_equal=rowkeys(a)==rowkeys(b),arrays=len(aa.files),source_hypotheses=len(a['objects']),new_detector_log_exists=(cases['reload03']/'vision_detector.log').exists())
active=[]
for proc in Path('/proc').iterdir():
 if not proc.name.isdigit():continue
 try:args=(proc/'cmdline').read_bytes().decode(errors='replace').split('\0')
 except (OSError,ProcessLookupError):continue
 if any(v in ('jetbot_semantic_nav.manager','jetbot_semantic_nav.surface_mapper','atongmu_perception_ros.perception_node')or v.endswith('/source/run_sim.py')for v in args):active.append(dict(pid=int(proc.name),argv=args))
summary['active_simulation_or_semantic_processes']=active
assert not active,'Owned runtime has not fully stopped'
for case_name,folder,task in [('survey02','summary',None),('reload03','far_summary','far_execute03')]:
 out=d/folder
 if not out.exists():
  args=[sys.executable,str(r/'repo/tools/summarize_region_survey.py'),'--map',str(d/'survey_map'),'--case',str(cases[case_name]),'--output',str(out)]
  if task:args+=['--task',task]
  subprocess.run(args,check=True)
summary['survey_coverage']=read(d/'summary/SUMMARY.json')
summary['camera_contracts']={label:{k:read(c/'camera_contract.json').get(k)for k in ['width','height']}for label,c in cases.items()if(c/'camera_contract.json').exists()}
summary['candidate_sha256']=hashlib.sha256((r/'repo/perception/weights/warehouse9_synth_candidate_last.pt').read_bytes()).hexdigest()
summary['unchanged_safety_sources']={}
for name in ['sensor_bridge.py','velocity_gate.py','nav_odometry.py']:
 paths=[c/'source'/name for c in cases.values()if(c/'source'/name).exists()];digests=[hashlib.sha256(p.read_bytes()).hexdigest()for p in paths];summary['unchanged_safety_sources'][name]=dict(sha256=digests[0],all_equal=len(set(digests))==1,cases=len(paths))
(d/'FINAL_SUMMARY.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2))
files={}
for label,c in cases.items():
 if not c.exists():continue
 for p in c.rglob('*'):
  if not p.is_file()or '__pycache__'in p.parts:continue
  rel=p.relative_to(c)
  if (p.parent==c and p.suffix in ('.json','.jsonl','.log','.sha256'))or rel.parts[0]in('source','map','localization_map','semantic_tasks','surface_region_map'):
   files['cases/'+label+'/'+str(rel)]=p
for name in ['persistent01','persistent02']:
 root=r/name
 for p in root.rglob('*'):
  if not p.is_file()or '__pycache__'in p.parts:continue
  rel=p.relative_to(root)
  if rel.parts[0]in('runtime','reload_runtime'):continue
  if p.suffix=='.tgz':continue
  files[name+'/'+str(rel)]=p
for p in [r/'VISION_CORE.yaml',r/'VISION_ROS.yaml',r/'repo/tools/surface_object_map.py',r/'repo/tools/semantic_mapping_io.py',r/'repo/tools/summarize_region_survey.py',Path('/tmp/run_region_survey02.py'),Path('/tmp/run_region_reload02.py'),Path('/tmp/run_region_far03.py'),Path(__file__)]:files['aux/'+p.name]=p
manifest=[dict(path=k,bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())for k,p in sorted(files.items())]
(d/'EVIDENCE_MANIFEST.json').write_text(json.dumps(manifest,indent=2));files['EVIDENCE_MANIFEST.json']=d/'EVIDENCE_MANIFEST.json'
archive=r/'persistent_region_evidence_20261216.tgz'
with tarfile.open(archive,'w:gz')as t:
 for name,p in sorted(files.items()):t.add(p,arcname=name)
proof=dict(bytes=archive.stat().st_size,sha256=hashlib.sha256(archive.read_bytes()).hexdigest(),manifest_files=len(manifest))
(d/'ARCHIVE.json').write_text(json.dumps(proof,indent=2));print(json.dumps(summary,ensure_ascii=False));print(json.dumps(proof))
