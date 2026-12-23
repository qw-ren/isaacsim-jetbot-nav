"""Read-only real language model and merged seed generator inventory; no ROS publishers."""
from pathlib import Path
import json,sys,hashlib,os,time
root=Path('/home/admin/jetbot-warehouse/demo_showcase_20261221_01');root.mkdir(exist_ok=True)
cfg=json.loads(Path('/home/admin/jetbot-warehouse/demo_semantic_near_20261221_01/session/config.json').read_text());g=cfg['semantic']['object_grounding']
sys.path[:0]=['/home/admin/jetbot-warehouse/demo_semantic_near_20261221_01/runtime',g['inference_dependency_dir']]
from jetbot_semantic_nav.pretrained_grounding import PretrainedGrounder
model=PretrainedGrounder(Path(g['checkpoint']).parent,g['min_confidence'],g['min_margin'])
rows=json.loads(Path(cfg['semantic']['load_region_map'],'NAVIGATION_REGIONS.json').read_text())['objects']
queries=[('nearest','到最近的箱子'),('nearest','带我去最近的箱子'),('nearest','请到离我最近的箱子旁边'),('nearest','导航到最近的纸箱'),('nearest','我想去最近的箱子那里'),('nearest','去离我最近的那堆箱子'),('nearest','帮我找最近的箱子'),('farthest','到最远的箱子'),('farthest','带我去最远的箱子'),('farthest','请到离我最远的箱子旁边'),('farthest','导航到最远的纸箱'),('farthest','我想去最远的箱子那里'),('farthest','去离我最远的那堆箱子'),('farthest','帮我找最远的箱子'),('ambiguous','去箱子那里'),('negative','不要去箱子那里'),('unsupported','去找叉车'),('reference','去第二排货架旁边的箱子')]
results=[]
for expected,text in queries:
 start=time.perf_counter();p=model.predict_planar(text,rows,[0.,6.]);results.append(dict(text=text,expected_group=expected,prediction=p,latency_wall_ms=1000*(time.perf_counter()-start)))
(root/'LANGUAGE_PROBE.json').write_text(json.dumps(dict(checkpoint_sha256=hashlib.sha256(Path(g['checkpoint']).read_bytes()).hexdigest(),map_objects=len(rows),robot_xy=[0.,6.],thresholds=[g['min_confidence'],g['min_margin']],results=results,actual_navigation=False,raw_model_no_rule_rewrite=True),ensure_ascii=False,indent=2))
print(json.dumps(results,ensure_ascii=False),flush=True)
sys.path.insert(0,'/home/admin/jetbot-warehouse/team_merge_20261126_01/warehouse')
from isaac_adapter.scene_manager import WarehouseSceneManager
mgr=WarehouseSceneManager();summaries=[]
for seed in [1001,2001,3001]:
 spec=mgr.generate(seed,density='easy',protected_zones=[[-1.,5.,1.,7.]])
 repeat=mgr.generate(seed,density='easy',protected_zones=[[-1.,5.,1.,7.]])
 assert spec['layout_hash']==repeat['layout_hash']
 (root/('seed_'+str(seed)+'.json')).write_text(json.dumps(spec,indent=2))
 summary=dict(seed=seed,hash=spec['layout_hash'],objects=[{k:o.get(k)for k in ['id','kind','asset_key','position','yaw_rad','segment']}for o in spec['objects']]);summaries.append(summary)
(root/'SEED_INVENTORY.json').write_text(json.dumps(summaries,indent=2));print(json.dumps(summaries),flush=True)
