"""Use the merged warehouse generator in an isolated prepared CASE, no robot reset."""
import argparse,json,sys,hashlib
from pathlib import Path
import numpy as np
import yaml
from PIL import Image
from pxr import Usd,UsdGeom
p=argparse.ArgumentParser();p.add_argument('--case',required=True,type=Path);a=p.parse_args();c=json.loads((a.case/'CASE.json').read_text())['navigation'];seed=c.get('capture_seed')
if seed is None:raise SystemExit(0)
module=Path(c['warehouse_module']);sys.path.insert(0,str(module))
from isaac_adapter.scene_manager import WarehouseSceneManager
zones=c.get('seed_protected_zones',[[-10.,4.,2.,14.5]]);paint=c.get('seed_paint_prior',True);assert type(paint)is bool
mgr=WarehouseSceneManager();spec=mgr.generate(seed,density='easy',protected_zones=zones)
check=mgr.generate(seed,density='easy',protected_zones=zones);assert spec['layout_hash']==check['layout_hash']
scene=a.case/'jetbot_resolved.usda';before=hashlib.sha256(scene.read_bytes()).hexdigest();mgr.stage=Usd.Stage.Open(str(scene));mgr.apply_scene(spec);mgr.stage.GetRootLayer().Save()
cache=UsdGeom.BBoxCache(Usd.TimeCode.Default(),[UsdGeom.Tokens.default_,UsdGeom.Tokens.render,UsdGeom.Tokens.proxy]);parts=[]
for o in spec['objects']:
 prim=mgr.stage.GetPrimAtPath('/World/RandomObjects/'+o['id']);box=cache.ComputeWorldBound(prim).ComputeAlignedRange();lo=list(box.GetMin());hi=list(box.GetMax());parts.append(dict(path=str(prim.GetPath()),min=lo,max=hi))
meta=yaml.safe_load((a.case/'map/map.yaml').read_text());image=a.case/'map'/meta['image'];grid=np.array(Image.open(image).convert('L'));h,w=grid.shape;res=meta['resolution'];ox,oy=meta['origin'][:2]
for part in (parts if paint else []):
 lo,hi=part['min'],part['max'];x0,x1=int(np.floor((lo[0]-ox)/res)),int(np.ceil((hi[0]-ox)/res));y0,y1=int(np.floor((lo[1]-oy)/res)),int(np.ceil((hi[1]-oy)/res));grid[max(0,h-y1):min(h,h-y0),max(0,x0):min(w,x1)]=0
if paint:Image.fromarray(grid).save(image)
(a.case/'SEEDED_LAYOUT.json').write_text(json.dumps(spec,indent=2))
(a.case/'SEEDED_SCENE_PROVENANCE.json').write_text(json.dumps(dict(seed=seed,layout_hash=spec['layout_hash'],repeated_generation_matches=True,protected_zones=zones,
 generator_module=str(module),base_scene_sha256=before,scene_sha256=hashlib.sha256(scene.read_bytes()).hexdigest(),
 planning_map_sha256=hashlib.sha256(image.read_bytes()).hexdigest(),planning_prior_includes_generated_obstacles=paint,placement_parts=parts,
 scope='merged generator placements added to current navigation base; generator base-map validation does not certify this composite base',
 actual_navigation_truth_input=False,localization_map='existing visible mesh prior; new random props handled as outliers'),indent=2))
