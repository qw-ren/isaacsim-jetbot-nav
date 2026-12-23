"""Offline prior-only route eligibility; never replaces native Nav2 or live guards."""
import argparse,json,math
from pathlib import Path
import numpy as np,yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt,label

def preflight(folder,goals,spawn=(0.,6.),radius=.41):
 folder=Path(folder);m=yaml.safe_load((folder/'map.yaml').read_text());im=np.asarray(Image.open(folder/m['image']).convert('L'));resolution=float(m['resolution']);ox,oy=m['origin'][:2]
 assert abs(float(m['origin'][2]))<1e-9 and int(m.get('negate',0))==0
 free=im>255*(1-float(m['free_thresh']));clearance=distance_transform_edt(np.pad(free,1))*resolution;clearance=clearance[1:-1,1:-1]
 # Four-neighbour connectivity avoids diagonal corner cutting; native planner is still required.
 component,_=label(free & (clearance>=radius));rows=[]
 for name,point in [('declared_spawn',spawn)]+[('goal_'+str(i),g[:2])for i,g in enumerate(goals)]:
  x,y=point;ix=math.floor((x-ox)/resolution);iy=im.shape[0]-1-math.floor((y-oy)/resolution);valid=0<=ix<im.shape[1]and 0<=iy<im.shape[0]
  rows.append(dict(name=name,xy=list(point),inside_raster=valid,pixel=int(im[iy,ix])if valid else None,prior_clearance_m=float(clearance[iy,ix])if valid else 0.,component=int(component[iy,ix])if valid else 0))
 start=rows[0]['component'];passed=bool(start)and all(r['component']==start for r in rows)
 return dict(passed=passed,radius_m=radius,points=rows,scope='CAD prior only; generated props deliberately excluded from prior and handled online; native planner/costmaps/guards remain mandatory',controller_failure=False)
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--map',required=True,type=Path);p.add_argument('--config',required=True,type=Path);p.add_argument('--output',required=True,type=Path);a=p.parse_args();cfg=json.loads(a.config.read_text());result=preflight(a.map,cfg['goals']);a.output.write_text(json.dumps(result,indent=2));print(json.dumps(result));raise SystemExit(0 if result['passed']else 2)
