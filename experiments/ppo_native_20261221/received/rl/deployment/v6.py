"""V6.5 train/inference contract. Path coordinates in map, pose=(x,y,yaw)."""
from pathlib import Path
import numpy as np
import torch
from torch import nn
from .ppo_policy_core import physical_action, CURRENT_PROJECT_3X_LIMITS, file_sha256
from .native_scan_contract import sector_statistics
from .risk import predicted

CONTRACT_ID='jetbot.ppo.local_v65.314'
DIM=314

def point_features(path,pose,anchor=None):
    p=np.asarray(path,float)
    if p.ndim!=2 or p.shape[1]!=2 or len(p)<2 or not np.isfinite(p).all():
        raise ValueError('Invalid path')
    p=p[np.r_[True,np.linalg.norm(np.diff(p,axis=0),axis=1)>1e-8]]
    if len(p)<2:raise ValueError('Degenerate path')
    delta=np.diff(p,axis=0)
    length=np.linalg.norm(delta,axis=1)
    unit=delta/length[:,None]
    rel=pose[:2]-p[:-1]
    t=np.clip((rel*unit).sum(1),0,length)
    err=rel-t[:,None]*unit
    s=np.r_[0.,length.cumsum()]
    distance=np.linalg.norm(err,axis=1)
    if anchor is not None:
        # Resolve overlapping outbound/return legs on a retained plan.
        distance=np.where(abs(s[:-1]+t-anchor)<=.65,distance,np.inf)
        if distance.min()>.8:raise ValueError("Path tracking discontinuity")
    i=np.argmin(distance)
    at=s[i]+t[i]
    query=at+np.array([0,.3,.6,1.,1.5,2.])
    world=np.stack([np.interp(query,s,x) for x in p.T],1)
    c,b=np.cos(pose[2]),np.sin(pose[2])
    local=(world-pose[:2])@np.array([[c,-b],[b,c]])
    tangent=world[1]-world[0]
    if np.linalg.norm(tangent)<1e-6:tangent=unit[i]
    heading=np.arctan2(tangent[1],tangent[0])-pose[2]
    lateral=unit[i,0]*err[i,1]-unit[i,1]*err[i,0]
    bend=local[3]-local[1]
    curve=np.sin(np.arctan2(bend[1],bend[0])-heading) if np.linalg.norm(bend)>1e-6 else 0.
    return local[1:],lateral,heading,s[-1]-at,curve,at

def pose_from_tf(transform):
    x,y,a,b,c,d=transform
    if not np.isfinite(transform).all() or abs(np.linalg.norm(transform[2:])-1)>.01:
        raise ValueError('Invalid TF')
    yaw=-np.arctan2(2*(d*c+a*b),1-2*(b*b+c*c))
    return np.array([-x*np.cos(yaw)+y*np.sin(yaw),-x*np.sin(yaw)-y*np.cos(yaw),yaw])

def goal_yaw(path,goals):
    matches=[g[2] for g in goals if len(g)==3 and np.linalg.norm(np.asarray(g[:2])-path[-1])<=.05]
    if len(matches)!=1:raise ValueError('Ambiguous or unknown CASE endpoint')
    return float(matches[0])

class History:
    def __init__(self):
        self.prev=None
        self.action=np.zeros(2)

    def encode(self,ranges,geometry,path,pose,velocity,yaw,stamp):
        path=np.asarray(path,float)
        pose=np.asarray(pose,float)
        vel=np.asarray(velocity,float)
        r=np.asarray(ranges,float)
        if r.shape!=(1440,) or not np.isfinite([*pose,*vel,yaw,stamp]).all():
            raise ValueError('Invalid inputs')
        dist,cov,_,_,valid=sector_statistics(r,**geometry)
        a=geometry['angle_min']+np.arange(len(r))*geometry['angle_increment']
        self.points=np.c_[r[valid]*np.cos(a[valid]),r[valid]*np.sin(a[valid])]
        risk=predicted(self.points,*vel)
        scan=np.r_[dist,cov]
        anchor=None
        if self.prev is not None and 0<stamp-self.prev[3]<=.45 and np.array_equal(path,self.prev[1]):
            anchor=self.prev[4]
        xy,lat,h,left,curve,self.at=point_features(path,pose,anchor)
        self.remaining=float(left)
        prev=scan
        diff=np.zeros(2)
        change=0.
        if self.prev is not None:
            old,ref,speed,t,previous_at=self.prev
            if 0<stamp-t<=.45 and np.linalg.norm(ref[-1]-path[-1])<.05:
                prev=old
                past,lat,*_=point_features(ref,pose,previous_at)
                change=xy[2,1]-past[2,1]
                diff=(vel-speed)/(stamp-t)
            else:self.action=np.zeros(2)
        closest=[np.min(x[x>0]) if np.any(x>0) else 0. for x in (dist[40:54],dist[32:40],dist[18:32])]
        out=np.r_[scan,prev,xy.ravel()/2,lat,np.sin(h),np.cos(h),left/12,curve,change,
                  vel/[.8,.6],np.asarray(self.action)/[.8,.6],
                  diff/[4,6],closest,risk/5]
        if out.shape!=(DIM,) or not np.isfinite(out).all():raise ValueError('Invalid features')
        self.prev=(scan,path.copy(),vel.copy(),stamp,self.at)
        return np.clip(out,-1.,1.).astype(np.float32)

def command(action):
    v,w=physical_action(action,CURRENT_PROJECT_3X_LIMITS)
    # Continuous zero-speed region for in-place rotation with a tanh actor.
    return max(0.,(v-.04)*(.8/.76)),w

def mlp(a,b):
    return nn.Sequential(nn.Linear(a,b),nn.Tanh())

def mirror(x):
    """Reflect in the chassis longitudinal axis, including both mask channels."""
    scans=x[:,:288].reshape(-1,4,72).flip(2).reshape(-1,288)
    tail=x[:,288:].clone()
    # y offsets, cross track, sin(heading), bend, plan change, angular motion
    tail[:,[1,3,5,7,9,10,11,14,15,17,19,21]] *= -1
    tail[:,[22,24]]=tail[:,[24,22]]
    return torch.cat((scans,tail),1)

class Branch(nn.Module):
    def __init__(self,n):
        super().__init__()
        self.scan=nn.Sequential(nn.Conv1d(4,16,5,2,2,padding_mode='circular'),nn.ReLU(),
            nn.Conv1d(16,32,3,2,1,padding_mode='circular'),nn.ReLU(),nn.Flatten(),mlp(576,128))
        self.path=mlp(16,64)
        self.motion=mlp(10,32)
        self.fusion=nn.Sequential(mlp(224,256),mlp(256,128),nn.Linear(128,n))
        nn.init.orthogonal_(self.fusion[-1].weight,.01 if n==2 else 1.)
        nn.init.zeros_(self.fusion[-1].bias)
    def forward(self,x):
        # Group-average the latent mean before both PPO sampling and deployment.
        both=torch.cat((x,mirror(x)),0)
        direct,reflected=self.raw(both).chunk(2,0)
        if direct.shape[1]==2:
            reflected=torch.stack((reflected[:,0],-reflected[:,1]),1)
        return .5*(direct+reflected)

    def raw(self,x):
        return self.fusion(torch.cat([self.scan(x[:,:288].reshape(-1,4,72)),
            self.path(x[:,288:304]),self.motion(x[:,304:])],1))

class Model(nn.Module):
    def __init__(self):
        super().__init__()
        self.actor=Branch(2)
        self.critic=Branch(1)
        self.logstd=nn.Parameter(torch.tensor([-.75,-.55]))
    def dist(self,x):
        return torch.distributions.Normal(self.actor(x),self.logstd.clamp(-3.,0.).exp())

@torch.no_grad()
def infer(model,obs):
    device=next(model.parameters()).device
    return model.actor(torch.as_tensor(obs,device=device)[None]).tanh()[0].cpu().numpy()

def identity():
    return {name:file_sha256(Path(__file__).with_name(name)) for name in
            ('v6.py','visibility.py','terminal.py','risk.py','native_scan_contract.py','ppo_policy_core.py')}

def load_candidate(path,sha,*,deployment=False):
    if not sha or file_sha256(path)!=sha:raise ValueError('Checkpoint digest mismatch')
    payload=torch.load(path,map_location='cpu',weights_only=True)
    if payload['contract']!=CONTRACT_ID or payload['files']!=identity():
        raise ValueError('Incompatible V6 checkpoint')
    if deployment and (payload.get('steps',0)<=0 or 'optim' in payload):
        raise ValueError('Deployment requires a trained inference checkpoint')
    model=Model()
    model.load_state_dict(payload['model'],strict=True)
    if not all(torch.isfinite(p).all() for p in model.parameters()):raise ValueError('Nonfinite model')
    return model.eval(),payload

WARM_SHA='b177cd3a5b4b65fc0c15881043805c64209137cd111e90720bb6bd1861cfe183'

def warm_start(path):
    if file_sha256(path)!=WARM_SHA:raise ValueError('Unexpected V6.3 stage 3 parent')
    payload=torch.load(path,map_location='cpu',weights_only=True)
    if payload['contract']!='jetbot.ppo.local_v63.314' or payload['steps']!=3000:
        raise ValueError('Wrong parent contract')
    expected={'v6.py': 'c2a04530bfc7fc990c79628a9a506467413559c6b55652f27dafc985a0a16870', 'visibility.py': 'b49ae775c4676d79fa3a50453fb341bf3d377ffab657453c496a4bcff4c9e1b7', 'terminal.py': '37f3d2568ddeed73ce73ff663a9a554daeb194c382e57b76a4c2fef4945b1370', 'risk.py': '9a8d97c58b31da6baef0cf6c2f2bb5d0629daea93c816ee17068bade41a73296', 'native_scan_contract.py': '8d945fd446e0f098664fb2f4211c8c85e8eae2867b574cf0734a368dc2d00031', 'ppo_policy_core.py': 'c129646066677f9b994981817d09c2a6cc7cdebce419a53e061f9c5bb3069cee'}
    if payload['files']!=expected:raise ValueError('Wrong parent runtime identity')
    model=Model()
    # Preserve actor and exploration. The new reward requires a fresh value function.
    state=payload['model']
    actor={name:value for name,value in state.items() if name.startswith('actor.') or name=='logstd'}
    missing,unexpected=model.load_state_dict(actor,strict=False)
    if unexpected or any(not name.startswith('critic.') for name in missing):
        raise ValueError('Unexpected actor migration')
    return model
