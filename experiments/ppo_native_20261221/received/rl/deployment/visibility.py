"""Conservative prefilter for simulation proposals. Never replaces mux or gate."""
import math
import numpy as np
from .risk import arc_minimum

def longest_gap(coverage):
    run=best=0
    for value in coverage:
        run=run+1 if value<.1 else 0
        best=max(best,run)
    return best

class Visibility:
    def __init__(self):
        self.frames=[]
        self.since=None
        self.last=None
        self.mode='reset'

    def limit(self,obs,points,pose,stamp,v,w):
        pose=np.asarray(pose,dtype=float)
        points=np.asarray(points,dtype=float)
        if (not np.isfinite([*pose,stamp,v,w]).all() or not np.isfinite(points).all()
                or len(points)<5 or not np.isfinite(obs).all()):
            raise ValueError('Invalid visibility inputs')
        if self.last is not None:
            t,p=self.last
            if not 0<stamp-t<=.45 or np.linalg.norm(pose[:2]-p[:2])>.55 or abs(math.remainder(pose[2]-p[2],2*math.pi))>.55:
                self.__init__()
                self.mode='discontinuity'
                return 0.,0.
        self.last=(stamp,pose.copy())
        c,s=np.cos(pose[2]),np.sin(pose[2])
        rot=np.array([[c,s],[-s,c]])
        # Retain only actual near hits, never the 5 m synthetic no-hit sentinel.
        near=points[np.sum(points**2,axis=1)<2.5**2]
        self.frames=[(t,p) for t,p in self.frames if stamp-t<=.8+1e-6]
        memory=[(p-pose[:2])@rot.T for _,p in self.frames if len(p)]
        self.frames.append((stamp,near@rot+pose[:2]))
        cov=obs[72:144]
        gap=longest_gap(cov[27:45])
        if gap>=4:
            if self.since is None:self.since=stamp
        else:self.since=None
        self.mode='clear'
        if self.since is not None:
            if max(cov[34:38])<.1 or stamp-self.since>=1.-1e-6:
                v=0.
                self.mode='blind_hold'
            else:
                v=min(v,.12)
                self.mode='blind_slow'
        if memory:
            old=np.vstack(memory)
            # Limit only based on remembered hits. Current returns still face the real gate.
            def safe(speed):
                # Memory is supplemental geometry, never a substitute for live scan validity.
                return float(arc_minimum(old,speed,w))>=.40
            if not safe(v):
                v=0.
                self.mode='memory_hold'
                if not safe(0.):w=0.
        return float(v),float(w)
