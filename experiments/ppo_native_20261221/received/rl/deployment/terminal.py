"""Final approach in chassis coordinates. All outputs still go through the gate."""
import math
import numpy as np
from .risk import predicted

class Terminal:
    def __init__(self):
        self.active=False
        self.mode='ppo'
        self.goal=None

    def decide(self,history,obs,path,pose,yaw):
        goal=np.asarray(path[-1],float)
        if self.goal is not None and np.linalg.norm(goal-self.goal)>.05:self.active=False
        self.goal=goal.copy()
        delta=goal-pose[:2]
        distance=float(np.linalg.norm(delta))
        remaining=history.remaining
        if not np.isfinite([distance,remaining,yaw,*pose]).all():raise ValueError('Invalid terminal input')
        radius=.70 if self.active else .60
        if max(distance,remaining)>radius:
            self.active=False
            self.mode='ppo'
            return None
        if distance<=.05:
            error=math.remainder(yaw-pose[2],2*math.pi)
            self.active=True
            self.mode='done' if abs(error)<=.05 else 'align_yaw'
            return (0.,0. if self.mode=='done' else float(np.clip(2*error,-.45,.45)))
        bearing=math.remainder(math.atan2(delta[1],delta[0])-pose[2],2*math.pi)
        c,s=math.cos(bearing),math.sin(bearing)
        along,lateral=(history.points@np.array([[c,-s],[s,c]])).T
        clearance=np.hypot(along-np.clip(along,0,distance),lateral)
        if clearance.min()<=.42:
            self.active=False
            self.mode='ppo_obstructed'
            return None
        angles=-np.pi+(np.arange(72)+.5)*np.pi/36
        toward=np.abs((angles-bearing+np.pi)%(2*np.pi)-np.pi)<np.pi/4
        known=obs[72:144]>=1.-1e-6
        turn=float(np.clip(2.2*bearing,-.55,.55))
        if np.count_nonzero(known & toward)*2<np.count_nonzero(toward):
            self.mode='wait_scan'
            return (0.,turn if abs(bearing)>.15 else 0.)
        self.active=True
        speed=min(.22,.9*distance)*max(0.,1-abs(bearing)/.55)
        if predicted(history.points,speed,turn)<.40:
            self.mode='wait_gate'
            return (0.,0.)
        self.mode='approach'
        return (float(speed),turn)
