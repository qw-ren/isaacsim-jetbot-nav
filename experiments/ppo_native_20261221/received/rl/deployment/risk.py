import numpy as np

def arc_minimum(points,v,w):
    t=np.linspace(0,1.5,16)
    path=np.c_[v*t,np.zeros_like(t)] if abs(w)<1e-6 else np.c_[v/w*np.sin(w*t),v/w*(1-np.cos(w*t))]
    return float(np.linalg.norm(points[:,None,:]-path[None,:,:],axis=2).min())


def predicted(points,v,w):
    if len(points)<5:raise ValueError('SCAN_EMPTY')
    return arc_minimum(points,v,w)
