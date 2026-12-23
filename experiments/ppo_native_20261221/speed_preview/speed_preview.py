"""Conservative proposal-side speed reduction, not a planner or gate replacement."""
import numpy as np

def preview(ranges, angle_min, angle_increment, range_min, range_max, v, w,
            clearance=.50, horizon=1.8):
    values=np.asarray(ranges,dtype=float)
    if not np.isfinite([angle_min,angle_increment,range_min,range_max,v,w,clearance,horizon]).all():
        raise ValueError('nonfinite preview input')
    if not (0<range_min<range_max and angle_increment!=0 and clearance>=.4 and horizon>=1.5):
        raise ValueError('invalid preview geometry or protection bounds')
    valid=np.isfinite(values)&(values>=range_min)&(values<=range_max)
    if values.ndim!=1 or np.count_nonzero(valid)<5:raise ValueError('insufficient real scan points')
    angles=angle_min+np.arange(values.size)*angle_increment
    points=np.c_[values[valid]*np.cos(angles[valid]),values[valid]*np.sin(angles[valid])]
    # Include the exact 16 samples used by the retained gate, plus a denser horizon.
    t=np.unique(np.r_[np.linspace(0,1.5,16),np.linspace(0,horizon,37)])
    def distance(speed):
        path=np.c_[speed*t,np.zeros_like(t)]if abs(w)<1e-6 else np.c_[speed/w*np.sin(w*t),speed/w*(1-np.cos(w*t))]
        return float(np.linalg.norm(points[:,None,:]-path[None,:,:],axis=2).min())
    raw=distance(v)
    if raw>=clearance:return (float(v),float(w)),dict(reduced=False,raw_clearance=raw,output_clearance=raw)
    # Feasibility is not assumed monotonic for curved paths. Search sampled speeds.
    for factor in np.linspace(.95,0,20):
        speed=v*factor;d=distance(speed)
        if d>=clearance:
            return (float(speed),float(w)),dict(reduced=True,raw_clearance=raw,output_clearance=d)
    # The robot is already inside the preview margin; allow only physical zero.
    return (0.,0.),dict(reduced=True,raw_clearance=raw,output_clearance=distance(0.),margin_unavailable=True)
