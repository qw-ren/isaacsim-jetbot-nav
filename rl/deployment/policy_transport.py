"""Bounded action hold: model cadence in simulation time, transport in wall time."""
import math


class PolicyHold:
    def __init__(self, period_sim_s=.2, max_hold_sim_s=.25, max_hold_wall_s=2., clock_stall_wall_s=.5):
        self.period_sim_s=period_sim_s
        self.max_hold_sim_s=max_hold_sim_s
        self.max_hold_wall_s=max_hold_wall_s
        self.clock_stall_wall_s=clock_stall_wall_s
        self.last_sim=None
        self.last_advance_wall=None
        self.clock_fault=None
        self.invalidate()

    def invalidate(self):
        self.value=None
        self.computed_sim=None
        self.computed_wall=None

    def observe_clock(self,sim,wall):
        if not all(math.isfinite(x) for x in (sim,wall)) or sim<=0:
            raise ValueError('waiting for valid simulation clock')
        if self.clock_fault:
            raise ValueError(self.clock_fault)
        if self.last_sim is not None and sim<self.last_sim-1e-6:
            self.clock_fault='simulation clock reversed; restart policy'
            self.invalidate()
            raise ValueError(self.clock_fault)
        if self.last_sim is None or sim>self.last_sim+1e-9:
            self.last_advance_wall=wall
        self.last_sim=sim
        if wall-self.last_advance_wall>self.clock_stall_wall_s:
            self.invalidate()
            raise ValueError('simulation clock stopped advancing')

    def due(self,sim):
        return self.computed_sim is None or sim-self.computed_sim>=self.period_sim_s-1e-9

    def store(self,value,sim,wall):
        if len(value)!=2 or not all(math.isfinite(x) for x in (*value,sim,wall)):
            raise ValueError('nonfinite computed proposal')
        self.value=tuple(float(x) for x in value)
        self.computed_sim=sim
        self.computed_wall=wall

    def output(self,sim,wall):
        if self.value is None:
            raise ValueError('waiting for computed proposal')
        if not -.025<=sim-self.computed_sim<=self.max_hold_sim_s:
            self.invalidate()
            raise ValueError('computed proposal simulation age exceeded')
        if not 0<=wall-self.computed_wall<=self.max_hold_wall_s:
            self.invalidate()
            raise ValueError('computed proposal wall age exceeded')
        return self.value,self.computed_sim
