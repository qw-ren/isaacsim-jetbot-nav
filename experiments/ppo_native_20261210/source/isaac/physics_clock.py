"""Monotonic elapsed time from actual PhysX step callbacks, independent of UI timeline."""
import math


class PhysicsClock:
    def __init__(self):
        self.seconds = 0.
        self.steps = 0
        self.error = None

    def on_step(self, dt):
        # Never raise through the native callback boundary.
        try:
            dt = float(dt)
            if not math.isfinite(dt) or dt <= 0:
                raise ValueError('Nonpositive/nonfinite physics timestep: '+repr(dt))
            self.seconds += dt
            self.steps += 1
        except Exception as exc:
            self.error = str(exc)
