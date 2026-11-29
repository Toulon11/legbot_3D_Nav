"""One stop-admission policy for native backtracking and old route prefixes."""
import numpy as np


class MaximumProgress:
    def __init__(self, stop_check, minimum_ground=None, history=None):
        self.stop_check=stop_check
        self.minimum_ground=minimum_ground
        self.history=history or {}

    def accepts(self, point, complete=False):
        if self.stop_check is None:return False
        if not complete and self.minimum_ground is not None and point[2]<self.minimum_ground-1e-7:
            return False
        ready,revision=self.stop_check(point)
        if not ready:return False
        if complete:return True
        physical=tuple(np.round(point,3))
        return self.history.get(physical)!=revision and (len(self.history)<64 or physical in self.history)
