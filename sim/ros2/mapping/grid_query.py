"""Planner-side API for the planning grid saved by map_node.py (plan_grid.npz): 2 cm cells, state (free / occupied / unknown) and distance to the nearest known obstacle.
    g = PlanGrid("plan_grid.npz"); g.clearance(P) -> metres (floor included); g.state(P) -> 0 free, 1 occupied, 2 unknown / outside; g.is_safe(P, radius) -> bool (known free AND farther than radius from every obstacle)
A planner (MoveIt / cuMotion collision world, or a simple sampling check) treats unknown as not allowed."""
import numpy as np
class PlanGrid:
    def __init__(self, path):
        d = np.load(path); self.occ, self.free, self.esdf = d["occ"], d["free"], d["esdf"].astype(np.float32); self.o, self.r = d["origin"], float(d["res"]); self.n = np.array(self.occ.shape)
    def _idx(self, P):
        P = np.atleast_2d(P); ix = np.floor((P - self.o) / self.r).astype(int); ok = (ix >= 0).all(1) & (ix < self.n).all(1); return np.clip(ix, 0, self.n - 1), ok
    def state(self, P):
        ix, ok = self._idx(P); t = tuple(ix.T); s = np.full(len(ix), 2); s[self.free[t]] = 0; s[self.occ[t]] = 1; s[~ok] = 2; return s
    def clearance(self, P):
        ix, ok = self._idx(P); d = np.minimum(self.esdf[tuple(ix.T)], np.atleast_2d(P)[:, 2]); d[~ok] = np.nan; return d
    def is_safe(self, P, radius):
        c = self.clearance(P); return (self.state(P) == 0) & (c > radius)
