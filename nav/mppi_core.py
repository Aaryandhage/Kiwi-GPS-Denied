"""
mppi_core.py - basic (vanilla) MPPI for the drone, in 2D at a fixed flight height. No ROS, only numpy/scipy.

MPPI = Model Predictive Path Integral control. Every cycle:
  1. Take the best plan so far (U, a list of future accelerations).
  2. Make K noisy copies of it.
  3. Fly each copy forward T steps in a simple model of the drone (point mass, speed and acceleration limits).
  4. Give each copy a cost (far from goal, close to obstacles, too fast or slow, big accelerations).
  5. Average the copies, giving low-cost ones much more weight. That is the new plan.
  6. Send the first part of the plan as a velocity command. Repeat next cycle.

Obstacles are 2D points (no cost map, no inflation layer). The clearance cost is the distance from each
predicted position to the nearest obstacle point, found with a KD-tree.

This is the "vanilla" version: Gaussian noise, no smoothing term, no special tricks. Variants come later.
"""
import time

import numpy as np
from scipy.spatial import cKDTree


class Mppi:
    def __init__(self, v_max=0.4, a_max=1.0, K=1000, T=25, dt=0.1, sigma=0.8, lam=0.5,
                 r_col=0.40, r_safe=1.1, w_goal=2.0, w_term=8.0, w_obs=12.0, w_vel=1.0, w_u=0.05,
                 col_cost=100.0, cmd_steps=2, seed=None):
        self.v_max, self.a_max = v_max, a_max
        self.K, self.T, self.dt, self.sigma, self.lam = K, T, dt, sigma, lam
        self.r_col, self.r_safe = r_col, r_safe
        self.w_goal, self.w_term, self.w_obs, self.w_vel, self.w_u = w_goal, w_term, w_obs, w_vel, w_u
        self.col_cost, self.cmd_steps = col_cost, cmd_steps
        self.rng = np.random.default_rng(seed)
        self.U = np.zeros((T, 2))            # planned accelerations
        self.tree = None
        self.n_obs = 0
        self.stats = {}
        self.keep_viz, self.viz_n = False, 30     # keep some sample paths for drawing (RViz); off by default
        self.viz = None

    def set_obstacles(self, pts):
        pts = np.asarray(pts, dtype=np.float64).reshape(-1, 2)
        self.n_obs = len(pts)
        self.tree = cKDTree(pts) if len(pts) else None

    def clearance(self, xy):
        """Distance from points (N, 2) to the nearest obstacle point. Large if there are none."""
        if self.tree is None:
            return np.full(len(xy), 99.0)
        return self.tree.query(xy, workers=1)[0]

    def step(self, p, v, goal, v_des=None):
        """One MPPI cycle. p, v, goal: (x, y). Returns the velocity command (vx, vy)."""
        t0 = time.perf_counter()
        p, v, goal = np.asarray(p, float), np.asarray(v, float), np.asarray(goal, float)
        K, T, dt = self.K, self.T, self.dt
        dist0 = float(np.linalg.norm(goal - p))
        if v_des is None:
            v_des = min(self.v_max, 0.6 * dist0)

        eps = self.rng.normal(0.0, self.sigma, size=(K, T, 2))
        eps[0] = 0.0                                          # keep the unchanged plan as one sample
        A = np.clip(self.U[None] + eps, -self.a_max, self.a_max)

        P = np.empty((K, T, 2))
        V = np.empty((K, T, 2))
        pk = np.tile(p, (K, 1))
        vk = np.tile(v, (K, 1))
        for t in range(T):
            vk = vk + A[:, t] * dt
            sp = np.linalg.norm(vk, axis=1, keepdims=True)
            vk = vk * np.minimum(1.0, self.v_max / np.maximum(sp, 1e-9))
            pk = pk + vk * dt
            P[:, t], V[:, t] = pk, vk

        d_goal = np.linalg.norm(P - goal, axis=2)                          # K x T
        speed = np.linalg.norm(V, axis=2)
        clr = self.clearance(P.reshape(-1, 2)).reshape(K, T)
        soft = np.clip(self.r_safe - clr, 0.0, None)
        S = (self.w_goal * d_goal * dt).sum(1)
        S += self.w_term * d_goal[:, -1]
        S += (self.w_vel * (speed - v_des) ** 2 * dt).sum(1)
        S += (self.w_u * (A ** 2).sum(2) * dt).sum(1)
        S += (self.w_obs * soft ** 2 * dt).sum(1)
        S += self.col_cost * (clr < self.r_col).sum(1)

        w = np.exp(-(S - S.min()) / self.lam)
        w /= w.sum()
        ess = 1.0 / float((w ** 2).sum())                                   # how many samples really count
        self.U = np.clip(self.U + (w[:, None, None] * eps).sum(0), -self.a_max, self.a_max)

        if self.keep_viz:                                   # a few of the tried paths, the best one, and the chosen plan
            idx = self.rng.choice(K, size=min(self.viz_n, K), replace=False)
            plan, vp, pp = np.empty((T, 2)), v.copy(), p.copy()
            for t in range(T):
                vp = vp + self.U[t] * dt
                sp = np.linalg.norm(vp)
                if sp > self.v_max:
                    vp = vp * (self.v_max / sp)
                pp = pp + vp * dt
                plan[t] = pp
            g = goal - p
            gn = np.array([-g[1], g[0]]) / max(float(np.linalg.norm(g)), 1e-9)      # left of the direction to the goal
            side = (P[:, -1] - p) @ gn
            alt = {}
            for name, m in (('left', side > 0.3), ('right', side < -0.3)):          # best try that ends on each side
                if m.any():
                    k = int(np.flatnonzero(m)[np.argmin(S[m])])
                    alt[name] = (P[k].copy(), float(S[k]))
            self.viz = dict(paths=P[idx].copy(), cost=S[idx].copy(), best=P[int(np.argmin(S))].copy(),
                            plan=plan, start=p.copy(), alt=alt)

        # command: the velocity the plan reaches a little ahead (the drone lags behind its commands)
        vc, pc = v.copy(), p.copy()
        for t in range(self.cmd_steps):
            vc = vc + self.U[t] * dt
            sp = np.linalg.norm(vc)
            if sp > self.v_max:
                vc *= self.v_max / sp
            pc = pc + vc * dt
        self.U = np.vstack([self.U[1:], np.zeros((1, 2))])                 # shift the plan one step
        self.stats = dict(ms=(time.perf_counter() - t0) * 1e3, ess=ess, best=float(S.min()),
                          colliding=float((clr < self.r_col).any(1).mean()))
        return float(vc[0]), float(vc[1])
