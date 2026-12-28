"""
depth_mapper.py - builds an obstacle map of an UNKNOWN world from the depth camera, as the drone flies.

No ROS here (numpy only). The node gives it each depth image plus the drone pose from VIO.

How it works:
  1. Take every 8th pixel of the depth image. Turn each into a 3D point in the camera frame
     (Gazebo camera: x forward, y left, z up; depth is the distance along x).
  2. Move the point into the drone frame (in Gazebo the camera sits at the drone centre, 0.10 m to the left),
     then into the local frame with the VIO pose (position + full attitude).
  3. Keep only points at flight height (a slice +/- band). The floor and the ceiling are not obstacles.
  4. Count the points in a 2D grid of 0.15 m cells. A cell is "occupied" once it has been seen in
     `hits_needed` different images (removes one-off errors).
  5. Cells stay occupied after they leave the camera view, so the drone remembers what it has passed.
     Free space is never cleared (fine for a static world; a moving obstacle leaves a ghost).

The map starts empty: everything unseen is treated as free. Not a cost map: no inflation, no cost layers.
"""
import math

import numpy as np


def quat_to_matrix(x, y, z, w):
    n = x * x + y * y + z * z + w * w
    if n < 1e-12:
        return np.eye(3)
    s = 2.0 / n
    return np.array([
        [1 - s * (y * y + z * z), s * (x * y - z * w), s * (x * z + y * w)],
        [s * (x * y + z * w), 1 - s * (x * x + z * z), s * (y * z - x * w)],
        [s * (x * z - y * w), s * (y * z + x * w), 1 - s * (x * x + y * y)]])


class DepthMap:
    def __init__(self, res=0.15, half=60.0, hits_needed=2, radius=12.0, cam_xyz=(0.0, 0.10, 0.0),
                 fov=1.05, stride=8, min_range=0.6, max_range=8.0, band=0.3):
        self.res, self.half, self.hits_needed, self.radius = res, half, hits_needed, radius
        self.cam = np.asarray(cam_xyz, float)
        self.fov, self.stride = fov, stride
        self.min_range, self.max_range, self.band = min_range, max_range, band
        n = int(2 * half / res)
        self.n = n
        self.seen = np.zeros((n, n), np.uint8)       # how many images saw something in this cell
        self.n_images = 0
        self._ray_cache = None

    def _rays(self, h, w):
        """Unit-depth rays in the camera frame (x forward, y left, z up) for the sampled pixels."""
        key = (h, w, self.stride, self.fov)
        if self._ray_cache and self._ray_cache[0] == key:
            return self._ray_cache[1]
        f = (w / 2.0) / math.tan(self.fov / 2.0)
        u = np.arange(self.stride // 2, w, self.stride)
        v = np.arange(self.stride // 2, h, self.stride)
        uu, vv = np.meshgrid(u, v)
        ray = np.stack([np.ones_like(uu, float), -(uu - w / 2.0) / f, -(vv - h / 2.0) / f], axis=-1)
        self._ray_cache = (key, (ray.reshape(-1, 3), vv.reshape(-1), uu.reshape(-1)))
        return self._ray_cache[1]

    def integrate(self, depth, pos, R, z_center):
        """Add one depth image. depth: HxW float metres. pos: drone position (local frame).
        R: 3x3 rotation, drone frame -> local frame. z_center: local height of the slice (flight height).
        Returns the number of points that fell in the slice."""
        h, w = depth.shape
        ray, vv, uu = self._rays(h, w)
        d = depth[vv, uu].astype(np.float64)
        ok = np.isfinite(d) & (d >= self.min_range) & (d <= self.max_range)
        pc = ray[ok] * d[ok, None]                           # camera frame
        pl = (R @ (pc + self.cam).T).T + np.asarray(pos, float)   # local frame
        keep = np.abs(pl[:, 2] - z_center) <= self.band
        pl = pl[keep]
        self.n_images += 1
        if not len(pl):
            return 0
        ij = np.floor((pl[:, :2] + self.half) / self.res).astype(np.int64)
        inb = (ij >= 0).all(1) & (ij < self.n).all(1)
        ij = np.unique(ij[inb], axis=0)                      # one count per image per cell
        self.seen[ij[:, 0], ij[:, 1]] = np.minimum(self.seen[ij[:, 0], ij[:, 1]] + 1, 250)
        return int(keep.sum())

    def points(self, center):
        """Centres of the occupied cells within `radius` of `center` (x, y). Shape (N, 2)."""
        cx, cy = center
        i0 = max(0, int((cx - self.radius + self.half) / self.res))
        i1 = min(self.n, int((cx + self.radius + self.half) / self.res) + 1)
        j0 = max(0, int((cy - self.radius + self.half) / self.res))
        j1 = min(self.n, int((cy + self.radius + self.half) / self.res) + 1)
        sub = self.seen[i0:i1, j0:j1] >= self.hits_needed
        ii, jj = np.nonzero(sub)
        xy = np.stack([(ii + i0 + 0.5) * self.res - self.half, (jj + j0 + 0.5) * self.res - self.half], axis=1)
        if not len(xy):
            return xy
        return xy[np.hypot(xy[:, 0] - cx, xy[:, 1] - cy) <= self.radius]

    def n_occupied(self):
        return int((self.seen >= self.hits_needed).sum())
