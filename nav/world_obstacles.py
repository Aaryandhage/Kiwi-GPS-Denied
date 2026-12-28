"""
world_obstacles.py - read the obstacles out of a Gazebo world file (SDF), as 2D points.

Used for the "known map" test of the planners (no mapping errors, so the planner is judged alone).
It slices the world at the flight height: every obstacle whose body overlaps the height band
[height - band, height + band] becomes a set of points (cell centres) on a 0.1 m grid.

Handles box, cylinder and sphere collisions with yaw-only rotations (all shapes in our world).
Included models are read only if listed in `include_models` (the ground, floor and the drone are skipped).
Included models are read from their VISUALS: the landmarks have no collision, so the drone could fly through
them, but the depth camera still sees them, so a planner working from depth must treat them as obstacles.
No ROS needed.
"""
import math
import os
import xml.etree.ElementTree as ET

import numpy as np


def _pose(el):
    """(x, y, z, yaw) from a <pose> child, or zeros. Roll and pitch must be 0."""
    p = el.find('pose') if el is not None else None
    if p is None or not p.text:
        return 0.0, 0.0, 0.0, 0.0
    v = [float(t) for t in p.text.split()]
    v += [0.0] * (6 - len(v))
    if abs(v[3]) > 1e-6 or abs(v[4]) > 1e-6:
        raise ValueError('roll/pitch rotations are not supported')
    return v[0], v[1], v[2], v[5]


def _compose(a, b):
    """Pose a, then pose b expressed in a's frame."""
    ax, ay, az, ayaw = a
    bx, by, bz, byaw = b
    c, s = math.cos(ayaw), math.sin(ayaw)
    return (ax + c * bx - s * by, ay + s * bx + c * by, az + bz, ayaw + byaw)


def _footprint(geom, pose, lo, hi, res):
    """Cell-centre points of one shape's footprint inside the height band, or None if it misses the band."""
    x, y, z, yaw = pose
    box, cyl, sph = geom.find('box'), geom.find('cylinder'), geom.find('sphere')
    if box is not None:
        sx, sy, sz = [float(t) for t in box.find('size').text.split()]
        if z + sz / 2 < lo or z - sz / 2 > hi:
            return None
        hx, hy, kind, r = sx / 2, sy / 2, 'box', 0.0
    elif cyl is not None:
        r, ln = float(cyl.find('radius').text), float(cyl.find('length').text)
        if z + ln / 2 < lo or z - ln / 2 > hi:
            return None
        hx = hy = r
        kind = 'cyl'
    elif sph is not None:
        r0 = float(sph.find('radius').text)
        if z + r0 < lo or z - r0 > hi:
            return None
        dz = 0.0 if lo <= z <= hi else min(abs(lo - z), abs(hi - z))
        r = math.sqrt(max(r0 * r0 - dz * dz, 0.0))
        hx = hy = r
        kind = 'cyl'
    else:
        return None
    ext = math.hypot(hx, hy) + res
    xs = np.arange(math.floor((x - ext) / res) * res, x + ext + res, res)
    ys = np.arange(math.floor((y - ext) / res) * res, y + ext + res, res)
    gx, gy = np.meshgrid(xs, ys)
    dx, dy = gx - x, gy - y
    c, s = math.cos(-yaw), math.sin(-yaw)
    lx, ly = c * dx - s * dy, s * dx + c * dy          # into the shape's own axes
    inside = (np.abs(lx) <= hx) & (np.abs(ly) <= hy) if kind == 'box' else (lx * lx + ly * ly <= r * r)
    return np.stack([gx[inside], gy[inside]], axis=1)


def _collisions(model_el, base, tag='collision'):
    for link in model_el.findall('link'):
        lp = _compose(_compose(base, _pose(model_el)), _pose(link))
        for col in link.findall(tag):
            geom = col.find('geometry')
            if geom is not None:
                yield geom, _compose(lp, _pose(col))


def load_obstacles(world_file, models_dir, height=1.5, band=0.25, res=0.1,
                   include_models=('icp_landmarks',), ignore=()):
    """Return (points Nx2, names). `ignore` is a list of model names to leave out."""
    root = ET.parse(world_file).getroot()
    world = root.find('world')
    lo, hi = height - band, height + band
    pts, names = [], []
    jobs = []
    for m in world.findall('model'):
        if m.get('name') not in ignore:
            jobs.append((m, (0.0, 0.0, 0.0, 0.0), m.get('name'), 'collision'))
    for inc in world.findall('include'):
        uri = (inc.findtext('uri') or '').replace('model://', '')
        if uri in include_models and uri not in ignore:
            mf = os.path.join(models_dir, uri, 'model.sdf')
            jobs.append((ET.parse(mf).getroot().find('model'), _pose(inc), uri, 'visual'))
    for model_el, base, name, tag in jobs:
        n = 0
        for geom, pose in _collisions(model_el, base, tag):
            f = _footprint(geom, pose, lo, hi, res)
            if f is not None and len(f):
                pts.append(f)
                n += 1
        if n:
            names.append(f'{name} ({n} parts)')
    if not pts:
        return np.zeros((0, 2)), names
    allp = np.unique(np.round(np.vstack(pts) / res).astype(np.int64), axis=0) * res
    return allp.astype(np.float64), names
