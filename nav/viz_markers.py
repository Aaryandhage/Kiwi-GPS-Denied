#!/usr/bin/env python3
"""
viz_markers.py - builds the RViz markers for nav_mission.py (switch on with -p viz:=true).

Topic: /nav/viz  (visualization_msgs/MarkerArray, frame "map" = the MAVROS local frame, start = 0, 0)
Layers (each is its own namespace, so each can be turned on and off in RViz):
  candidates   a sample of the paths MPPI tried (green = good score, red = bad), 2.5 s ahead
  alt_left     the best path that passes on the LEFT (orange)   alt_right: best path on the RIGHT (magenta)
  plan         the path MPPI chose (thick cyan)
  straight     the straight line from the start to the goal (dashed white): the "no obstacle" path
  trail        where the drone has flown (blue)
  truth        the true obstacle cells from the world file (grey)    only if eval_world is given
  map          what the drone's own depth map holds (red)
  goal         the goal (green ball)
"""
import math

import numpy as np

try:
    from visualization_msgs.msg import Marker, MarkerArray
    from geometry_msgs.msg import Point
    from std_msgs.msg import ColorRGBA
except ImportError:      # lets the file be imported without ROS (tests)
    Marker = MarkerArray = Point = ColorRGBA = None


def _pt(x, y, z):
    p = Point()
    p.x, p.y, p.z = float(x), float(y), float(z)
    return p


def _col(r, g, b, a=1.0):
    c = ColorRGBA()
    c.r, c.g, c.b, c.a = float(r), float(g), float(b), float(a)
    return c


def _marker(ns, mid, kind, stamp, life=1.0):
    m = Marker()
    m.header.frame_id = 'map'
    m.header.stamp = stamp
    m.ns, m.id, m.type, m.action = ns, mid, kind, Marker.ADD
    m.pose.orientation.w = 1.0
    m.lifetime.sec = int(life)
    m.lifetime.nanosec = int((life - int(life)) * 1e9)
    return m


def _cubes(ns, pts, size, colour, z, stamp, thick=0.3):
    m = _marker(ns, 0, Marker.CUBE_LIST, stamp)
    m.scale.x = m.scale.y = float(size)
    m.scale.z = float(thick)
    m.color = colour
    m.points = [_pt(p[0], p[1], z) for p in pts]
    return m


def build(stamp, z, start, goal, viz, trail, truth_pts, map_pts, max_trail=1500):
    """viz = Mppi.viz (or None). All xy in the local frame. Returns a MarkerArray."""
    out = MarkerArray()
    if viz is not None:
        cost = np.asarray(viz['cost'])
        lo, hi = float(cost.min()), float(np.percentile(cost, 90)) if len(cost) > 1 else float(cost.max())
        for i, path in enumerate(viz['paths']):
            f = 0.0 if hi - lo < 1e-9 else min(1.0, max(0.0, (cost[i] - lo) / (hi - lo)))
            m = _marker('candidates', i, Marker.LINE_STRIP, stamp)
            m.scale.x = 0.03
            m.color = _col(f, 1.0 - f, 0.1, 0.45)
            m.points = [_pt(viz['start'][0], viz['start'][1], z)] + [_pt(q[0], q[1], z) for q in path]
            out.markers.append(m)
        for j, (name, rgb) in enumerate((('left', (1.0, 0.6, 0.0)), ('right', (0.9, 0.2, 0.9)))):
            if name in viz.get('alt', {}):                            # best path passing on each side of the obstacle
                m = _marker('alt_' + name, j, Marker.LINE_STRIP, stamp)
                m.scale.x = 0.07
                m.color = _col(*rgb, 0.9)
                m.points = [_pt(viz['start'][0], viz['start'][1], z)] + [_pt(q[0], q[1], z) for q in viz['alt'][name][0]]
                out.markers.append(m)
        m = _marker('plan', 0, Marker.LINE_STRIP, stamp)
        m.scale.x = 0.10
        m.color = _col(0.0, 0.85, 1.0, 1.0)
        m.points = [_pt(viz['start'][0], viz['start'][1], z)] + [_pt(q[0], q[1], z) for q in viz['plan']]
        out.markers.append(m)
    m = _marker('straight', 0, Marker.LINE_LIST, stamp)           # dashed: 0.4 m on, 0.3 m off
    m.scale.x = 0.04
    m.color = _col(1.0, 1.0, 1.0, 0.9)
    n = math.hypot(goal[0] - start[0], goal[1] - start[1])
    k = 0.0
    while n > 0 and k < n:
        a, b = k / n, min(k + 0.4, n) / n
        m.points += [_pt(start[0] + a * (goal[0] - start[0]), start[1] + a * (goal[1] - start[1]), z),
                     _pt(start[0] + b * (goal[0] - start[0]), start[1] + b * (goal[1] - start[1]), z)]
        k += 0.7
    out.markers.append(m)
    if len(trail) > 1:
        m = _marker('trail', 0, Marker.LINE_STRIP, stamp)
        m.scale.x = 0.07
        m.color = _col(0.15, 0.45, 1.0, 1.0)
        m.points = [_pt(p[0], p[1], z) for p in trail[-max_trail:]]
        out.markers.append(m)
    if truth_pts is not None and len(truth_pts):
        out.markers.append(_cubes('truth', truth_pts, 0.10, _col(0.6, 0.6, 0.6, 0.9), z, stamp))
    if map_pts is not None and len(map_pts):
        out.markers.append(_cubes('map', map_pts, 0.15, _col(1.0, 0.1, 0.1, 0.8), z, stamp))
    m = _marker('goal', 0, Marker.SPHERE, stamp)
    m.pose.position.x, m.pose.position.y, m.pose.position.z = float(goal[0]), float(goal[1]), float(z)
    m.scale.x = m.scale.y = m.scale.z = 0.4
    m.color = _col(0.1, 0.9, 0.2, 0.9)
    out.markers.append(m)
    return out
