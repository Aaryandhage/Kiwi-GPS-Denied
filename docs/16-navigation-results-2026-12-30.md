# 16. Navigation tests (simulation): 29 and 30 December 2026

Planner: basic MPPI with a live depth map (2D grid, 0.15 m cells), no global planner. Maximum speed 2.5 m/s.
Settings unless stated: `mppi_rcol` 0.6, `min_clear_pass` 0.6, `map_range` 8, height 1.5 m, goal (14, 0).

Videos and full result files: https://drive.google.com/drive/folders/1BvJbP89pYFCxcwIIORWLSa8ES1GNNC6F

## Single-tree world (`iris_arducopter_mppi_test_single.world`)

| Date | Tag | `stop_decel` | Result | Closest (m) | Path (m) | Time (s) | Final error (m) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 29 Dec | T1 run 1 | 0.7 | PASS | 1.23 | 14.53 | 10.0 | 0.03 |
| 29 Dec | T1 run 2 | 0.7 | PASS | 1.06 | 19.15 | 17.6 | 0.04 |

T1 run 2 took a longer path. The log suggests the drone overshot the goal and came back (see the T2 finding below).

## Two-tree world (`iris_arducopter_mppi_test_two_trees.world`)

Tree A at (5, 0.6), tree B at (9, -0.6), staggered so a straight line touches both.

| Date | Tag | `stop_decel` | Result | Closest (m) | Path (m) | Time (s) | Final error (m) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 30 Dec | T2_v2.5_r1 | 0.7 | FAIL (abort: past the goal, 17.0 m from start) | 1.29 | 17.81 | 17 | not reached |
| 30 Dec | T2_v2.5_dec0.4_r1 | 0.4 | PASS | 1.34 | 18.28 | 16.1 | 0.07 |

Both runs detected the trees at about 4.4 m and moved sideways at once. MPPI took 8 to 13 ms per step (max 20 ms).

## Finding: overshoot after a wide dodge

In the failed run the drone swung out to y = -2.5 m at about 2.4 m/s, then had to turn back toward the goal.
It reached the goal's x position 1.75 m to the side, still at 1.57 m/s, and flew past. The speed cap
`sqrt(2 * stop_decel * distance)` limits speed but not direction, so a fast drone with a sideways offset turns in a wide arc.
`stop_decel` 0.4 slows it earlier and the run passed. This is one run. Three repeats of T1 and T2 with 0.4 are next.

## RViz view

`viz:=true` shows the flown path (blue), the straight line to the goal (dashed white), the map cells (red),
the true obstacles (grey, scoring only), the tried paths and the left and right alternatives.
RViz needs MarkerArray topic `/nav/viz` with Durability Volatile and Fixed Frame `map`. It only shows data while a flight runs.

## Videos

Today's videos are in the Drive folder above. File list: see the table below (to be filled with the exact file names).

| Video file | What it shows |
| --- | --- |
| (to add) | T2 two-tree flight with RViz, `stop_decel` 0.7 (FAIL, overshoot) |
| (to add) | T2 two-tree flight with RViz, `stop_decel` 0.4 (PASS) |
