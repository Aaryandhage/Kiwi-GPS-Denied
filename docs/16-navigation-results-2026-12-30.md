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

| Time | Run | `stop_decel` | Result | Closest (m) | Path (m) | Time (s) | Final error (m) | Max speed (m/s) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 16:23 | T2 run 1 | 0.7 | FAIL (past the goal, aborted) | 1.20 | 17.63 | 19.3 | not reached | 2.43 |
| 16:25 | T2 run 2 | 0.7 | FAIL (past the goal, 17.0 m from start) | 1.29 | 17.81 | 17 | not reached | 2.42 |
| 18:37 | T2 dec0.4 run 1 | 0.4 | PASS | 1.34 | 18.28 | 16.1 | 0.07 | 2.32 |
| 18:43 | T2 dec0.4 run 2 | 0.4 | PASS | 1.25 | 18.22 | 16.2 | 0.05 | 2.34 |
| 18:50 | T2 dec0.4 run 3 | 0.4 | PASS | 1.31 | 19.33 | 17.2 | 0.04 | 2.33 |

Result: with `stop_decel` 0.7 the drone failed both times. With 0.4 it passed 3 of 3, with at least 1.25 m clearance.
(The 16:23 and 16:25 rows are from the results file and the console log. Their numbers differ slightly, so they are two separate flights.)

All runs detected the trees at about 4.4 m and moved sideways at once. MPPI took 8 to 13 ms per step (max 20 ms).

## Finding: overshoot after a wide dodge

In the failed run the drone swung out to y = -2.5 m at about 2.4 m/s, then had to turn back toward the goal.
It reached the goal's x position 1.75 m to the side, still at 1.57 m/s, and flew past. The speed cap
`sqrt(2 * stop_decel * distance)` limits speed but not direction, so a fast drone with a sideways offset turns in a wide arc.
`stop_decel` 0.4 slows it earlier and the run passed. Three repeats at 0.4 all passed. T1 repeats with 0.4 are next.

## RViz view

`viz:=true` shows the flown path (blue), the straight line to the goal (dashed white), the map cells (red),
the true obstacles (grey, scoring only), the tried paths and the left and right alternatives.
RViz needs MarkerArray topic `/nav/viz` with Durability Volatile and Fixed Frame `map`. It only shows data while a flight runs.

## Videos

Today's videos are in the Drive folder above. 

| Video file | What it shows |
| --- | --- |
| 2 trees failed test | T2 two-tree flight at 2.5 m/s with `stop_decel` 0.7. The drone detects both trees at 4.4 m and swings wide (about 2.5 m to the side). It then turns back too late, passes the goal with a 1.75 m sideways offset and aborts. FAIL. |
| rviz_2 trees correct | T2 two-tree flight at 2.5 m/s with `stop_decel` 0.4, screen-recorded with RViz. Shows the flown path (blue), the map cells (red), the true obstacles (grey) and the straight line to the goal. The drone dodges both trees and lands within 0.07 m of the goal. PASS. |
