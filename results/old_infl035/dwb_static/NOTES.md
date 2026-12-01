# dwb_static — 2026-12-01 14:20–14:35

Parameters: commit 66deff9 (xy_goal_tolerance 0.10, DWB min_speed_xy 0 / min_speed_theta 0).
Kept as the final 1.3 DWB result (user decision), even though the parameters changed afterwards.

| run | note |
|---|---|
| 2 | 110 s: stalled 11 cm before the goal (DWB commanded 0.008 m/s, wheels did not move) until recoveries; not a network problem in the data |
| 9 | TIMEOUT. Clear plastic bottle as obstacle — LiDAR barely sees it, robot pushed it (min_front 0.12–0.17 m for ~50 s); same stall at the goal |

After this run: xy_goal_tolerance 0.10 -> 0.15, DWB min_speed_xy 0.03 / min_speed_theta 0.2
(applies to every later test, both controllers).

**Superseded (2026-12-01 ~15:40):** inflation 0.35 -> 0.20 (MPPI could not pass the box in the
77 cm corridor). DWB static is re-run with the new parameters into results/dwb_static/.
This folder is kept only as a record (inflation 0.35, goal tolerance 0.10).
