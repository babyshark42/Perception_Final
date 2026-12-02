# mppi_static — 2026-12-01 16:20–16:37

Parameters: inflation 0.20 / cost_scaling 10, xy_goal_tolerance 0.15,
`extra_params:=config/nav2/mppi_narrow.yaml` (ObstaclesCritic margin 0.03, repulsion 0.5, critical 10).
Box in leg 1 at x ≈ 1.2–1.4 m.

- Runs 1–9 kept: 9/9 SUCCEEDED, t_total 39.2 ± 3.9 s, min_front 0.30 ± 0.02 m.
- Run 10 excluded (user decision): note "add object" = different condition
  (4 recoveries, path 5.49 m). Kept in `excluded/` for the record.
- Leg 2: robot drives ~13–16 cm right of the corridor centre (x ≈ 2.51 vs 2.65) —
  likely the global path hugging the inner side after inflation was reduced to 0.20.
- Runs 2, 3: 2–3 recoveries (costmap clearing) while passing the box, still succeeded.

**Update (report, option B):** run 10 is INCLUDED in the report statistics (10 runs, 10/10), noted as having an extra object.
