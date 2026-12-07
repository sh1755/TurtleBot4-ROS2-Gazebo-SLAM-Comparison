# Student lab — SLAM comparison (90–120 minutes)

**Learning outcomes:** identify the role of odometry, LiDAR, TF and maps; distinguish incremental scan matching from graph optimization; compare map quality; localize in a known map.

1. Build and launch Graph-SLAM; identify `/scan`, `/odom`, `/map`, `/tf`, `/clock` using ROS CLI. Undock and drive slowly around the same route. Record and save map.
2. Restart with odometry baseline; repeat the same route and save map. Inspect doubled walls or drift if present.
3. Restart with ICP; repeat and record. Compare alignment residuals and rejected scans. Try changing `scan_stride` or `range_cap` in the mapper launch/node parameters after the baseline run. Explain what happens to compute time and map detail.
4. Compare actual runs with `python3 scripts/compare.py odom icp graph`. Report differences in route duration, map resolution and coverage. Do not report RMSE against odometry as ground-truth accuracy.
5. Start AMCL with the saved graph map. Set initial pose; observe particles. Send Nav2 goals in known free space. Explain localization versus SLAM.
6. Optional camera: view RGB images using rqt; explain how visual SLAM would use image features and why the current mapping algorithms do not use them.

## Evidence to submit

Three map images, three trajectory plots, recorded CSV, a screenshot of AMCL localization, and a short discussion of limitations. For each mapping run record model, world, spawn, map resolution, duration, control method and route description. Use separate run directories for repeats, e.g. `odom_2` (pass the name consistently to mapper, recorder and save_map scripts).

| Run | Known area (m²) | Estimated path length (m) | Start/end estimated separation (m) | Observation |
|---|---:|---:|---:|---|
| Odometry | | | | |
| ICP | | | | |
| Graph | | | | |

**Reflection:** Why does odometry drift? Why is a straight wall ambiguous for ICP? What does loop closure fix? Why does AMCL require a map? Why does a bigger mapped area not necessarily mean a better map?
