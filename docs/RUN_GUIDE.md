# TurtleBot4 — SLAM Algorithm Comparison Lab

A practical ROS 2 Humble / Gazebo Fortress project for Ubuntu 22.04. Use the official simulated **TurtleBot4 Standard** (2D LiDAR and RGB-D camera) with original Python mapping nodes. No physical robot required. The official robot model, Gazebo worlds, SLAM Toolbox and Nav2 are installed from upstream packages; they are not bundled inside this ZIP.

## Start here

1. Extract the ZIP and open a Bash terminal in `TurtleBot4_SLAM_Comparison`.
2. Exit any Python virtual environments and Conda environments (repeat `conda deactivate` if needed). Use the system Python supplied with Ubuntu and ROS. Do not install ROS Python dependencies into Conda.
3. Install ROS 2 Humble desktop if missing; see the links below. Then install the project dependencies and build.

```bash
bash scripts/install.sh
```

This script uses apt, not pip. If `ignition-fortress` cannot be found, follow the official [Gazebo Fortress installation instructions](https://gazebosim.org/docs/fortress/install_ubuntu/) to configure the OSRF package repository, then retry. If apt reports unresolved NVIDIA DKMS packages, do not purge GPU drivers or kernels just for this lab; resolve the system package issue separately with your administrator. `bash scripts/build.sh` can be used when the listed dependencies are already installed.

## Experiment A — Graph-SLAM (start with this)

Terminal 1 (leave running):

```bash
bash scripts/sim.sh graph depot
```

Wait for Gazebo and RViz. Press Play if paused. If the robot is docked, undock in a second terminal:

```bash
source scripts/env.sh
ros2 action send_goal /undock irobot_create_msgs/action/Undock '{}'
```

Check Gazebo and wait for the action result before driving. If already undocked, skip this action. See `/dock_status` if available. Terminal 2 (or new terminal):

```bash
bash scripts/check.sh
bash scripts/record.sh graph
```

Terminal 3: use **one** control mode only. For manual driving:

```bash
source scripts/env.sh
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Use `i` forward, `,` backward, `j` left turn, `l` right turn, `k` stop. Reduce speed using `z`. Alternatively, use the slow reactive demo (after undocking, with clear space):

```bash
bash scripts/explore.sh 120
```

The automatic driver uses a simple front/side LiDAR threshold. It is not a complete collision-avoidance system, does not guarantee clearance, and may get stuck in corners. Supervise it and stop immediately if the robot approaches an obstacle. Use it only in simulation. Do not run Nav2 and the demo driver or keyboard control simultaneously.

Terminal 4, when the map is visible (keep Gazebo and the SLAM node running):

```bash
bash scripts/save_map.sh graph
```

Stop the recorder (Ctrl+C) to finalize `results/graph/summary.json`. Stop all experiment terminals before starting another mode. Keep the saved map for AMCL.

## Experiment B — Odometry-only baseline

Restart the same world; use the same model, starting location, route and duration as closely as possible. This is **not SLAM**: it builds a LiDAR map from odometry without pose correction.

```bash
# Terminal 1
bash scripts/sim.sh odom depot
# Terminal 2
bash scripts/mapper.sh odom odom
# Terminal 3
bash scripts/record.sh odom
# Terminal 4, after undocking
bash scripts/explore.sh 120
# Terminal 5, after mapping
bash scripts/save_map.sh odom
```

For RViz with this custom mapper, open a separate terminal:

```bash
source scripts/env.sh
rviz2 -d docs/mapping.rviz
```

## Experiment C — Incremental ICP scan-matching SLAM

Restart all terminals again. This Python implementation predicts relative motion using odometry and aligns the current scan to the preceding scan by iterative closest point (ICP). Acceptable alignments refine the estimated pose; rejected matches fall back to odometry. It builds an occupancy grid from those poses. It does **not** implement global loop closure, pose graph optimization or scan-to-submap registration. It is an educational incremental SLAM method and may drift or fail in repetitive corridors.

```bash
# Terminal 1
bash scripts/sim.sh icp depot
# Terminal 2
bash scripts/mapper.sh icp icp
# Terminal 3
bash scripts/record.sh icp
# Terminal 4, after undocking
bash scripts/explore.sh 120
# Terminal 5
bash scripts/save_map.sh icp
```

Open RViz as above. Compare walls, trajectory and acceptance rate. Use the same route as Experiment A/B; if automatic trajectories diverge, report this as a limitation rather than treating them as identical runs. The custom mapper uses a fixed 40 m × 40 m grid at 5 cm resolution, with a range cap of 8 m and every third laser beam. It publishes `/map`, `/lab/path` (laser trajectory), and `map -> odom`. The recorder publishes no transforms. Never run the custom mapper alongside another `map -> odom` publisher such as SLAM Toolbox or AMCL.

## Experiment D — AMCL + Nav2 (localization on known map)

Stop all other experiments. The map from A must correspond to the same Gazebo world and layout.

```bash
bash scripts/sim.sh amcl depot maps/graph/map.yaml
```

Undock if needed. In RViz choose **2D Pose Estimate**, click near the robot's known starting position on the saved map, and drag an arrow to set its approximate heading. Observe the particle cloud as the robot moves. Select **Nav2 Goal** on a known free cell, drag to set heading, and allow Nav2 to plan and execute. Keep away from obstacles and monitor motion. Use `bash scripts/record.sh amcl` in a separate terminal to record estimated path and reported covariance. AMCL is **not** a new map builder; it estimates pose in a saved map using an adaptive particle filter.

## Experiment E — Camera and sensor exploration

The Standard model includes an OAK-D camera. Start any simulation, then:

```bash
source scripts/env.sh
ros2 topic list -t | grep -Ei 'image|camera|depth|scan'
ros2 run rqt_image_view rqt_image_view
```

Select an available RGB image topic, often `/oakd/rgb/preview/image_raw`. Topic names vary across installed simulator releases. Use RViz LaserScan for LiDAR. This is a **camera observation activity**, not a visual SLAM implementation.

## Compare your real experiment results

```bash
python3 scripts/compare.py odom icp graph
xdg-open results/comparison/comparison.png
cat results/comparison/comparison.csv
```

Each run generates `poses.csv`, `summary.json` and (when saved) `map.pgm` / `map.yaml`. The custom mapper additionally creates `scan_metrics.csv` (ICP inlier ratio, accepted matches, residual and local processing time). The comparison produces trajectory plots, occupancy maps and CSV metrics. It does **not** claim localization accuracy without independent ground truth. Coverage is known area in m², not a percentage of an unknown total. Path length and start/end displacement are estimates; the latter is a drift proxy only if the robot actually returns to the same pose. Different map and odom frames can have different origins; overlay plots are illustrative, not absolute errors. For rigorous accuracy work, add independently timestamped simulator ground-truth poses and align frame origins before computing ATE/RPE. Graph-SLAM map resolution/configuration may differ from the custom nodes; record these differences.

## Architecture

```mermaid
flowchart TD
    A[TurtleBot4 Standard in Gazebo Fortress] --> B[ROS 2 bridge]
    B --> C[LiDAR scan and TF odometry]
    B --> I[RGB-D camera]
    C --> D{Choose one mapping mode}
    D --> E[Odometry-only baseline]
    D --> F[Incremental ICP scan matching]
    D --> G[SLAM Toolbox pose graph]
    E --> H[Occupancy grid]
    F --> H
    G --> H
    H --> J[Save map and record metrics]
    J --> K[Compare recorded results]
    J --> L[AMCL localization in saved map]
    L --> M[Nav2 navigation]
```

| Mode | Algorithm | Builds map? | Notes |
|---|---|---|---|
| odom | Wheel odometry + inverse sensor model | Yes | Baseline; not SLAM |
| icp | Point-to-point ICP + odometry | Yes | Incremental; no global correction |
| graph | SLAM Toolbox | Yes | Pose graph and loop closure |
| amcl | Adaptive particle filter | No | Known-map localization, Nav2 |

## Offline tests and a synthetic worked demonstration

```bash
PYTHONPATH=ros2_ws/src/tb4_slam_lab PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests -q
python3 scripts/offline_demo.py
```

The tests exercise pure Python numerical algorithms, not ROS integration. The synthetic demonstration uses generated 2D point clouds and biased odometry with known reference poses. Its results are stored in `docs/synthetic_example/` and are **not** TurtleBot4/Gazebo results. See [algorithm explanations](docs/ALGORITHMS.md) and [student activities](docs/LAB_GUIDE.md).

## Troubleshooting

- `conda deactivate` / `deactivate`: ROS Humble uses Ubuntu's system Python; avoid mixed environments.
- Missing scan or TF: press Gazebo Play, inspect `ros2 topic hz /scan`, `ros2 topic echo /clock --once`, and `ros2 run tf2_ros tf2_echo odom base_link` after sourcing `scripts/env.sh`. Check the scan frame with `ros2 topic echo /scan --once --qos-reliability best_effort`. The mapper uses timestamped `odom -> scan frame` transforms and skips scans without them.
- No robot movement: undock and check `ros2 topic info /cmd_vel -v`. Avoid multiple velocity publishers. The simulation may need a valid bridge and initial world assets downloaded on first launch.
- No map: check `ros2 topic info /map -v`. There should be a single map publisher; ensure time and TF are available.
- Old/new Humble launch files: `scripts/sim.sh` detects `turtlebot4_ignition.launch.py` or `ignition.launch.py`, uses the respective documented SLAM syntax, and checks the declared launch arguments. Run `ros2 launch turtlebot4_ignition_bringup turtlebot4_ignition.launch.py --show-args` (or `ignition.launch.py`) if the installed package differs.
- Graphics problem (e.g., Mesa driver not found): deactivate Conda first; then optionally launch with `TB4_SOFTWARE_GL=1 bash scripts/sim.sh graph depot`. This applies the same per-process system-library/software-rendering workaround as the previous Python lab. It is not guaranteed to fix Gazebo/Ogre graphics, and does not repair NVIDIA kernel drivers. Gazebo may run slowly in software rendering. Try without the workaround first.
- All terminals must use the same `ROS_DOMAIN_ID` and `ROS_LOCALHOST_ONLY`; scripts use domain 73 and localhost only by default. Stop other ROS simulations. Never connect this lab to a real robot.

## Upstream documentation

- [TurtleBot4 simulator, Humble installation and launch](https://turtlebot.github.io/turtlebot4-user-manual/software/turtlebot4_simulator.html)
- [TurtleBot4 navigation and AMCL](https://turtlebot.github.io/turtlebot4-user-manual/tutorials/navigation.html)
- [TurtleBot4 driving](https://turtlebot.github.io/turtlebot4-user-manual/tutorials/driving.html)
- [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox)
- [ROS 2 Humble installation](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)
- [Nav2](https://docs.nav2.org/)

## Validation status

Pure numerical algorithms: 12 unit tests passed in the packaging environment. Synthetic point-cloud demonstration executed successfully. ROS 2 / Gazebo Fortress are not installed in that environment, so colcon build, Gazebo launch, ROS topic/TF integration, camera feeds, map saving and Nav2 motion have **not been run end-to-end**. No measured Gazebo results are bundled; the project generates those on the target machine. Package dependencies and launch arguments are based on the official Humble documentation. Original lab code is Apache-2.0; upstream components retain their own licenses.
