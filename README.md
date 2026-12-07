# TurtleBot4 | SLAM Algorithm Comparison

**ROS 2 Humble · Gazebo Fortress · Python · LiDAR · Nav2**

A hands-on robotics lab for exploring mapping, localization and autonomous navigation with the simulated TurtleBot4 Standard. Compare three mapping approaches, then use a saved map for particle-filter localization.



<p align="center">
  <img src="docs/images/turtlebot4_slam_navigation_pipeline.png" width="100%">
</p>
> Ubuntu 22.04 · 

## System architecture

```mermaid
flowchart TD
    R["TurtleBot4 · Gazebo"] --> L["2D LiDAR"]
    R --> O["Wheel odometry"]
    R --> C["RGB-D camera"]
    L --> M{"Choose mapping mode"}
    O --> M
    M --> A["Odometry baseline"]
    M --> B["ICP scan matching"]
    M --> G["Graph-SLAM"]
    A --> P["Occupancy grid map"]
    B --> P
    G --> P
    P --> V["RViz · Compare results"]
    P --> S["Saved map"]
    S --> F["AMCL localization"]
    L --> F
    O --> F
    F --> N["Nav2 navigation"]
    C --> I["Camera visualization"]
    classDef robot fill:#dbeafe,stroke:#2563eb,color:#172554
    classDef algo fill:#ecfdf5,stroke:#059669,color:#064e3b
    classDef output fill:#fef3c7,stroke:#d97706,color:#78350f
    class R robot
    class A,B,G,F algo
    class P,V,S,N,I output
```

## Algorithms

| Method | What students learn |
| --- | --- |
| Odometry mapping | Build a map without correcting accumulated motion error |
| ICP-SLAM | Align consecutive LiDAR scans to refine robot pose |
| Graph-SLAM | Use SLAM Toolbox for pose graph optimization and loop closure |
| AMCL | Estimate robot pose using particles on a previously saved map |
| Nav2 | Plan and follow a path to a goal |

AMCL is localization, not mapping. The camera activity demonstrates sensor visualization, not Visual SLAM.

## Quick start

Clone the repository and install the dependencies (ROS 2 Humble desktop required):

```bash
git clone https://github.com/sh1755/TurtleBot4-ROS2-Gazebo-SLAM-Comparison.git
cd TurtleBot4-ROS2-Gazebo-SLAM-Comparison
# Exit Conda or virtual environments if active.
bash scripts/install.sh
```

**Terminal 1 — Launch simulation**

```bash
bash scripts/sim.sh graph depot
```

Keep this terminal running. If graphics initialization fails, try `TB4_SOFTWARE_GL=1 bash scripts/sim.sh graph depot`.

**Terminal 2 — Undock and drive**

Open a separate terminal in the repository directory.

```bash
source scripts/env.sh
# If docked, wait for the action result before driving:
ros2 action send_goal /undock irobot_create_msgs/action/Undock '{}'
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

| Forward | Turn left | Stop | Turn right | Backward |
| :---: | :---: | :---: | :---: | :---: |
| `i` | `j` | `k` | `l` | `,` |

Use `z` to reduce speed. Alternatively, stop keyboard control and run `bash scripts/explore.sh 120` for a supervised reactive exploration demo. Use only one velocity controller at a time.

**Terminal 3 — Record and save**

Start recording before driving, in a separate terminal:

```bash
bash scripts/record.sh graph
```

When the map is ready, use another terminal:

```bash
bash scripts/save_map.sh graph
```

Stop the recorder with Ctrl+C to finalize the results.

## Compare algorithms

Restart the simulation between experiments. Use the same starting pose and route where possible.

| Experiment | Simulation command | Additional mapper (separate terminal) |
| --- | --- | --- |
| Odometry | `bash scripts/sim.sh odom depot` | `bash scripts/mapper.sh odom odom` |
| ICP | `bash scripts/sim.sh icp depot` | `bash scripts/mapper.sh icp icp` |
| Graph-SLAM | `bash scripts/sim.sh graph depot` | Built in |

For each run, use `scripts/record.sh` and `scripts/save_map.sh` with the matching mode name. For custom mappers, open RViz with `source scripts/env.sh` followed by `rviz2 -d docs/mapping.rviz`.

```bash
python3 scripts/compare.py odom icp graph
xdg-open results/comparison/comparison.png
```

Explore trajectory plots, maps and CSV metrics. These are not absolute accuracy measurements without independently aligned ground truth.

## Localization and navigation

After saving the Graph-SLAM map, stop the mapping experiment and launch:

```bash
bash scripts/sim.sh amcl depot maps/graph/map.yaml
```

In RViz, set the approximate initial pose using **2D Pose Estimate**, observe the particles, and select a free-space **Nav2 Goal**.

## Documentation

- [Complete run guide and troubleshooting](docs/RUN_GUIDE.md)
- [Algorithm explanations](docs/ALGORITHMS.md)
- [Student lab activities](docs/LAB_GUIDE.md)
- [Official TurtleBot4 documentation](https://turtlebot.github.io/turtlebot4-user-manual/)

## Project status

12 offline numerical tests passed during packaging. Gazebo, ROS 2 topics and the undock/navigation action servers have been observed on the target system. Full mapping, navigation and performance comparison remain to be validated end-to-end. The bundled synthetic ICP example is not a Gazebo benchmark.

Original lab code is Apache-2.0; upstream components retain their own licenses.
