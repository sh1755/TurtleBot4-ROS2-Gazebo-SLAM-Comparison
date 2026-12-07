# Algorithms — simple explanation and mathematics

## 1. Odometry baseline

For differential drive, `v=(vR+vL)/2`, `w=(vR-vL)/L`. Wheel encoders estimate motion. With initial `(0,0,0)`, forward speed 0.2 m/s and 1 s, predicted x = 0.2 m. Wheel errors accumulate. LiDAR maps using these poses, but it cannot correct pose in this baseline.

## 2. ICP (Iterative Closest Point)

```mermaid
flowchart TD
A[Previous and current scan] --> B[Odometry initial relative pose]
B --> C[Transform current points]
C --> D[Nearest-neighbour matching]
D --> E[Reject distant pairs]
E --> F[Least-squares rigid rotation and translation]
F --> G{Converged?}
G -->|No| C
G -->|Yes| H[Check alignment quality]
H --> I[Accept ICP or fall back to odometry]
I --> J[Update estimated pose and occupancy grid]
```

Minimize the sum of squared distances between matched points `p_i` in the current scan and `q_i` in the previous scan: `sum ||R p_i + t - q_i||²`. The code uses SVD to solve the rigid fit, with nearest-neighbour matching and gating. Relative transforms compose on SE(2). Example: a wall is measured 2.0 m ahead at the first scan and 1.8 m ahead at the next scan. With no rotation, a correctly matched wall suggests 0.2 m forward motion. If wheel odometry estimates 0.23 m, ICP may refine it to 0.2 m. One flat wall cannot constrain all motion components; more geometry is necessary for robust 2D estimation.

## 3. Graph-SLAM (SLAM Toolbox)

Robot poses are nodes; odometry/scan matching and loop closure provide constraints. The optimizer adjusts poses to minimize weighted residuals. Example: after a loop the estimated end point is 0.4 m from the start, but scan recognition indicates the same place. A loop closure constraint allows the optimizer to distribute error among earlier poses. Unlike incremental ICP, the graph can revise the trajectory history. False loop closures can distort the map.

## 4. AMCL

The robot already has an occupancy map. It proposes particles `(x,y,theta)`, moves them with odometry, weights them by how well their predicted laser scans fit the map, and resamples. Adaptive particle count controls sampling effort. Example: positions 2, 3 and 4 m have weights 0.1, 0.8 and 0.1; the weighted mean is 3 m. The map is fixed; AMCL estimates pose, not a new map.

## 5. Occupancy grid

Grid cells have log odds `l=log(p/(1-p))`. Every valid beam gives free evidence along its ray and occupied evidence at the hit endpoint. A maximum-range reading gives free evidence only. Our mapper adds -0.40 (free) or +0.85 (occupied), clips log odds to [-4,4], converts to probability, and publishes unseen cells as -1. Duplicate observations within a scan are combined once per cell; occupied evidence wins if conflicting within the same scan. Example: an initially unknown cell gets one hit, l=0.85; `p=1/(1+exp(-0.85))=0.70` (approximately).

## Source code

`ros2_ws/src/tb4_slam_lab/tb4_slam_lab/algorithms.py` contains transform, inverse, ICP, scan preprocessing and grid logic. `mapper.py` integrates with ROS scans, TF and map publishing. `driver.py` uses simple LiDAR thresholds. `recorder.py` records estimated poses and areas. `scripts/compare.py` creates plots from actual run outputs. SLAM Toolbox and AMCL come from upstream ROS packages rather than local reimplementations.
