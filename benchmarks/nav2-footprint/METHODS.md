# Collision checking methods and Nav2 consumers

## Methods under the same query contract

| Family | In the shared arbitrary-pose test |
|---|---|
| Exact perimeter raster | Stock `footprintCostAtPose`, the same raster with a reused transformed-vertex buffer, and a cache keyed by the exact cell endpoints in their original order. The cache reads current cell values. |
| Axis-aligned bounds and occupancy bits | An AABB over the footprint-bin envelope, a fine geometric mask, full and on-demand map packing, and variants with an exact raster cache or a reusable vertex buffer for fallback. The [phase-by-phase comparison](phases/) also measures the AABB of the transformed vertices against a [summed-area table](https://doi.org/10.1145/800031.808600). |
| Disk decomposition | One covering disk, a hierarchy using internal AABBs and leaf disks, and a hierarchy testing disks at all levels. Tree variants fall back to the full raster or test only edges left undecided. The disk methods use a summed-area table; testing a disk may visit multiple rows. |
| Distance transform | Exact squared Euclidean distance transform in the discrete map, queried with the circle tree and a conservative rounding margin. Compare with [Felzenszwalb and Huttenlocher](https://doi.org/10.4086/toc.2012.v008a019). |

### Lattice-only variants

The supplementary test fixes the pose at a cell centre and restricts heading to a common set of bins. It runs exact footprint cell offsets, full and incremental configuration-space collision tables, full and local Euclidean distance transform, the bitmask, and stock Nav2. Incremental tables are in the family of [Lau, Sprunk and Burgard](https://doi.org/10.1016/j.robot.2012.08.010). Preconvolution was explored by [Kavraki](https://doi.org/10.1109/70.388783), and [Kurzer's Hybrid A* implementation](https://karlkurzer.github.io/path_planner/collisiondetection_8h_source.html) shows an orientation-indexed footprint lookup. Fourier convolution was reviewed as a way to build configuration-space slices but has no implementation in this suite.

### Other query contracts

[BiTE](https://www.cs.cmu.edu/~kaess/pub/Viswanathan20iros.html) indexes a library of whole trajectories against spatial cells. [TPS-A* (2026 preprint)](https://arxiv.org/abs/2611.09210) certifies free extent along parameterized motions, and [dRVG (2026 preprint)](https://arxiv.org/abs/2609.31412) instead constructs a rotation-stacked visibility graph with geometric checks. They use different inputs or outputs from the Nav2 discrete perimeter predicate. Continuous swept polygons, filled-polygon rasterization and convex polygon intersection (for example SAT) also answer different questions. Their performance is outside the timing table.

## Review of Nav2 main

This inventory refers to the [pinned source tree](https://github.com/ros-navigation/navigation2/tree/541781492dec8552d2ef4cdc0ce3a1df209cbbae).

| Consumer | Relation to the common benchmark |
|---|---|
| MPPI CostCritic | When enabled for a polygon, it runs a perimeter check after inspecting the centre-cell cost. Trajectory scoring and early termination are additional work. [Source](https://github.com/ros-navigation/navigation2/blob/541781492dec8552d2ef4cdc0ce3a1df209cbbae/nav2_mppi_controller/src/critics/cost_critic.cpp) |
| MPPI trajectory validator | Uses a perimeter result for sampled poses when configured to consider the footprint. Its exact lethal-cost comparison needs to be preserved. ObstaclesCritic additionally consumes a numeric result. [Validator](https://github.com/ros-navigation/navigation2/blob/541781492dec8552d2ef4cdc0ce3a1df209cbbae/nav2_mppi_controller/include/nav2_mppi_controller/optimal_trajectory_validator.hpp) |
| Smac Hybrid-A* and State Lattice | Share a grid collision checker that rotates outlines ahead of time and filters by centre-cell cost. State Lattice also checks intermediate poses for its primitives. Smac 2D calls the index/centre-cell path. [Shared checker](https://github.com/ros-navigation/navigation2/blob/541781492dec8552d2ef4cdc0ce3a1df209cbbae/nav2_smac_planner/src/collision_checker.cpp) |
| RPP | Projects an arc, checks multiple poses and stops on a collision. A short rolling-window benchmark measures this upstream call. [Source](https://github.com/ros-navigation/navigation2/blob/541781492dec8552d2ef4cdc0ce3a1df209cbbae/nav2_regulated_pure_pursuit_controller/src/collision_checker.cpp) |
| Graceful Controller and Rotation Shim | Have a pose-by-pose collision check. Footprint scaling or the configured cost threshold must be respected before adopting a common filter. [Graceful](https://github.com/ros-navigation/navigation2/blob/541781492dec8552d2ef4cdc0ce3a1df209cbbae/nav2_graceful_controller/src/graceful_controller.cpp) · [Rotation Shim](https://github.com/ros-navigation/navigation2/blob/541781492dec8552d2ef4cdc0ce3a1df209cbbae/nav2_rotation_shim_controller/src/nav2_rotation_shim_controller.cpp) |
| DWB | ObstacleFootprintCritic walks perimeter edges and computes a numeric score. BaseObstacleCritic uses the centre cell. [ObstacleFootprintCritic](https://github.com/ros-navigation/navigation2/blob/541781492dec8552d2ef4cdc0ce3a1df209cbbae/nav2_dwb_controller/dwb_critics/src/obstacle_footprint.cpp) · [BaseObstacleCritic](https://github.com/ros-navigation/navigation2/blob/541781492dec8552d2ef4cdc0ce3a1df209cbbae/nav2_dwb_controller/dwb_critics/src/base_obstacle.cpp) |
| Behaviour plugins and costmap services | The topic-based checker transforms the footprint before using the perimeter raster. The cost query service can use a perimeter or filled footprint, which may return different values. [Topic checker](https://github.com/ros-navigation/navigation2/blob/541781492dec8552d2ef4cdc0ce3a1df209cbbae/nav2_costmap_2d/src/costmap_topic_collision_checker.cpp) · [Cost query](https://github.com/ros-navigation/navigation2/blob/541781492dec8552d2ef4cdc0ce3a1df209cbbae/nav2_costmap_2d/src/costmap_2d_ros.cpp#L970) |
| NavFn and Theta* | Search over grid cells; Theta* uses line-of-sight checks along grid edges. A polygon-precheck speedup does not directly accelerate these search kernels. [NavFn](https://github.com/ros-navigation/navigation2/blob/541781492dec8552d2ef4cdc0ce3a1df209cbbae/nav2_navfn_planner/src/navfn.cpp) · [Theta*](https://github.com/ros-navigation/navigation2/blob/541781492dec8552d2ef4cdc0ce3a1df209cbbae/nav2_theta_star_planner/src/theta_star.cpp) |

A shared 2D precheck must preserve the caller's cost predicate, out-of-bounds handling and unknown-cell policy. An index depends on the map snapshot and on which values count as blocked. A result that certifies no lethal obstacle cannot substitute for a numeric footprint score above zero.
