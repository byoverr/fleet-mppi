# AABB and bitmask in full Nav2 MPPI

[Nav2 main at 5417814](https://github.com/ros-navigation/navigation2/commit/541781492dec8552d2ef4cdc0ce3a1df209cbbae) · Apple M4, native arm64 Linux in Docker · stock Nav2 plus six modified-build modes.

## How the prechecks work

![Three diagrams showing the axis-aligned bounding rectangle, footprint mask, and exact perimeter fallback](../images/footprint-prechecks.png)

The **axis-aligned bounding box (AABB)** spans the lowest and highest row and column of the candidate perimeter cells for a heading and sub-cell position bin. The **footprint bitmask** marks a tighter set of candidate cells inside that box. Both query the same packed costmap. The full filter tests the box first, then the mask. If a method cannot clear the pose, the exact Nav2 perimeter result decides it. The benchmark compares the original raster, a reused vertex buffer, and a cache of exact raster cell offsets that reads current map values.

## Results

Seven modes across 14 workloads, three repeats of 60 releases at 20 Hz. The fleet test runs Nav2's full MPPI optimizer and receives each velocity command in a same-process ROS 2 subscriber through Cyclone DDS. The scheduled deadline is 50 ms. The scenes and costmap changes are synthetic.

CostCritic CPU time is the median for one call with 2,000 trajectories along a wall. The 64-controller columns use four workers with all controllers near walls. Response p99 is the median of the three per-repeat p99 values for commands received by the subscriber. Misses include late, expired, failed, and undelivered commands. The final column covers all 14 workloads.

| Mode | CostCritic CPU, ms | 64 controllers p99, ms | 64 controllers misses | All misses |
|---|---:|---:|---:|---:|
| Stock Nav2 | 16.053 | 64.02 | 9,796 / 11,520 | 25,003 / 45,360 |
| Patched, precheck off | 15.944 | 64.64 | 9,831 / 11,520 | 25,155 / 45,360 |
| AABB → bitmask → raster | 0.604 | 27.51 | 14 / 11,520 | 14 / 45,360 |
| AABB → raster | 0.593 | 27.63 | 0 / 11,520 | 0 / 45,360 |
| AABB → reusable buffer | 0.588 | 27.27 | 0 / 11,520 | 29 / 45,360 |
| AABB → exact raster cache | 0.578 | 29.77 | 32 / 11,520 | 32 / 45,360 |
| AABB → bitmask → exact raster cache | 0.593 | 29.25 | 0 / 11,520 | 2 / 45,360 |

**Packed AABB with the stock raster fallback** recorded zero deadline misses across all 45,360 command releases. In the 64-controller workload it reduced p99 from **64.02 ms to 27.63 ms**. The full geometric mask and the raster-cache variants also reduced CostCritic CPU time substantially. Packed AABB with the stock raster is the simplest candidate supported by this run.

Each accelerated mode matched the reference on **360,000 trajectories**, including bit-identical costs and identical collision and failure flags. [Equivalence log](results/equivalence.txt) · [Full result table](results/summary.md) · [Per-command data](results/commands.tar.gz) · [Test environment](results/environment.txt)

[Reproduce](REPRODUCE.md) · [2D pose benchmark and method inventory](../README.md)

Follow-up tests cover [direct raster call counts inside CostCritic](../raster-counts/) and [full MPPI on the upstream warehouse map](../warehouse/).
