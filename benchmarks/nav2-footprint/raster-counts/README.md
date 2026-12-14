# Exact raster calls inside Nav2 MPPI CostCritic

This audit builds the real Nav2 MPPI package at [`5417814`](https://github.com/ros-navigation/navigation2/commit/541781492dec8552d2ef4cdc0ce3a1df209cbbae) and uses Nav2's `Costmap2DROS`, inflation layer, and `FootprintCollisionChecker`. The inputs are the synthetic corridor and wall fixtures from the existing CostCritic benchmark. Each count covers one `CostCritic::score()` call with one critic thread.

Candidates are poses for which the cost critic's existing checks reach the polygon branch. A candidate is then cleared by the packed bounding box, cleared by the tighter footprint mask, or sent to `footprintCostAtPose()`. The counters are collected on a standalone call outside the timing loop. Use the [uninstrumented full MPPI results](../full-mppi/) for timings, including the independent stock build.

In the wall fixture with 2,000 trajectories, the AABB cleared 62,793 of 63,304 candidates (99.19%), leaving 511 exact raster calls. The tighter mask cleared no additional poses in that fixture. In the corridor with 2,000 trajectories, the tighter mask cleared another 954 candidates after the AABB. A second benchmark process reproduced every count.

| Scene | Trajectories | Mode | Candidates | Cleared by AABB | Cleared by mask | Exact raster calls |
|---|---:|---|---:|---:|---:|---:|
| Corridor | 32 | Precheck off | 93 | 0 | 0 | 93 |
| Corridor | 32 | AABB only | 93 | 69 | 0 | 24 |
| Corridor | 32 | AABB + full mask | 93 | 69 | 0 | 24 |
| Corridor | 125 | Precheck off | 617 | 0 | 0 | 617 |
| Corridor | 125 | AABB only | 617 | 466 | 0 | 151 |
| Corridor | 125 | AABB + full mask | 617 | 466 | 67 | 84 |
| Corridor | 2,000 | Precheck off | 10,098 | 0 | 0 | 10,098 |
| Corridor | 2,000 | AABB only | 10,098 | 7,742 | 0 | 2,356 |
| Corridor | 2,000 | AABB + full mask | 10,098 | 7,742 | 954 | 1,402 |
| Wall | 32 | Precheck off | 892 | 0 | 0 | 892 |
| Wall | 32 | AABB only | 892 | 880 | 0 | 12 |
| Wall | 32 | AABB + full mask | 892 | 880 | 0 | 12 |
| Wall | 125 | Precheck off | 4,078 | 0 | 0 | 4,078 |
| Wall | 125 | AABB only | 4,078 | 4,046 | 0 | 32 |
| Wall | 125 | AABB + full mask | 4,078 | 4,046 | 0 | 32 |
| Wall | 2,000 | Precheck off | 63,304 | 0 | 0 | 63,304 |
| Wall | 2,000 | AABB only | 63,304 | 62,793 | 0 | 511 |
| Wall | 2,000 | AABB + full mask | 63,304 | 62,793 | 0 | 511 |

## Reproduce

Use the [full MPPI build instructions](../full-mppi/REPRODUCE.md) to create a container with the source checkout at `/bench/src/navigation2`, the repository mounted at `/suite`, and the results directory mounted at `/results`. In that container, run the `baseline` and `variants` stages of `full_mppi_container.sh`, then run:

```bash
cd /bench
python3 /suite/benchmarks/nav2-footprint/instrument_costcritic.py /bench/src/navigation2
source /bench/install/setup.bash
colcon build --base-paths /bench/src --executor sequential --packages-select nav2_mppi_controller \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
  -DENABLE_OPENMP=ON -DFLEET_MPPI_BENCHMARKS=ON
source /bench/install/setup.bash
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp OMP_THREAD_LIMIT=1 \
  /bench/build/nav2_mppi_controller/fleet_benchmark/fleet_cost_critic \
  --benchmark_min_time=1x --benchmark_repetitions=1 --benchmark_out_format=json \
  --benchmark_out=/results/counts.json
python3 /suite/benchmarks/nav2-footprint/raster-counts/report.py /results/counts.json
```

[Raw benchmark output](counts.json)
