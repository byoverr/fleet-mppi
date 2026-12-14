# Nav2 MPPI on the upstream warehouse map

This replay uses a 30 × 50 m crop of the [warehouse map shipped with Nav2 at `5417814`](https://github.com/ros-navigation/navigation2/blob/541781492dec8552d2ef4cdc0ce3a1df209cbbae/nav2_bringup/maps/warehouse.pgm). The crop is resampled to 0.10 m and loaded into `Costmap2DROS`. Nav2's own `InflationLayer::updateCosts()` inflates it. The fixture generator selects two straight routes for the long rectangular footprint used by the original full-MPPI benchmark. One runs close to shelving and the other through a wider area. The replay uses initial poses and paths in this map and keeps the costmap frozen. Live sensing and closed-loop robot motion are outside the replay.

The stock build, patched build with the filter off, AABB, and AABB plus the tighter mask all run the same MPPI optimizer workload. The centre-cell lookup and circumscribed-cost threshold are in all four modes. Only poses that reach the polygon branch can enter the new precheck. An AABB overlap falls back to the existing perimeter raster. [Patch](../../../nav2/current/footprint.patch) · [Direct CostCritic raster counts](../raster-counts/)

## Results

Apple M4, arm64 Linux in Docker. Four modes, six workloads, and three repeats of 60 releases at 20 Hz. Each cell reports command latency p99 in milliseconds / deadline misses summed over the three repeats. The deadline was 50 ms. Response p99 is the median of the per-repeat p99 values for commands that reached the same-process ROS 2 subscriber. Misses also include expired or undelivered jobs. The replay offered 70,560 commands.

| Controllers | Near shelves | Trajectories | Stock Nav2 | Patched, precheck off | Packed AABB | AABB + full mask |
|---:|---:|---:|---:|---:|---:|---:|
| 1 | 1 | 125 | 8.89 / 0 | 9.18 / 0 | 8.27 / 0 | 7.56 / 0 |
| 1 | 1 | 2000 | 23.93 / 0 | 23.57 / 0 | 20.62 / 0 | 15.48 / 0 |
| 16 | 8 | 2000 | 32.22 / 152 | 33.67 / 0 | 24.44 / 0 | 18.86 / 0 |
| 16 | 16 | 2000 | 48.99 / 17 | 50.98 / 39 | 32.39 / 0 | 19.90 / 13 |
| 32 | 16 | 2000 | 57.81 / 957 | 59.82 / 1,147 | 34.16 / 0 | 24.05 / 12 |
| 32 | 32 | 2000 | 61.49 / 3,407 | 61.36 / 3,409 | 54.22 / 223 | 26.65 / 1 |

With all 32 controllers near shelves, each mode had 5,760 releases. The stock and patched-off baselines had 3,407 and 3,409 misses, respectively. AABB had 223 misses, and AABB plus the tighter mask had one. The tighter mask added more value on this route than in the original single-wall fixture. Some runs experienced isolated latency spikes, so both p99 and miss counts are shown.

[Full table](results/summary.md) · [Per-command data](results/commands.tar.gz) · [Environment and routes](results/environment.txt)

## Reproduce

Use the [full MPPI build instructions](../full-mppi/REPRODUCE.md) and run its `baseline` and `variants` stages. Generate the raster and paths from the pinned upstream checkout into the same mounted results directory, then run the warehouse benchmark in the container.

```bash
python3 /suite/benchmarks/nav2-footprint/warehouse/prepare.py \
  /bench/src/navigation2/nav2_bringup/maps/warehouse.pgm /results
bash /suite/benchmarks/nav2-footprint/warehouse/run.sh full
```
