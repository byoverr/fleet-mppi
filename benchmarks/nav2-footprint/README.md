# Nav2 2D footprint benchmark

Reproducible comparison for Nav2 maintainers following [issue #6910](https://github.com/ros-navigation/navigation2/issues/6910). The common test asks whether the upstream 2D perimeter raster would reject the same pose on the same costmap. Prechecks may certify a pose as clear or defer to the exact raster. This preserves the caller's collision semantics and lets us compare an inexpensive broad phase against tighter filters.

The [full MPPI comparison](full-mppi/) measures the same prechecks in Nav2's optimizer and illustrates the AABB, shape mask and exact fallback.

The [phase-by-phase comparison](phases/) adds four variants and reports snapshot preparation, queries, and total time separately for all 18 modes.

The baseline compiles the original `FootprintCollisionChecker` and `LineIterator` from [Nav2 main at 5417814](https://github.com/ros-navigation/navigation2/commit/541781492dec8552d2ef4cdc0ce3a1df209cbbae), checked out on 2026-12-09. It uses a minimal in-memory map adapter for the uninstrumented perimeter code. The static suite runs without ROS nodes. The rolling-window supplement runs the upstream RPP collision projection with the same kind of ROS adapter. See [the source audit](METHODS.md) for what each Nav2 consumer actually checks.

## Scenes

Except for the separate lattice test, the maps cover 24 × 16 m with a translated origin (-4.25, 2.30) m. Resolution is 0.10 m or 0.05 m. The entire suite is generated locally without random downloads.

| Scene | Geometry or cell values |
|---|---|
| Open | Empty map. Queries include positions near and just outside the map boundary. |
| Wall | Single 22 m wall, with a higher concentration of poses in its vicinity. |
| Aisle | Parallel walls 2.2 m apart before rasterization. |
| Doorway | Two walls with offset openings, 1.9 m and 2.1 m before rasterization. |
| Clutter | 32 small obstacles placed deterministically in the test area. |
| Warehouse | Central crop of the upstream [warehouse map](https://github.com/ros-navigation/navigation2/blob/541781492dec8552d2ef4cdc0ce3a1df209cbbae/nav2_bringup/maps/warehouse.pgm). Any occupied source pixel overlapping an output cell makes it occupied. |
| Mixed costs | Unknown region crossed by a lethal row, plus separate inscribed (253) and soft-cost (200) bands. Repeated with unknown cells accepted and rejected. |

For each case, 32,768 deterministic poses combine translations and headings near the longitudinal midline, uniform whole-map poses at arbitrary headings, and explicit boundary cases. All methods receive the same poses. The benchmark checks every pose before timing. Timed subsets have 1, 32, 2,048 or 32,768 queries. The one-query test samples 31 distinct starting poses. The other batch sizes use seven repeats by default.

## Footprints

Coordinates in [benchmark.cpp](benchmark.cpp) are in metres relative to the robot base and are used as supplied. Dimensions are the axis-aligned extents at heading zero.

| Footprint | Shape | Dimensions |
|---|---|---:|
| Octagon | Near-circular convex outline, 8 vertices | 0.64 × 0.64 m |
| Small rectangle | Centred rectangle, 4 vertices | 0.80 × 0.60 m |
| Long offset | Asymmetric fore/aft placement, 4 vertices | 3.86 × 1.50 m |
| Wide asymmetric | Convex polygon, 5 vertices | 1.58 × 1.31 m |
| Concave | L-shaped polygon, 6 vertices | 1.38 × 1.06 m |

## Methods and timing

The [method inventory](METHODS.md) documents the baselines and algorithms, relevant older and newer work, and which alternatives require different query semantics.

Each timed batch includes index preparation for its snapshot and the queries, reported separately in the CSV. Footprint geometry preprocessing and first-time allocation are excluded. Candidates reuse allocated storage between rounds. The raster cache is scoped to a scenario and batch size and starts empty before a warm-up batch. The AABB-only and full bitmask use the same packed map, so their difference measures the extra precision of the shape mask. The reused-vertex-buffer baseline uses upstream rasterization after transforming the vertices into scratch storage.

The stock result is a Boolean derived from the upstream perimeter cost. Unknown cells are rejected unless the test case allows them. Out-of-map footprints follow the upstream result. Neither filled interiors, numeric cost equivalence, swept motion, nor planner success rate is part of the common pose benchmark. The rolling and lattice tests have separately stated workloads.

## Results on Apple M4

Original 14-mode run with Apple Clang 17, native arm64, one thread. All 13 alternatives agreed with upstream on each of **2,621,440 case/pose pairs** before timing. The arbitrary-pose suite also passed AddressSanitizer and UndefinedBehaviorSanitizer. These are native measurements on one machine.

### Representative batches

Median elapsed microseconds per batch, including map index preparation. Each row uses identical inputs for every method.

| Scene and footprint | Resolution | Queries | Nav2 | Reused buffer | Packed AABB | Full bitmask | Full bitmask + cache | Circle tree + edge checks |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Wall, long offset | 0.10 m | 2,048 | 317.46 | 283.79 | **159.04** | 213.29 | 202.29 | 240.96 |
| Doorway, wide asymmetric | 0.10 m | 2,048 | 216.38 | 196.50 | **73.42** | 76.62 | 82.58 | 112.50 |
| Warehouse, long offset | 0.05 m | 2,048 | 842.92 | 796.62 | 481.17 | 423.00 | **395.50** | 430.42 |
| Warehouse, octagon | 0.05 m | 32 | 3.67 | **3.25** | 7.88 | 8.33 | 8.88 | 82.58 |

### All cases

Each cell gives the median of the 80 per-case speedups against stock. In parentheses is the number of cases where the method was more than 5% slower than stock. Read the one-query column with its short absolute timings in mind.

| Method | 1 query | 32 queries | 2,048 queries | 32,768 queries |
|---|---:|---:|---:|---:|
| bitmask_aabb | 0.042× (80/80) | 0.58× (74/80) | 2.72× (0/80) | 2.90× (0/80) |
| bitmask_full | 0.042× (80/80) | 0.52× (77/80) | 2.41× (2/80) | 2.56× (2/80) |
| bitmask_full_cache | 0.043× (80/80) | 0.44× (78/80) | 2.28× (3/80) | 2.78× (0/80) |
| bitmask_lazy | 0.79× (57/80) | 0.93× (45/80) | 1.57× (3/80) | 1.65× (3/80) |
| bitmask_lazy_cache | 0.71× (61/80) | 0.68× (68/80) | 1.57× (3/80) | 1.82× (1/80) |
| bounding_disk | 0.007× (80/80) | 0.12× (80/80) | 1.34× (16/80) | 1.75× (9/80) |
| circle_tree_all_disks | 0.007× (80/80) | 0.12× (80/80) | 0.98× (37/80) | 1.28× (26/80) |
| circle_tree_all_disks_edges | 0.007× (80/80) | 0.12× (80/80) | 1.30× (18/80) | 1.78× (14/80) |
| circle_tree_edges | 0.007× (80/80) | 0.13× (80/80) | 1.68× (8/80) | 2.41× (4/80) |
| circle_tree_full_raster | 0.007× (80/80) | 0.12× (80/80) | 1.25× (20/80) | 1.58× (12/80) |
| edt_circle_tree | 0.001× (80/80) | 0.014× (80/80) | 0.46× (76/80) | 1.30× (17/80) |
| nav2_raster | 1.00× (0/80) | 1.00× (0/80) | 1.00× (0/80) | 1.00× (0/80) |
| raster_cache | 0.46× (80/80) | 0.50× (80/80) | 1.22× (1/80) | 1.34× (0/80) |
| reused_vertex_buffer | 1.34× (1/80) | 1.13× (0/80) | 1.12× (0/80) | 1.12× (0/80) |

For 2,048 queries the packed AABB was faster than the full geometric bitmask in 75 of 80 cases. On the high-resolution warehouse map with the long footprint, the mask with exact cache had the lowest total time of the tested variants. For batches of 32 queries the reused vertex buffer improved the median by 1.13× with no regressions larger than 5%. The static suite charges map index construction to each batch.

Cold geometry setup is a separate cost. For the long offset footprint, median full mask configuration took **4.27 ms** at 0.10 m and **12.44 ms** at 0.05 m. Circle-tree geometry took **2.29 µs** and **2.00 µs**, respectively, before its per-map index build. The packed AABB currently reuses the full mask's precomputed bounds, so it pays the same cold geometry setup cost in this prototype. The static timing table assumes a configured footprint.

### Rolling-window RPP

On a 160 × 160 window shifted every frame, stock RPP took **1.79 µs median / 2.29 µs p99** per command. Rebuilding the full bitmask took **3.63 / 5.75 µs**. On-demand bit packing with exact raster fallback caching took **0.63 / 1.33 µs**. The seven variants agreed on every command in all 25 repeats. This supplement uses a route over a static warehouse map, a moving local window and a synthetic obstacle return. It measures collision projection over prepared snapshots. [Scenario details](../../studies/footprint-collision/#скользящее-окно-на-карте-склада)

### Exact-lattice supplement

On the warehouse crop at 0.125 m with 16 headings, after the first frame and with four cell changes per frame, stock took **4.40 µs** for 32 queries, exact offsets took **1.00 µs**, and incremental C-space took **3.52 µs**. At 2,048 queries the medians were **280.15**, **58.77** and **8.29 µs**, respectively. Incremental timings assume an initial table and known changed cells. Full construction is measured in the first frame. This experiment uses one long footprint and exact lattice poses.

Raw CSV files are available for [arbitrary poses](results/m4-arbitrary-poses.csv.gz), [RPP](results/m4-rolling-rpp.csv.gz), [the lattice test](results/m4-lattice-warehouse.csv.gz) and [footprint preprocessing](results/m4-geometry.csv.gz).

## Reproduce

Requires Python 3, Git, and a C++20 compiler. Run from the repository root. The full commit in `nav2-revision.txt` is part of the experiment.

```bash
revision=$(cat benchmarks/nav2-footprint/nav2-revision.txt)
git init /tmp/nav2-footprint-upstream
git -C /tmp/nav2-footprint-upstream fetch --depth 1 https://github.com/ros-navigation/navigation2.git "$revision"
git -C /tmp/nav2-footprint-upstream checkout --detach FETCH_HEAD

python3 benchmarks/nav2-footprint/run.py --nav2 /tmp/nav2-footprint-upstream > poses.csv
python3 benchmarks/nav2-footprint/report.py poses.csv
python3 benchmarks/nav2-footprint/run.py --nav2 /tmp/nav2-footprint-upstream --geometry > geometry.csv
python3 benchmarks/nav2-footprint/run.py --nav2 /tmp/nav2-footprint-upstream --lattice warehouse > lattice.csv
python3 studies/footprint-collision/rpp_run.py --nav2 /tmp/nav2-footprint-upstream \
  --nav2-revision "$revision" --rolling --rolling-commands 1 --rounds 25 > rolling-rpp.csv
```

Add `--rounds 0` for correctness-only testing, or `--scene mixed_costs` for a smaller check. Configure compilers and flags with `CXX` and `CXXFLAGS`. The two phase timings and the total duration have independent clock endpoints and are rounded to microseconds with three decimal places.
