# Nav2 footprint checks with and without rebuilding the map index

Apple M4, native arm64 and a single thread, at [Nav2 main `5417814`](https://github.com/ros-navigation/navigation2/commit/541781492dec8552d2ef4cdc0ce3a1df209cbbae). The stock Nav2 perimeter raster is the reference. The suite covers seven scenes, five polygons, two resolutions, both unknown-cell policies in the mixed-cost scene, and batches of 1, 32, 2,048 and 32,768 poses. Each of the 17 alternatives matched the reference on all **2,621,440 case/pose pairs** before timing. The mixed-cost scenarios also passed AddressSanitizer and UndefinedBehaviorSanitizer. [Scenes and footprints](../README.md) · [Method inventory](../METHODS.md)

## Two kinds of setup

- **Footprint geometry.** For each of 128 heading bins and a 2 × 2 subcell partition, the full filter builds a conservative mask of every cell Nav2's perimeter raster could touch. It bounds possible grid vertices over the bin and enumerates possible raster edges. An axis-aligned bounding box (AABB) encloses the candidate cells. Geometry is reused while the footprint and resolution stay the same. The circle-tree geometry is also reusable. [Illustration and full MPPI](../full-mppi/)
- **Obstacle index.** The packed methods mark blocked map cells with one bit each and build a row-OR lookup table for rectangular queries. The tested circle trees use a summed-area table built from the costmap. Both obstacle indexes can be reused on the same immutable snapshot and need refreshing once their contents or blocking policy change. The current MPPI prototype rebuilds the packed map at each `CostCritic::score()` call. The on-demand versions pack touched words during the query.
- **Query.** If the AABB contains no blocked cells, the pose passes. If it overlaps a blocked cell, the full filter also checks the tighter perimeter mask. Any unresolved case goes to the exact raster. With AABB alone the exact raster handles that overlap immediately. Both paths use the upstream Boolean perimeter semantics.

## Timing

The rebuild series measures snapshot preparation, then checks the queries against that prepared snapshot. The reuse series prepares one immutable snapshot before warm-up and measures the queries across later batches without rebuilding. It also lets on-demand packed words persist between batches. Footprint geometry preprocessing is measured separately. Figures below are medians of nine repeats, in µs per batch of **2,048 poses**. Total is the median of separately measured totals.

### Wall, long footprint, 0.10 m/cell

| Method | Prepare map | Query after prepare | Total with rebuild | Query with reuse |
|---|---:|---:|---:|---:|
| Stock Nav2 raster | 0.00 | 311.00 | 311.04 | 339.50 |
| Reusable vertex buffer | 0.00 | 268.12 | 268.12 | 289.29 |
| Exact raster cache | 0.04 | 227.38 | 227.38 | 265.04 |
| Packed AABB | 4.04 | 151.50 | 155.58 | 163.88 |
| Packed AABB + buffer | 4.08 | 127.88 | **131.79** | **139.96** |
| Packed AABB + cache | 3.88 | 151.38 | 155.21 | 176.29 |
| Summed-area AABB | 19.21 | 145.04 | 163.83 | 165.21 |
| Full bitmask | 4.04 | 198.29 | 202.42 | 217.71 |
| Full bitmask + buffer | 3.92 | 173.67 | 178.04 | 195.92 |
| Full bitmask + cache | 3.88 | 189.00 | 192.83 | 223.42 |
| On-demand bitmask | 0.00 | 240.58 | 240.58 | 262.92 |
| On-demand bitmask + cache | 0.04 | 230.00 | 230.00 | 273.04 |
| Bounding disk | 20.50 | 302.88 | 323.58 | 340.12 |
| Circle tree + full raster | 18.75 | 280.62 | 299.29 | 317.29 |
| Circle tree + selected edges | 18.92 | 215.38 | 233.96 | 231.79 |
| All-disk tree + full raster | 18.88 | 509.67 | 530.25 | 566.29 |
| All-disk tree + selected edges | 18.96 | 393.08 | 412.04 | 425.88 |
| Euclidean distance field + circle tree | 183.58 | 309.67 | 484.71 | 325.92 |

### Warehouse, long footprint, 0.05 m/cell

| Method | Prepare map | Query after prepare | Total with rebuild | Query with reuse |
|---|---:|---:|---:|---:|
| Stock Nav2 raster | 0.04 | 765.25 | 765.29 | 784.71 |
| Reusable vertex buffer | 0.00 | 731.71 | 731.75 | 753.50 |
| Exact raster cache | 0.00 | 460.92 | 460.92 | 486.71 |
| Packed AABB | 9.92 | 436.08 | 444.92 | 454.50 |
| Packed AABB + buffer | 9.42 | 409.79 | 418.96 | 414.04 |
| Packed AABB + cache | 9.71 | 312.12 | **322.12** | **334.25** |
| Summed-area AABB | 75.12 | 420.62 | 497.38 | 476.33 |
| Full bitmask | 9.71 | 380.21 | 390.42 | 397.54 |
| Full bitmask + buffer | 9.96 | 371.79 | 382.12 | 379.08 |
| Full bitmask + cache | 10.00 | 357.50 | 367.38 | 411.62 |
| On-demand bitmask | 0.04 | 503.29 | 503.29 | 508.67 |
| On-demand bitmask + cache | 0.04 | 464.54 | 464.58 | 518.88 |
| Bounding disk | 81.33 | 639.92 | 719.92 | 664.67 |
| Circle tree + full raster | 81.29 | 518.92 | 596.92 | 557.21 |
| Circle tree + selected edges | 80.46 | 333.21 | 414.21 | 353.67 |
| All-disk tree + full raster | 81.00 | 908.58 | 993.75 | 930.62 |
| All-disk tree + selected edges | 81.04 | 650.00 | 731.67 | 670.21 |
| Euclidean distance field + circle tree | 932.54 | 522.00 | 1451.79 | 561.17 |

For the long footprint, one-time mask/AABB geometry setup took 4.01 ms at 0.10 m and 12.49 ms at 0.05 m. Circle-tree geometry took 2.00 µs and 3.08 µs, respectively. These timings are excluded from both query series. Values near zero in the preparation column represent timer and dispatch overhead when no index is built.

## Related alternatives

The new summed-area AABB computes the bounds from the transformed vertices for each pose and queries the resulting rectangle with four accesses to a prefix-sum table. It shares the map representation already used by the measured circle trees. [Summed-area tables](https://doi.org/10.1145/964965.808600)

The suite also includes a Euclidean distance transform and exact caching of the rasterized contour offsets. Exact cell offsets and configuration-space lookup tables can be compared on the separate lattice workload. Swept or filled-footprint queries use a different reference predicate. [Distance transforms](https://doi.org/10.4086/toc.2012.v008a019) · [Lattice suite](../README.md#exact-lattice-supplement) · [Nav2 swept area discussion](https://github.com/ros-navigation/navigation2/issues/5329)

## Reproduce

From the repository root, with the upstream checkout at [the pinned revision](../nav2-revision.txt):

```bash
python3 benchmarks/nav2-footprint/run.py --nav2 "$NAV2_CHECKOUT" --rounds 9 > rebuild.csv
python3 benchmarks/nav2-footprint/run.py --nav2 "$NAV2_CHECKOUT" --rounds 9 --reuse-map > reused.csv
python3 benchmarks/nav2-footprint/run.py --nav2 "$NAV2_CHECKOUT" --rounds 9 --geometry > geometry.csv
python3 benchmarks/nav2-footprint/report.py rebuild.csv --case wall long_offset 0.1 2048
python3 benchmarks/nav2-footprint/report.py reused.csv --case wall long_offset 0.1 2048
```

[Rebuild CSV](results/m4-rebuild.csv.gz) · [Reuse CSV](results/m4-reused.csv.gz) · [Geometry CSV](results/m4-geometry.csv.gz) · [Full MPPI results](../full-mppi/)
