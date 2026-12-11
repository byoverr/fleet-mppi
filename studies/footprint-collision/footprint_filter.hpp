#pragma once

#include "circle_tree.hpp"
#include "footprint_bitmask.hpp"
#include "raster_cache.hpp"

namespace footprint_bench
{

enum class FilterMode {stock, box, bitmask, circle_tree, circle_tree_all_disks,
  circle_edges, circle_edges_all_disks, edt_tree, cached_raster, bitmask_cached, bitmask_delta,
  lazy_words, lazy_words_cached, disk_bound, box_cached};

struct CheckStats
{
  size_t polygon_checks{}, full_rasters{}, edge_rasters{};
  RasterCacheStats cache;
};

struct FootprintFilter
{
  FootprintFilter(const nav2_costmap_2d::Footprint & shape, double resolution)
  : tree(shape, resolution)
  {
    mask.configure(shape, resolution, 128, 2);
    if (!mask.ready()) {
      throw std::runtime_error("could not configure the bitmask");
    }
  }

  void prepare(const nav2_costmap_2d::Costmap2D & map, bool allow_unknown)
  {
    switch (mode) {
      case FilterMode::stock: break;
      case FilterMode::cached_raster: break;
      case FilterMode::lazy_words:
      case FilterMode::lazy_words_cached: mask.beginLazy(map, allow_unknown); break;
      case FilterMode::edt_tree: tree.prepareDistance(map, allow_unknown); break;
      case FilterMode::box:
      case FilterMode::box_cached:
      case FilterMode::bitmask_cached:
      case FilterMode::bitmask_delta:
      case FilterMode::bitmask: mask.buildPlane(map, allow_unknown); break;
      case FilterMode::circle_tree:
      case FilterMode::disk_bound:
      case FilterMode::circle_edges:
      case FilterMode::circle_edges_all_disks:
      case FilterMode::circle_tree_all_disks: tree.prepare(map, allow_unknown); break;
    }
  }

  template<class FullRaster, class EdgeRaster, class CachedRaster>
  bool collides(Pose pose, FullRaster full_raster, EdgeRaster edge_raster, CachedRaster cached)
  {
    if (stats) {++stats->polygon_checks;}
    auto full = [&]() {
        if (stats) {++stats->full_rasters;}
        return full_raster();
      };
    auto edge = [&](size_t index, double, double) {
        if (stats) {++stats->edge_rasters;}
        return edge_raster(index);
      };
    switch (mode) {
      case FilterMode::stock: return full();
      case FilterMode::cached_raster: return cached(full);
      case FilterMode::lazy_words: return mask.mayCollideLazy(pose.x, pose.y, pose.yaw) && full();
      case FilterMode::lazy_words_cached:
        return mask.mayCollideLazy(pose.x, pose.y, pose.yaw) && cached(full);
      case FilterMode::bitmask_cached:
        return mask.mayCollide(pose.x, pose.y, pose.yaw) && cached(full);
      case FilterMode::box: return mask.mayCollide(pose.x, pose.y, pose.yaw, true) && full();
      case FilterMode::box_cached:
        return mask.mayCollide(pose.x, pose.y, pose.yaw, true) && cached(full);
      case FilterMode::bitmask_delta:
      case FilterMode::bitmask: return mask.mayCollide(pose.x, pose.y, pose.yaw) && full();
      case FilterMode::circle_tree: return tree.mayCollide(pose) && full();
      case FilterMode::disk_bound: return tree.mayCollideDisk(pose) && full();
      case FilterMode::edt_tree: return tree.mayCollideDistance(pose) && full();
      case FilterMode::circle_tree_all_disks: return tree.mayCollide<true>(pose) && full();
      case FilterMode::circle_edges: return tree.checkEdges(pose, full, edge);
      case FilterMode::circle_edges_all_disks: return tree.checkEdges<true>(pose, full, edge);
    }
    return full();
  }

  FilterMode mode{FilterMode::stock};
  CheckStats * stats{};
  mppi::FootprintBitmask mask;
  CircleTree tree;
  RasterCache cache;
};

// The benchmark owns one costmap and runs searches sequentially.
inline FootprintFilter * active_filter{};

}  // namespace footprint_bench
