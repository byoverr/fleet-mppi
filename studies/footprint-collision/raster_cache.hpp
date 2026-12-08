#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav2_util/line_iterator.hpp"

namespace footprint_bench
{
struct RasterCacheStats {size_t hits{}, misses{};};

// Cache geometry only. Every query reads the current costmap and applies its
// own unknown-cell policy. The key is based on the exact integer endpoints
// supplied to Nav2's rasterizer, including their order.
class RasterCache
{
public:
  template<class Vertex, class Fallback>
  bool collides(const nav2_costmap_2d::Costmap2D & map, size_t count, bool allow_unknown,
    Vertex vertex, Fallback fallback, RasterCacheStats * stats = nullptr)
  {
    if (count < 3 || count > max_vertices) {return fallback();}
    Key key;
    key.count = count;
    unsigned int ax, ay;
    const auto first = vertex(0);
    if (!map.worldToMap(first.x, first.y, ax, ay)) {return true;}

    uint64_t hash = count;
    for (size_t i = 1; i < count; ++i) {
      unsigned int mx, my;
      const auto p = vertex(i);
      if (!map.worldToMap(p.x, p.y, mx, my)) {return true;}
      const int dx = static_cast<int>(mx) - static_cast<int>(ax);
      const int dy = static_cast<int>(my) - static_cast<int>(ay);
      key.offsets[i] = {dx, dy};
      const uint64_t packed = (uint64_t{static_cast<uint32_t>(dx)} << 32) | static_cast<uint32_t>(dy);
      hash ^= packed + 0x9e3779b97f4a7c15ULL + (hash << 6) + (hash >> 2);
    }
    hash ^= hash >> 33;
    hash *= 0xff51afd7ed558ccdULL;
    hash ^= hash >> 33;
    auto & entry = entries_[hash % entries_.size()];
    if (entry.key == key) {
      if (stats) {++stats->hits;}
    } else {
      if (stats) {++stats->misses;}
      entry.key = key;
      entry.cells.clear();
      for (size_t i = 0; i + 1 < count; ++i) {
        append(entry.cells, key.offsets[i], key.offsets[i + 1]);
      }
      // Nav2 traverses its closing edge from the first vertex to the last.
      append(entry.cells, key.offsets[0], key.offsets[count - 1]);
    }

    const auto stride = static_cast<int>(map.getSizeInCellsX());
    const auto * anchor = map.getCharMap() + static_cast<size_t>(ay) * stride + ax;
    for (const auto cell : entry.cells) {
      const auto cost = anchor[static_cast<std::ptrdiff_t>(cell.y) * stride + cell.x];
      if (cost == nav2_costmap_2d::LETHAL_OBSTACLE ||
        (!allow_unknown && cost == nav2_costmap_2d::NO_INFORMATION))
      {
        return true;
      }
    }
    return false;
  }

private:
  static constexpr size_t max_vertices = 8;
  struct Cell
  {
    int x{}, y{};
    bool operator==(const Cell &) const = default;
  };

  struct Key
  {
    size_t count{};
    std::array<Cell, max_vertices> offsets{};
    bool operator==(const Key &) const = default;
  };

  struct Entry {Key key; std::vector<Cell> cells;};

  static void append(std::vector<Cell> & cells, Cell a, Cell b)
  {
    for (nav2_util::LineIterator line(a.x, a.y, b.x, b.y); line.isValid(); line.advance()) {
      cells.push_back({line.getX(), line.getY()});
    }
  }

  std::array<Entry, 1024> entries_{};
};
}  // namespace footprint_bench
