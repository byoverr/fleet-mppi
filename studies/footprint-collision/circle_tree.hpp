#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

#include "distance_grid.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"

namespace footprint_bench
{
struct Pose {double x, y, yaw;};

// A free result certifies only the collision predicate. A possible collision
// must be evaluated by the caller with its regular perimeter checker.
class CircleTree
{
public:
  explicit CircleTree(const nav2_costmap_2d::Footprint & footprint, double resolution)
  {
    std::vector<Segment> edges;
    for (size_t i = 0; i < footprint.size(); ++i) {
      const auto & a = footprint[i];
      const auto & b = footprint[(i + 1) % footprint.size()];
      edges.push_back({{a.x / resolution, a.y / resolution}, {b.x / resolution, b.y / resolution}});
    }
    edge_roots_.resize(edges.size());
    if (!edges.empty()) {build(edges, 0, edges.size());}
  }

  size_t nodeCount() const {return nodes_.size();}

  void prepare(const nav2_costmap_2d::Costmap2D & map, bool allow_unknown)
  {
    setMapGeometry(map);
    stride_ = width_ + 1;
    sums_.resize(static_cast<size_t>(stride_) * (height_ + 1));
    std::fill_n(sums_.begin(), stride_, 0);
    const auto * cells = map.getCharMap();
    for (int y = 0; y < height_; ++y) {
      auto * row = sums_.data() + static_cast<size_t>(y + 1) * stride_;
      const auto * previous = row - stride_;
      row[0] = 0;
      uint32_t total = 0;
      for (int x = 0; x < width_; ++x) {
        const auto cost = cells[static_cast<size_t>(y) * width_ + x];
        total += cost == nav2_costmap_2d::LETHAL_OBSTACLE ||
          (!allow_unknown && cost == nav2_costmap_2d::NO_INFORMATION);
        row[x + 1] = previous[x + 1] + total;
      }
    }
  }

  void prepareDistance(const nav2_costmap_2d::Costmap2D & map, bool allow_unknown)
  {
    setMapGeometry(map);
    const auto * cells = map.getCharMap();
    distances_.build(width_, height_, 1, [&](int i) {
        return cells[i] == nav2_costmap_2d::LETHAL_OBSTACLE ||
               (!allow_unknown && cells[i] == nav2_costmap_2d::NO_INFORMATION);
      });
  }

  bool mayCollideDistance(Pose pose) const
  {
    if (nodes_.empty()) {return true;}
    const auto transform = transformFor(pose);
    return !rootInBounds(transform) || intersectsDistance(0, transform);
  }

  bool mayCollideDisk(Pose pose) const
  {
    if (nodes_.empty()) {return true;}
    const auto transform = transformFor(pose);
    return !rootInBounds(transform) || intersects<true>(0, transform, false);
  }

  // The caller has already checked that all footprint vertices are in bounds.
  bool rectangleOccupied(int left, int bottom, int right, int top) const
  {
    return occupied(left, bottom, right, top);
  }

  template<bool CheckEveryCircle = false>
  bool mayCollide(Pose pose) const
  {
    if (nodes_.empty()) {return true;}
    const auto transform = transformFor(pose);
    return !rootInBounds(transform) || intersects<CheckEveryCircle>(0, transform);
  }

  template<bool CheckEveryCircle = false, class ExactPose, class ExactEdge>
  bool checkEdges(Pose pose, ExactPose exact_pose, ExactEdge exact_edge) const
  {
    if (nodes_.empty()) {return exact_pose();}
    const auto transform = transformFor(pose);
    if (!rootInBounds(transform)) {return exact_pose();}
    if (!intersects<CheckEveryCircle>(0, transform, false)) {return false;}
    for (size_t edge = 0; edge < edge_roots_.size(); ++edge) {
      if (intersects<CheckEveryCircle>(edge_roots_[edge], transform) &&
        exact_edge(edge, transform.c, transform.s))
      {
        return true;
      }
    }
    return false;
  }

private:
  struct Point {double x, y;};
  struct Segment {Point a, b;};
  struct Node {Point center; double radius; int left{-1}, right{-1};};
  struct Transform
  {
    double x, y, c, s;
    Point place(Point p) const {return {x + c * p.x - s * p.y, y + s * p.x + c * p.y};}
  };

  void setMapGeometry(const nav2_costmap_2d::Costmap2D & map)
  {
    width_ = static_cast<int>(map.getSizeInCellsX());
    height_ = static_cast<int>(map.getSizeInCellsY());
    origin_x_ = map.getOriginX();
    origin_y_ = map.getOriginY();
    scale_ = 1.0 / map.getResolution();
  }

  bool intersectsDistance(int index, const Transform & transform) const
  {
    const auto & node = nodes_[index];
    const auto [x, y] = transform.place(node.center);
    const int mx = static_cast<int>(std::floor(x + 0.5));
    const int my = static_cast<int>(std::floor(y + 0.5));
    if (mx < 0 || mx >= width_ || my < 0 || my >= height_) {return true;}
    // Pad the probe by its distance to the chosen lattice center. The
    // distance field is exact only at those centers.
    const double limit = node.radius + std::hypot(x - mx, y - my) + 1e-8;
    if (distances_[my * width_ + mx] > limit * limit) {return false;}
    return node.left < 0 || intersectsDistance(node.left, transform) ||
           intersectsDistance(node.right, transform);
  }

  Transform transformFor(Pose pose) const
  {
    return {
      (pose.x - origin_x_) * scale_ - 0.5, (pose.y - origin_y_) * scale_ - 0.5,
      std::cos(pose.yaw), std::sin(pose.yaw)};
  }

  bool rootInBounds(const Transform & transform) const
  {
    const auto & root = nodes_.front();
    const auto [x, y] = transform.place(root.center);
    // Fall back near a map boundary. Every oriented vertex lies inside this circle.
    return x - root.radius >= -0.5 && y - root.radius >= -0.5 &&
           x + root.radius < width_ - 0.5 && y + root.radius < height_ - 0.5;
  }

  static constexpr double raster_margin = 1.25;

  int build(const std::vector<Segment> & edges, size_t first, size_t end, bool whole_edges = true)
  {
    Point low = edges[first].a, high = low;
    for (size_t i = first; i < end; ++i) {
      for (Point p : {edges[i].a, edges[i].b}) {
        low.x = std::min(low.x, p.x);
        low.y = std::min(low.y, p.y);
        high.x = std::max(high.x, p.x);
        high.y = std::max(high.y, p.y);
      }
    }
    // Endpoint quantization moves a cell center by at most sqrt(1/2) cells.
    // Bresenham adds at most half a cell in the minor axis. The margin covers both.
    const Point center{(low.x + high.x) / 2, (low.y + high.y) / 2};
    const double radius = std::hypot(high.x - center.x, high.y - center.y) + raster_margin;
    const int index = static_cast<int>(nodes_.size());
    nodes_.push_back({center, radius});
    if (whole_edges && end - first == 1) {edge_roots_[first] = index;}
    if (end - first > 1) {
      const auto mid = first + (end - first) / 2;
      const int left = build(edges, first, mid), right = build(edges, mid, end);
      nodes_[index].left = left;
      nodes_[index].right = right;
    } else if (radius - raster_margin > 3.0) {
      const auto [a, b] = edges[first];
      const std::vector<Segment> parts{{a, center}, {center, b}};
      const int left = build(parts, 0, 1, false), right = build(parts, 1, 2, false);
      nodes_[index].left = left;
      nodes_[index].right = right;
    }
    return index;
  }

  bool occupied(int x0, int y0, int x1, int y1) const
  {
    if (x0 > x1 || y0 > y1) {return false;}
    auto at = [&](int x, int y) {return sums_[static_cast<size_t>(y) * stride_ + x];};
    return at(x1 + 1, y1 + 1) + at(x0, y0) != at(x0, y1 + 1) + at(x1 + 1, y0);
  }

  template<bool CheckEveryCircle = false>
  bool intersects(int index, const Transform & transform, bool descend = true) const
  {
    const auto & node = nodes_[index];
    const auto [x, y] = transform.place(node.center);
    const double radius = node.radius;
    const int x0 = std::max(0, static_cast<int>(std::ceil(x - radius)));
    const int y0 = std::max(0, static_cast<int>(std::ceil(y - radius)));
    const int x1 = std::min(width_ - 1, static_cast<int>(std::floor(x + radius)));
    const int y1 = std::min(height_ - 1, static_cast<int>(std::floor(y + radius)));
    if (!occupied(x0, y0, x1, y1)) {return false;}
    if constexpr (!CheckEveryCircle) {
      if (!descend) {return true;}
      if (node.left >= 0) {
        return intersects(node.left, transform) || intersects(node.right, transform);
      }
    }
    for (int row = y0; row <= y1; ++row) {
      const double dy = row - y;
      const double dx = std::sqrt(std::max(0.0, radius * radius - dy * dy));
      const int start = std::max(x0, static_cast<int>(std::ceil(x - dx)));
      const int end = std::min(x1, static_cast<int>(std::floor(x + dx)));
      if (occupied(start, row, end, row)) {
        return !descend || node.left < 0 ||
               intersects<CheckEveryCircle>(node.left, transform) ||
               intersects<CheckEveryCircle>(node.right, transform);
      }
    }
    return false;
  }

  int width_{}, height_{}, stride_{};
  double origin_x_{}, origin_y_{}, scale_{};
  std::vector<Node> nodes_;
  std::vector<int> edge_roots_;
  std::vector<uint32_t> sums_;
  DistanceGrid distances_;
};
}  // namespace footprint_bench
