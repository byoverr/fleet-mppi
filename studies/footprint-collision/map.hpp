// Minimal map interface for compiling the upstream perimeter checker without ROS.
#pragma once

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace geometry_msgs::msg
{
struct Point
{
  double x{}, y{}, z{};
  bool operator==(const Point & other) const
  {
    return x == other.x && y == other.y && z == other.z;
  }
};
}

namespace nav2_costmap_2d
{
struct MapLocation {unsigned int x, y;};

class Costmap2D
{
public:
  Costmap2D(unsigned int width, unsigned int height, double resolution, double x, double y)
  : width_(width), height_(height), resolution_(resolution), x_(x), y_(y),
    cells_(static_cast<size_t>(width) * height) {}

  unsigned int getSizeInCellsX() const {return width_;}
  unsigned int getSizeInCellsY() const {return height_;}
  double getResolution() const {return resolution_;}
  double getOriginX() const {return x_;}
  double getOriginY() const {return y_;}
  void mapToWorldContinuous(double mx, double my, double & wx, double & wy) const
  {
    wx = x_ + mx * resolution_;
    wy = y_ + my * resolution_;
  }
  const unsigned char * getCharMap() const {return cells_.data();}
  unsigned char getCost(unsigned int x, unsigned int y) const {return cells_[y * width_ + x];}
  void setCost(unsigned int x, unsigned int y, unsigned char cost) {cells_[y * width_ + x] = cost;}

  bool worldToMap(double x, double y, unsigned int & mx, unsigned int & my) const
  {
    if (x < x_ || y < y_) {return false;}
    mx = static_cast<unsigned int>((x - x_) / resolution_);
    my = static_cast<unsigned int>((y - y_) / resolution_);
    return mx < width_ && my < height_;
  }

  void convexFillCells(const std::vector<MapLocation> &, std::vector<MapLocation> &) const
  {
    throw std::logic_error("filled footprints are outside the perimeter benchmark");
  }

private:
  unsigned int width_, height_;
  double resolution_, x_, y_;
  std::vector<unsigned char> cells_;
};

inline void transformFootprint(
  double, double, double, const std::vector<geometry_msgs::msg::Point> &,
  std::vector<geometry_msgs::msg::Point> &)
{
  throw std::logic_error("filled footprints are outside the perimeter benchmark");
}
}
