#pragma once

#include <algorithm>
#include <array>
#include <limits>
#include <vector>

namespace footprint_bench
{

// Squared distance between lattice centers. Each pass applies the lower
// envelope of parabolas to one axis (Felzenszwalb and Huttenlocher).
class DistanceGrid
{
public:
  template<class Blocked>
  void build(int width, int height, int depth, Blocked blocked)
  {
    const std::array dimensions{width, height, depth};
    values_.resize(width * height * depth);
    for (int i = 0; i < static_cast<int>(values_.size()); ++i) {
      values_[i] = blocked(i) ? 0 : 100000000;
    }
    const int limit = std::max({width, height, depth});
    line_.resize(limit);
    locations_.resize(limit);
    borders_.resize(limit + 1);
    int stride = 1;
    for (const int count : dimensions) {
      if (count > 1) {
        const int block = stride * count;
        for (int start = 0; start < static_cast<int>(values_.size()); start += block) {
          for (int i = 0; i < stride; ++i) {transform(start + i, stride, count);}
        }
      }
      stride *= count;
    }
  }

  int operator[](int index) const {return values_[index];}

private:
  void transform(int start, int stride, int count)
  {
    for (int i = 0; i < count; ++i) {line_[i] = values_[start + stride * i];}
    int k = 0;
    locations_[0] = 0;
    borders_[0] = -std::numeric_limits<double>::infinity();
    borders_[1] = std::numeric_limits<double>::infinity();
    for (int q = 1; q < count; ++q) {
      double intersection;
      for (;;) {
        const int p = locations_[k];
        intersection = (line_[q] + q * q - line_[p] - p * p) / (2.0 * (q - p));
        if (intersection > borders_[k]) {break;}
        --k;
      }
      locations_[++k] = q;
      borders_[k] = intersection;
      borders_[k + 1] = std::numeric_limits<double>::infinity();
    }
    k = 0;
    for (int q = 0; q < count; ++q) {
      while (borders_[k + 1] < q) {++k;}
      const int delta = q - locations_[k];
      values_[start + stride * q] = delta * delta + line_[locations_[k]];
    }
  }

  std::vector<int> values_, line_, locations_;
  std::vector<double> borders_;
};

}  // namespace footprint_bench
