  // Entry point for the benchmark's costmap writer. It supplies all changes
  // since the previous snapshot, after it has finished applying them.
  void updatePlane(const nav2_costmap_2d::Costmap2D & map, bool tracking_unknown,
    std::span<const unsigned int> changed)
  {
    if (!ready_) {return;}
    if (!matchesPlane(map, tracking_unknown)) {
      buildPlane(map, tracking_unknown);
      return;
    }
    affected_words_.clear();
    const auto * costs = map.getCharMap();
    const size_t cell_count = static_cast<size_t>(nx_) * ny_;
    for (const auto cell : changed) {
      if (cell >= cell_count) {throw std::out_of_range("costmap change outside snapshot");}
      const int x = cell % nx_;
      const int y = cell / nx_;
      const int padded_x = x + pad_x_;
      const size_t index = static_cast<size_t>(y + py_) * words_ + (padded_x >> 6);
      const uint64_t bit = uint64_t{1} << (padded_x & 63);
      const auto old = plane_[index];
      const auto value = blocked(costs[cell], tracking_unknown) ? old | bit : old & ~bit;
      replaceWord(index, value);
    }
    propagateWords();
  }

  void updateWindow(const nav2_costmap_2d::Costmap2D & map, bool tracking_unknown,
    unsigned int x0, unsigned int y0, unsigned int x1, unsigned int y1)
  {
    if (!ready_) {return;}
    if (!matchesPlane(map, tracking_unknown)) {
      buildPlane(map, tracking_unknown);
      return;
    }
    if (x1 >= map.getSizeInCellsX() || y1 >= map.getSizeInCellsY() || x0 > x1 || y0 > y1) {
      throw std::out_of_range("invalid costmap update window");
    }
    affected_words_.clear();
    const auto * costs = map.getCharMap();
    const int first = static_cast<int>(x0 & ~63u);
    for (auto y = y0; y <= y1; ++y) {
      const auto * row = costs + static_cast<size_t>(y) * nx_;
      const auto row_offset = static_cast<size_t>(y + py_) * words_ + pad_x_ / 64;
      for (int x = first; x <= static_cast<int>(x1); x += 64) {
        uint64_t value;
        if (x + 64 <= nx_) {
          value = pack64(row + x, tracking_unknown);
        } else {
          value = ~uint64_t{0};
          for (int bit = 0; bit < nx_ - x; ++bit) {
            if (!blocked(row[x + bit], tracking_unknown)) {value &= ~(uint64_t{1} << bit);}
          }
        }
        replaceWord(row_offset + x / 64, value);
      }
    }
    propagateWords();
  }

  bool sameIndex(const FootprintBitmask & other) const
  {
    return plane_ == other.plane_ && levels_ == other.levels_;
  }

  // Start a read-only query batch over a single coherent snapshot. Words are
  // packed once on first use and addressable in unpadded map coordinates.
  void beginLazy(const nav2_costmap_2d::Costmap2D & map, bool tracking_unknown)
  {
    lazy_map_ = &map;
    lazy_tracking_unknown_ = tracking_unknown;
    lazy_stride_ = (map.getSizeInCellsX() + 63) / 64;
    const size_t count = static_cast<size_t>(lazy_stride_) * map.getSizeInCellsY();
    lazy_words_.resize(count);
    if (++lazy_generation_ == 0) {
      for (auto & word : lazy_words_) {word.generation = 0;}
      lazy_generation_ = 1;
    }
  }

  bool mayCollideLazy(double x, double y, double theta)
  {
    const auto & map = *lazy_map_;
    const double fx = (x - map.getOriginX()) / map.getResolution();
    const double fy = (y - map.getOriginY()) / map.getResolution();
    if (!(fx >= 0 && fy >= 0 && fx < map.getSizeInCellsX() && fy < map.getSizeInCellsY())) {
      return true;
    }
    const int ax = static_cast<int>(fx), ay = static_cast<int>(fy);
    int b = static_cast<int>(std::floor(theta * inv_binw_)) % nb_;
    if (b < 0) {b += nb_;}
    const int u = std::min(s_ - 1, static_cast<int>((fx - ax) * s_));
    const int v = std::min(s_ - 1, static_cast<int>((fy - ay) * s_));
    const int k = (b * s_ + u) * s_ + v;
    for (int i = start_[k]; i < start_[k + 1]; ++i) {
      const int col = ax + x0_[i], row = ay + dy_[i];
      if (col < 0 || row < 0 || row >= static_cast<int>(map.getSizeInCellsY())) {return true;}
      const auto shift = col & 63;
      const auto lower = lazyWord(row, col / 64);
      uint64_t value = lower >> shift;
      if (shift != 0 && (bits_[i] >> (64 - shift)) != 0) {
        value |= lazyWord(row, col / 64 + 1) << (64 - shift);
      }
      if (value & bits_[i]) {return true;}
    }
    return false;
  }

private:
  struct LazyWord {uint64_t value{}; uint32_t generation{};};
  const nav2_costmap_2d::Costmap2D * lazy_map_{};
  unsigned int lazy_stride_{};
  uint32_t lazy_generation_{};
  bool lazy_tracking_unknown_{};
  std::vector<LazyWord> lazy_words_;

  uint64_t lazyWord(int row, unsigned int word)
  {
    if (word >= lazy_stride_) {return ~uint64_t{0};}
    auto & cached = lazy_words_[static_cast<size_t>(row) * lazy_stride_ + word];
    if (cached.generation != lazy_generation_) {
      const auto width = lazy_map_->getSizeInCellsX();
      const unsigned int x = word * 64;
      const auto * cost = lazy_map_->getCharMap() + static_cast<size_t>(row) * width + x;
      if (x + 64 <= width) {
        cached.value = pack64(cost, lazy_tracking_unknown_);
      } else {
        cached.value = ~uint64_t{0};
        for (auto bit = 0u; bit < width - x; ++bit) {
          if (!blocked(cost[bit], lazy_tracking_unknown_)) {cached.value &= ~(uint64_t{1} << bit);}
        }
      }
      cached.generation = lazy_generation_;
    }
    return cached.value;
  }

  bool matchesPlane(const nav2_costmap_2d::Costmap2D & map, bool tracking_unknown) const
  {
    return !plane_.empty() && nx_ == static_cast<int>(map.getSizeInCellsX()) &&
           ny_ == static_cast<int>(map.getSizeInCellsY()) && ox_ == map.getOriginX() &&
           oy_ == map.getOriginY() && res_ == map.getResolution() &&
           plane_tracking_unknown_ == tracking_unknown;
  }

  void replaceWord(size_t index, uint64_t value)
  {
    if (value != plane_[index]) {
      plane_[index] = value;
      levels_[0][index] = value;
      affected_words_.push_back(index);
    }
  }

  void propagateWords()
  {
    if (affected_words_.empty()) {return;}
    auto unique = [](std::vector<size_t> & words) {
        std::sort(words.begin(), words.end());
        words.erase(std::unique(words.begin(), words.end()), words.end());
      };
    unique(affected_words_);
    const size_t limit = plane_.size();
    for (int level = 1; level <= tmax_ && !affected_words_.empty(); ++level) {
      const size_t span = (size_t{1} << (level - 1)) * words_;
      parent_words_.clear();
      for (const auto index : affected_words_) {
        if (index + span < limit) {parent_words_.push_back(index);}
        if (index >= span) {parent_words_.push_back(index - span);}
      }
      unique(parent_words_);
      affected_words_.clear();
      const auto & lower = levels_[level - 1];
      auto & upper = levels_[level];
      for (const auto index : parent_words_) {
        const auto value = lower[index] | lower[index + span];
        if (value != upper[index]) {
          upper[index] = value;
          affected_words_.push_back(index);
        }
      }
    }
  }
