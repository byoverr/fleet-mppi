"""Instrument actual Nav2 CostCritic calls in a benchmark-only checkout."""

import argparse
from pathlib import Path

from prepare_mppi_variants import edit


def instrument(nav2):
    package = nav2 / "nav2_mppi_controller"
    headers = package / "include/nav2_mppi_controller"
    edit(headers / "tools/footprint_bitmask.hpp", (
        ("bool box_only = false) const", "bool box_only = false, bool * cleared_by_box = nullptr) const"),
        ("    if (box == 0) {\n      return false;",
         "    if (box == 0) {\n      if (cleared_by_box) {*cleared_by_box = true;}\n      return false;"),
    ))
    edit(headers / "critics/cost_critic.hpp", (
        ("protected:\n", """  struct RasterAudit
  {
    size_t candidates{}, box_clears{}, mask_clears{}, exact_rasters{};
  };

  void beginRasterAudit()
  {
    if (getOptimalThreadCount() != 1 || benchmark_precheck_ > 2) {
      throw std::logic_error("raster audit requires one critic thread and mode 0, 1 or 2");
    }
    raster_audit_ = {};
    audit_raster_ = true;
  }

  RasterAudit endRasterAudit()
  {
    audit_raster_ = false;
    return raster_audit_;
  }

protected:
"""),
        ("      if (use_footprint_bitmask_ && footprint_bitmask_.ready() &&",
         "      if (audit_raster_) {++raster_audit_.candidates;}\n"
         "      bool cleared_by_box = false;\n"
         "      if (use_footprint_bitmask_ && footprint_bitmask_.ready() &&"),
        ("        benchmark_precheck_ <= 4))\n      {\n        return false;",
         "        benchmark_precheck_ <= 4, audit_raster_ ? &cleared_by_box : nullptr))\n"
         "      {\n"
         "        if (audit_raster_) {\n"
         "          if (cleared_by_box) {++raster_audit_.box_clears;}\n"
         "          else {++raster_audit_.mask_clears;}\n"
         "        }\n"
         "        return false;"),
        ("      score_cost = static_cast<float>(collision_checker_.footprintCostAtPose(",
         "      if (audit_raster_) {++raster_audit_.exact_rasters;}\n"
         "      score_cost = static_cast<float>(collision_checker_.footprintCostAtPose("),
        ("  int benchmark_precheck_{1};",
         "  int benchmark_precheck_{1};\n  bool audit_raster_{false};\n  RasterAudit raster_audit_;"),
    ))
    edit(package / "fleet_benchmark/fleet_cost_critic.cpp", (
        ("  state.counters[\"p50_us\"]", """  // This extra score call is outside the timing loop.
  costs.setZero();
  critic.beginRasterAudit();
  critic.score(data);
  const auto audit = critic.endRasterAudit();
  if (audit.candidates != audit.box_clears + audit.mask_clears + audit.exact_rasters) {
    throw std::runtime_error("incomplete CostCritic raster audit");
  }
  state.counters["actual_perimeter_candidates"] = static_cast<double>(audit.candidates);
  state.counters["actual_box_clears"] = static_cast<double>(audit.box_clears);
  state.counters["actual_mask_clears"] = static_cast<double>(audit.mask_clears);
  state.counters["actual_exact_rasters"] = static_cast<double>(audit.exact_rasters);
  state.counters["p50_us"]"""),
        ("{0, 1, 2, 3, 4, 5}, {32, 125, 2000}})", "{0, 1, 2}, {32, 125, 2000}})"),
    ))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("nav2", type=Path)
    instrument(parser.parse_args().nav2)
