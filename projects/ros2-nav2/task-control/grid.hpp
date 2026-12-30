#pragma once
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace evi_task {

// A target-cell precheck only. The footprint and route still belong to Nav2.
struct Grid {
  uint32_t width, height;
  double resolution, x0, y0, yaw;

  bool valid(const std::vector<int8_t> &cells) const {
    return width && height && uint64_t(width) * height == cells.size() &&
           std::isfinite(resolution) && resolution > 0 && std::isfinite(x0) &&
           std::isfinite(y0) && std::isfinite(yaw);
  }

  std::string reject(double x, double y,
                     const std::vector<int8_t> &cells) const {
    if (!valid(cells)) return "invalid map";
    double dx = x - x0, dy = y - y0;
    const double col = (std::cos(yaw) * dx + std::sin(yaw) * dy) / resolution;
    const double row = (-std::sin(yaw) * dx + std::cos(yaw) * dy) / resolution;
    if (!(col >= 0 && col < width && row >= 0 && row < height))
      return "outside map";
    const int value =
        cells[static_cast<size_t>(row) * width + static_cast<size_t>(col)];
    if (value < 0) return "unknown cell";
    if (value != 0) return "occupied or uncertain cell";
    return {};
  }
};
}  // namespace evi_task
