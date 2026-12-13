#ifndef FAST_LIVO2_MANUAL_TRUST_H
#define FAST_LIVO2_MANUAL_TRUST_H

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <vector>

class ManualTrustGrid
{
  struct Cell {
    int64_t x, y, z;
    bool operator==(const Cell &other) const { return x == other.x && y == other.y && z == other.z; }
  };
  struct Hash {
    size_t operator()(const Cell &cell) const
    {
      size_t h = std::hash<int64_t>{}(cell.x);
      h ^= std::hash<int64_t>{}(cell.y) + size_t{0x9e3779b9} + (h << 6) + (h >> 2);
      h ^= std::hash<int64_t>{}(cell.z) + size_t{0x9e3779b9} + (h << 6) + (h >> 2);
      return h;
    }
  };
  struct Point { double x, y, z; };
  double radius_, radius_squared_;
  std::unordered_map<Cell, std::vector<Point>, Hash> cells_;

  bool cellFor(double x, double y, double z, Cell &cell) const
  {
    const double limit = static_cast<double>(std::numeric_limits<int64_t>::max() / 2);
    x = std::floor(x / radius_);
    y = std::floor(y / radius_);
    z = std::floor(z / radius_);
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
        std::abs(x) >= limit || std::abs(y) >= limit || std::abs(z) >= limit) return false;
    cell = {static_cast<int64_t>(x), static_cast<int64_t>(y), static_cast<int64_t>(z)};
    return true;
  }
  bool containsInCell(const Cell &cell, double x, double y, double z) const
  {
    const auto found = cells_.find(cell);
    if (found == cells_.end()) return false;
    for (const auto &point : found->second) {
      const double dx = point.x - x, dy = point.y - y, dz = point.z - z;
      if (dx * dx + dy * dy + dz * dz <= radius_squared_) return true;
    }
    return false;
  }

public:
  explicit ManualTrustGrid(double radius) : radius_(radius), radius_squared_(radius * radius)
  {
    if (!std::isfinite(radius) || radius <= 0 || !std::isfinite(radius_squared_) || radius_squared_ == 0)
      throw std::runtime_error("Invalid manual trust radius");
  }
  void add(double x, double y, double z)
  {
    Cell cell;
    if (!cellFor(x, y, z, cell)) throw std::runtime_error("Invalid manual trusted point");
    cells_[cell].push_back({x, y, z});
  }
  bool contains(double x, double y, double z) const
  {
    Cell center;
    if (!cellFor(x, y, z, center)) return false;
    if (containsInCell(center, x, y, z)) return true;
    for (int dx = -1; dx <= 1; ++dx)
      for (int dy = -1; dy <= 1; ++dy)
        for (int dz = -1; dz <= 1; ++dz) {
          if (dx == 0 && dy == 0 && dz == 0) continue;
          if (containsInCell({center.x + dx, center.y + dy, center.z + dz}, x, y, z)) return true;
        }
    return false;
  }
};

#endif
