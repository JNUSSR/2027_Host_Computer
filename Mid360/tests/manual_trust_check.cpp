#include "manual_trust.h"

#include <array>
#include <random>
#include <vector>

int main()
{
  constexpr double radius = 0.1;
  ManualTrustGrid grid(radius);
  std::mt19937 random(527);
  std::uniform_real_distribution<double> coordinates(-2.0, 2.0);
  std::vector<std::array<double, 3>> points;
  for (int i = 0; i < 2000; ++i) {
    points.push_back({coordinates(random), coordinates(random), coordinates(random)});
    grid.add(points.back()[0], points.back()[1], points.back()[2]);
  }
  for (int i = 0; i < 5000; ++i) {
    const double x = coordinates(random), y = coordinates(random), z = coordinates(random);
    bool expected = false;
    for (const auto &point : points) {
      const double dx = x - point[0], dy = y - point[1], dz = z - point[2];
      if (dx * dx + dy * dy + dz * dz <= radius * radius) {
        expected = true;
        break;
      }
    }
    if (grid.contains(x, y, z) != expected) return 1;
  }
  ManualTrustGrid boundary(radius);
  boundary.add(-0.05, 0, 0);
  if (!boundary.contains(0.05, 0, 0) || boundary.contains(0.05001, 0, 0)) return 2;
  return 0;
}
