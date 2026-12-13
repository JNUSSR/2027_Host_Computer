#include "manual_map.h"

#include <filesystem>
#include <iostream>
#include <pcl/io/pcd_io.h>
#include <stdexcept>

namespace {
using Cloud = pcl::PointCloud<pcl::PointXYZ>;

void checkOutput(const std::string &path)
{
  if (path.empty() || std::filesystem::exists(path))
    throw std::runtime_error("Output path is empty or already exists: " + path);
}

size_t countPlanes(const VoxelOctoTree *tree)
{
  size_t count = tree->plane_ptr_->is_plane_ ? 1 : 0;
  for (const auto *leaf : tree->leaves_)
    if (leaf) count += countPlanes(leaf);
  return count;
}

void exportCloud(const std::string &archive, const std::string &output)
{
  checkOutput(output);
  ObservationArchiveReader reader(archive);
  Cloud cloud;
  std::vector<pointWithVar> points;
  bool initial;
  while (reader.readFrame(points, initial)) {
    for (const auto &point : points)
      cloud.emplace_back(point.point_w.x(), point.point_w.y(), point.point_w.z());
  }
  if (cloud.empty()) throw std::runtime_error("Observation archive contains no points");
  if (pcl::io::savePCDFileBinary(output, cloud) != 0) throw std::runtime_error("Cannot write PCD");
  std::cout << "Exported " << cloud.size() << " observations to " << output << std::endl;
}

void buildMap(const std::string &archive, const std::string &selection, const std::string &output)
{
  checkOutput(output);
  ObservationArchiveReader reader(archive);
  Cloud::Ptr selected(new Cloud);
  if (pcl::io::loadPCDFile(selection, *selected) != 0 || selected->empty())
    throw std::runtime_error("Cannot load non-empty selected PCD: " + selection);
  for (const auto &p : *selected)
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
      throw std::runtime_error("Selected PCD contains non-finite coordinates");
  pcl::KdTreeFLANN<pcl::PointXYZ> tree;
  tree.setInputCloud(selected);
  VoxelMapConfig config = reader.config();
  std::unordered_map<VOXEL_LOCATION, VoxelOctoTree *> empty;
  VoxelMapManager manager(config, empty);
  std::vector<pointWithVar> points, retained;
  std::vector<int> indices(1);
  std::vector<float> distances(1);
  uint64_t total = 0, kept = 0;
  bool initial;
  while (reader.readFrame(points, initial)) {
    retained.clear();
    retained.reserve(points.size());
    for (const auto &point : points) {
      pcl::PointXYZ query(point.point_w.x(), point.point_w.y(), point.point_w.z());
      if (tree.nearestKSearch(query, 1, indices, distances) == 1 && distances[0] <= 1e-8f)
        retained.push_back(point);
    }
    total += points.size();
    kept += retained.size();
    if (initial) manager.InitializeVoxelMap(retained);
    else manager.UpdateVoxelMap(retained);
  }
  size_t planes = 0;
  for (const auto &entry : manager.voxel_map_) planes += countPlanes(entry.second);
  if (kept < 20 || planes == 0)
    throw std::runtime_error("Too few matching observations. Preserve the exported PCD coordinates and scale.");
  saveFixedMap(output.c_str(), manager);
  std::cout << "Selected PCD points: " << selected->size() << ", matched observations: "
            << kept << "/" << total << ", planes: " << planes << std::endl;
  for (auto &entry : manager.voxel_map_) delete entry.second;
}
}

int main(int argc, char **argv)
{
  try {
    if (argc == 4 && std::string(argv[1]) == "export") exportCloud(argv[2], argv[3]);
    else if (argc == 5 && std::string(argv[1]) == "build") buildMap(argv[2], argv[3], argv[4]);
    else {
      std::cerr << "Usage: manual_map_tool export OBSERVATIONS OUTPUT.pcd\n"
                   "       manual_map_tool build OBSERVATIONS RETAINED.pcd OUTPUT.map\n";
      return 2;
    }
  } catch (const std::exception &e) {
    std::cerr << "manual_map_tool: " << e.what() << std::endl;
    return 1;
  }
  return 0;
}
