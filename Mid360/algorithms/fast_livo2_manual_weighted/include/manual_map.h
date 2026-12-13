#ifndef FAST_LIVO2_MANUAL_MAP_H
#define FAST_LIVO2_MANUAL_MAP_H

#include "voxel_map.h"

#include <cstdint>
#include <fstream>
#include <string>
#include <vector>

// The archive is local to this experiment and keeps the per-observation covariance.
class ObservationArchiveWriter
{
public:
  ObservationArchiveWriter(const std::string &path, const VoxelMapConfig &config);
  void writeFrame(const std::vector<pointWithVar> &points, bool initial);
  void close();

private:
  std::ofstream out_;
};

class ObservationArchiveReader
{
public:
  explicit ObservationArchiveReader(const std::string &path);
  const VoxelMapConfig &config() const { return config_; }
  bool readFrame(std::vector<pointWithVar> &points, bool &initial);

private:
  std::ifstream in_;
  VoxelMapConfig config_{};
  bool saw_initial_ = false;
};

void saveFixedMap(const char *path, const VoxelMapManager &manager);
void loadFixedMap(const char *path, VoxelMapManager &manager);

#endif
