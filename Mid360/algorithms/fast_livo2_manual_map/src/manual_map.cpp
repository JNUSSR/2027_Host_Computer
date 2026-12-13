#include "manual_map.h"

#include <cmath>
#include <filesystem>
#include <limits>
#include <stdexcept>

namespace {
constexpr uint64_t kMagic = 0x3153424f324f564cULL;
constexpr uint32_t kVersion = 1;
constexpr uint32_t kMaxPoints = 5000000;

template<class T> void writeValue(std::ostream &out, const T &value)
{
  out.write(reinterpret_cast<const char *>(&value), sizeof(value));
  if (!out) throw std::runtime_error("Failed writing observation archive");
}
template<class T> void readValue(std::istream &in, T &value)
{
  in.read(reinterpret_cast<char *>(&value), sizeof(value));
  if (!in) throw std::runtime_error("Truncated observation archive");
}
}

ObservationArchiveWriter::ObservationArchiveWriter(const std::string &path, const VoxelMapConfig &config)
{
  if (path.empty() || std::filesystem::exists(path))
    throw std::runtime_error("Observation archive path is empty or already exists: " + path);
  out_.open(path, std::ios::binary);
  if (!out_) throw std::runtime_error("Cannot create observation archive: " + path);
  writeValue(out_, kMagic);
  writeValue(out_, kVersion);
  writeValue(out_, config.max_voxel_size_);
  writeValue(out_, config.max_layer_);
  writeValue(out_, config.max_points_num_);
  writeValue(out_, config.planner_threshold_);
  const uint32_t count = config.layer_init_num_.size();
  writeValue(out_, count);
  for (const auto value : config.layer_init_num_) writeValue(out_, value);
}

void ObservationArchiveWriter::writeFrame(const std::vector<pointWithVar> &points, bool initial)
{
  if (!out_.is_open() || points.size() > kMaxPoints) throw std::runtime_error("Invalid observation frame");
  const uint8_t type = initial ? 1 : 0;
  const uint32_t count = points.size();
  writeValue(out_, type);
  writeValue(out_, count);
  for (const auto &p : points) {
    if (!p.point_w.allFinite() || !p.var.allFinite()) throw std::runtime_error("Non-finite map observation");
    for (int i = 0; i < 3; ++i) {
      const float coordinate = static_cast<float>(p.point_w[i]);
      writeValue(out_, coordinate);
    }
    for (int row = 0; row < 3; ++row)
      for (int col = 0; col < 3; ++col) writeValue(out_, p.var(row, col));
  }
}

void ObservationArchiveWriter::close()
{
  if (!out_.is_open()) return;
  const uint8_t footer = 2;
  writeValue(out_, footer);
  out_.flush();
  if (!out_) throw std::runtime_error("Failed flushing observation archive");
  out_.close();
}

ObservationArchiveReader::ObservationArchiveReader(const std::string &path) : in_(path, std::ios::binary)
{
  if (!in_) throw std::runtime_error("Cannot open observation archive: " + path);
  uint64_t magic;
  uint32_t version, count;
  readValue(in_, magic);
  readValue(in_, version);
  if (magic != kMagic || version != kVersion) throw std::runtime_error("Unsupported observation archive");
  readValue(in_, config_.max_voxel_size_);
  readValue(in_, config_.max_layer_);
  readValue(in_, config_.max_points_num_);
  readValue(in_, config_.planner_threshold_);
  readValue(in_, count);
  if (!std::isfinite(config_.max_voxel_size_) || config_.max_voxel_size_ <= 0 ||
      !std::isfinite(config_.planner_threshold_) || config_.planner_threshold_ <= 0 ||
      config_.max_layer_ < 0 || config_.max_layer_ > 10 || config_.max_points_num_ <= 0 ||
      count <= static_cast<uint32_t>(config_.max_layer_) || count > 100)
    throw std::runtime_error("Invalid voxel configuration in observation archive");
  for (uint32_t i = 0; i < count; ++i) {
    int64_t value;
    readValue(in_, value);
    if (value < 0 || value > 1000000) throw std::runtime_error("Invalid layer threshold");
    config_.layer_init_num_.push_back(value);
  }
}

bool ObservationArchiveReader::readFrame(std::vector<pointWithVar> &points, bool &initial)
{
  uint8_t type;
  readValue(in_, type);
  if (type == 2) {
    if (!saw_initial_ || in_.peek() != std::char_traits<char>::eof())
      throw std::runtime_error("Invalid observation archive footer");
    return false;
  }
  if (type > 1 || (!saw_initial_ && type != 1) || (saw_initial_ && type == 1))
    throw std::runtime_error("Invalid observation frame order");
  initial = type == 1;
  saw_initial_ = true;
  uint32_t count;
  readValue(in_, count);
  if (count > kMaxPoints) throw std::runtime_error("Observation frame is too large");
  points.resize(count);
  for (auto &p : points) {
    for (int i = 0; i < 3; ++i) {
      float coordinate;
      readValue(in_, coordinate);
      p.point_w[i] = coordinate;
    }
    for (int row = 0; row < 3; ++row)
      for (int col = 0; col < 3; ++col) readValue(in_, p.var(row, col));
    if (!p.point_w.allFinite() || !p.var.allFinite()) throw std::runtime_error("Non-finite archived observation");
  }
  return true;
}
