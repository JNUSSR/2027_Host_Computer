#pragma once

#include "fast_livo2_map_localizer/core.h"
#include <functional>
#include <vector>

namespace livo2_localization {
struct GlobalSettings {
  double leaf = 0.20;
  double normal_radius = 0.40;
  double feature_radius = 0.80;
  double min_z = -0.30;
  double max_z = 0.30;
  double budget_s = 20.0;
  double score_margin = 0.05;
  double motion_translation = 0.10;
  double motion_rotation_deg = 5.0;
  int max_iterations = 50000;
  int batch_iterations = 256;
  int seed = 1;
  void validate() const;
};

struct SearchCandidate {
  Result result;
  double score = 0.0;
};

struct SearchResult {
  bool good = false;
  Pose transform = Pose::Identity();
  int iterations = 0;
  unsigned int seed = 0;
  double processing_ms = 0.0;
  double score_gap = 0.0;
  std::string reason = "search_not_started";
  std::vector<SearchCandidate> candidates;
};

double candidateScore(const Result &result, double inlier_distance);
SearchResult selectGlobalCandidate(std::vector<SearchCandidate> candidates,
    const Pose &body, double margin);
bool searchMotionExceeded(const Pose &anchor, const Pose &current,
    const GlobalSettings &settings);

class GlobalSearch {
public:
  using Cancel = std::function<bool()>;
  using Progress = std::function<void(int, int, double)>;
  GlobalSearch(Cloud::ConstPtr map, const Settings &settings, const GlobalSettings &global);
  ~GlobalSearch();
  SearchResult search(Cloud::ConstPtr source, const Pose &odom, Registration &registration,
      unsigned int seed, const Cancel &cancel = {}, const Progress &progress = {});
  std::size_t mapPoints() const;
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace livo2_localization
