#include "fast_livo2_map_localizer/global_search.h"

#include <pcl/common/common.h>
#include <pcl/common/transforms.h>
#include <pcl/features/fpfh.h>
#include <pcl/features/normal_3d.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/sample_consensus_prerejective.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <stdexcept>

namespace livo2_localization {
namespace {
using Features = pcl::PointCloud<pcl::FPFHSignature33>;
constexpr double kDegrees = 180.0 / 3.14159265358979323846;
double elapsedMs(std::chrono::steady_clock::time_point start) {
  return std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - start).count();
}
bool samePlace(const Pose &a, const Pose &b, const Pose &body) {
  return positionDifference(a, b, body) <= 0.25 && rotationDegrees(a, b) <= 5.0;
}
double tilt(const Pose &pose) {
  return std::acos(std::clamp(pose.linear()(2, 2), -1.0, 1.0)) * kDegrees;
}
struct FeatureCloud {
  Cloud::Ptr points = pcl::make_shared<Cloud>();
  Features::Ptr features = pcl::make_shared<Features>();
};
FeatureCloud describe(Cloud::ConstPtr input, const GlobalSettings &settings) {
  auto clean = pcl::make_shared<Cloud>();
  for (const auto &point : *input)
    if (point.getVector3fMap().allFinite()) clean->push_back(point);
  auto points = pcl::make_shared<Cloud>();
  pcl::VoxelGrid<pcl::PointXYZ> filter;
  filter.setInputCloud(clean);
  filter.setLeafSize(settings.leaf, settings.leaf, settings.leaf);
  filter.filter(*points);
  FeatureCloud output;
  if (points->size() < 20) return output;
  auto normals = pcl::make_shared<pcl::PointCloud<pcl::Normal>>();
  pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> normal_estimator;
  normal_estimator.setInputCloud(points);
  normal_estimator.setRadiusSearch(settings.normal_radius);
  normal_estimator.compute(*normals);
  auto valid_points = pcl::make_shared<Cloud>();
  auto valid_normals = pcl::make_shared<pcl::PointCloud<pcl::Normal>>();
  for (std::size_t i = 0; i < points->size(); ++i) {
    const auto &normal = (*normals)[i];
    if (!std::isfinite(normal.normal_x) || !std::isfinite(normal.normal_y) ||
        !std::isfinite(normal.normal_z)) continue;
    valid_points->push_back((*points)[i]);
    valid_normals->push_back(normal);
  }
  if (valid_points->size() < 20) return output;
  auto features = pcl::make_shared<Features>();
  pcl::FPFHEstimation<pcl::PointXYZ, pcl::Normal, pcl::FPFHSignature33> estimator;
  estimator.setInputCloud(valid_points);
  estimator.setInputNormals(valid_normals);
  estimator.setRadiusSearch(settings.feature_radius);
  estimator.compute(*features);
  for (std::size_t i = 0; i < valid_points->size(); ++i) {
    const auto &feature = (*features)[i];
    if (!std::all_of(std::begin(feature.histogram), std::end(feature.histogram),
            [](float value) { return std::isfinite(value); }) ||
        std::none_of(std::begin(feature.histogram), std::end(feature.histogram),
            [](float value) { return value > 0.0f; })) continue;
    output.points->push_back((*valid_points)[i]);
    output.features->push_back(feature);
  }
  return output;
}
}

void GlobalSettings::validate() const {
  for (double value : {leaf, normal_radius, feature_radius, budget_s,
      motion_translation, motion_rotation_deg})
    if (!std::isfinite(value) || value <= 0.0)
      throw std::invalid_argument("Global search thresholds must be finite and positive");
  if (!std::isfinite(min_z) || !std::isfinite(max_z) || min_z > max_z ||
      normal_radius <= leaf || feature_radius <= normal_radius ||
      !std::isfinite(score_margin) || score_margin < 0 || score_margin > 1 ||
      motion_rotation_deg > 180 || batch_iterations < 1 || max_iterations < 1 ||
      batch_iterations > max_iterations || seed < 0)
    throw std::invalid_argument("Inconsistent global search settings");
}
bool searchMotionExceeded(const Pose &anchor, const Pose &current,
    const GlobalSettings &settings) {
  return (anchor.translation() - current.translation()).norm() > settings.motion_translation ||
      rotationDegrees(anchor, current) > settings.motion_rotation_deg;
}
double candidateScore(const Result &result, double inlier_distance) {
  if (!result.good || !std::isfinite(result.rmse) || !std::isfinite(result.inlier_ratio) ||
      inlier_distance <= 0.0) return 0.0;
  return result.inlier_ratio * std::exp(-std::pow(result.rmse / inlier_distance, 2));
}
SearchResult selectGlobalCandidate(std::vector<SearchCandidate> candidates,
    const Pose &body, double margin) {
  SearchResult result;
  std::sort(candidates.begin(), candidates.end(), [](const auto &a, const auto &b) {
    return a.score > b.score;
  });
  for (const auto &candidate : candidates) {
    if (!candidate.result.good || !finitePose(candidate.result.transform)) continue;
    const auto duplicate = std::find_if(result.candidates.begin(), result.candidates.end(),
        [&](const auto &other) {
          return samePlace(candidate.result.transform, other.result.transform, body);
        });
    if (duplicate == result.candidates.end()) result.candidates.push_back(candidate);
  }
  result.reason = "no_global_candidate";
  if (result.candidates.empty()) return result;
  result.transform = result.candidates.front().result.transform;
  result.score_gap = result.candidates.front().score -
      (result.candidates.size() > 1 ? result.candidates[1].score : 0.0);
  if (result.candidates.size() > 1 && result.score_gap < margin) {
    result.reason = "ambiguous_global_candidates";
    return result;
  }
  result.good = true;
  result.reason = "global_candidate_ready";
  return result;
}

struct GlobalSearch::Impl {
  Settings settings;
  GlobalSettings global;
  FeatureCloud map;
  pcl::PointXYZ minimum, maximum;
  Impl(Cloud::ConstPtr input, const Settings &s, const GlobalSettings &g)
      : settings(s), global(g) {
    s.validate();
    g.validate();
    map = describe(input, g);
    if (map.points->size() < static_cast<std::size_t>(s.min_inliers))
      throw std::invalid_argument("Map contains too few valid FPFH features");
    pcl::getMinMax3D(*map.points, minimum, maximum);
  }
  bool allowed(const Pose &transform, const Pose &odom) const {
    if (!finitePose(transform) || tilt(transform) > settings.max_tilt_deg) return false;
    const Eigen::Vector3d position = (transform * odom).translation();
    return position.z() >= global.min_z && position.z() <= global.max_z &&
        position.x() >= minimum.x - global.leaf &&
        position.x() <= maximum.x + global.leaf &&
        position.y() >= minimum.y - global.leaf &&
        position.y() <= maximum.y + global.leaf;
  }
};
GlobalSearch::GlobalSearch(Cloud::ConstPtr map, const Settings &settings,
    const GlobalSettings &global) : impl_(std::make_unique<Impl>(map, settings, global)) {}
GlobalSearch::~GlobalSearch() = default;
std::size_t GlobalSearch::mapPoints() const { return impl_->map.points->size(); }

SearchResult GlobalSearch::search(Cloud::ConstPtr input, const Pose &odom,
    Registration &registration, unsigned int seed, const Cancel &cancel,
    const Progress &progress) {
  const auto start = std::chrono::steady_clock::now();
  auto &p = *impl_;
  const auto &g = p.global;
  SearchResult result;
  result.seed = seed;
  auto finish = [&](const std::string &reason) {
    result.reason = reason;
    result.processing_ms = elapsedMs(start);
    return result;
  };
  auto cancelled = [&] { return cancel && cancel(); };
  if (!finitePose(odom)) return finish("invalid_search_odometry");
  if (cancelled()) return finish("search_cancelled");
  const auto source = describe(input, g);
  if (source.points->size() < static_cast<std::size_t>(p.settings.min_inliers))
    return finish("too_few_source_features");
  if (cancelled()) return finish("search_cancelled");
  using Aligner = pcl::SampleConsensusPrerejective<
      pcl::PointXYZ, pcl::PointXYZ, pcl::FPFHSignature33>;
  auto make_aligner = [&](const FeatureCloud &target) {
    auto aligner = std::make_unique<Aligner>();
    aligner->setInputSource(source.points);
    aligner->setSourceFeatures(source.features);
    aligner->setInputTarget(target.points);
    aligner->setTargetFeatures(target.features);
    aligner->setNumberOfSamples(3);
    aligner->setCorrespondenceRandomness(5);
    aligner->setSimilarityThreshold(0.9f);
    aligner->setMaxCorrespondenceDistance(2.5 * g.leaf);
    aligner->setInlierFraction(p.settings.min_inlier_ratio);
    return aligner;
  };
  auto full_aligner = make_aligner(p.map);
  std::unique_ptr<Aligner> alternative_aligner;
  Pose excluded_place = Pose::Identity();
  bool excluded_valid = false;
  auto explore_other_places = [&](const Pose &transform) {
    auto transformed = pcl::make_shared<Cloud>();
    pcl::transformPointCloud(*source.points, *transformed, transform.matrix().cast<float>());
    pcl::KdTreeFLANN<pcl::PointXYZ> source_tree;
    source_tree.setInputCloud(transformed);
    FeatureCloud target;
    std::vector<int> index(1);
    std::vector<float> distance(1);
    const double limit = std::pow(2.5 * g.leaf, 2);
    for (std::size_t i = 0; i < p.map.points->size(); ++i) {
      if (source_tree.nearestKSearch((*p.map.points)[i], 1, index, distance) == 1 &&
          distance[0] <= limit) continue;
      target.points->push_back((*p.map.points)[i]);
      target.features->push_back((*p.map.features)[i]);
    }
    if (target.points->size() >= static_cast<std::size_t>(p.settings.min_inliers))
      alternative_aligner = make_aligner(target);
    else
      alternative_aligner.reset();
    excluded_place = transform;
    excluded_valid = true;
  };
  std::vector<SearchCandidate> coarse;
  // PCL's prerejective sampler uses the process-local C random generator.
  std::srand(seed);
  while (result.iterations < g.max_iterations && elapsedMs(start) < g.budget_s * 1000.0) {
    if (cancelled()) return finish("search_cancelled");
    const int count = std::min(g.batch_iterations, g.max_iterations - result.iterations);
    auto &aligner = alternative_aligner && (result.iterations / g.batch_iterations) % 2
        ? *alternative_aligner : *full_aligner;
    aligner.setMaximumIterations(count);
    Cloud aligned;
    aligner.align(aligned);
    result.iterations += count;
    if (aligner.hasConverged()) {
      Pose transform = Pose::Identity();
      const Eigen::Matrix4d matrix = aligner.getFinalTransformation().cast<double>();
      if (matrix.allFinite()) {
        Eigen::Quaterniond q(matrix.block<3, 3>(0, 0));
        if (q.norm() > 1e-6) {
          transform.linear() = q.normalized().toRotationMatrix();
          transform.translation() = matrix.block<3, 1>(0, 3);
          if (p.allowed(transform, odom)) {
            SearchCandidate candidate;
            candidate.result.transform = transform;
            candidate.score = static_cast<double>(aligner.getInliers().size()) /
                source.points->size();
            auto duplicate = std::find_if(coarse.begin(), coarse.end(), [&](const auto &other) {
              return samePlace(transform, other.result.transform, odom);
            });
            if (duplicate == coarse.end()) coarse.push_back(candidate);
            else if (candidate.score > duplicate->score) *duplicate = candidate;
            std::sort(coarse.begin(), coarse.end(), [](const auto &a, const auto &b) {
              return a.score > b.score;
            });
            if (coarse.size() > 8) coarse.resize(8);
            // Search the unexplained map as well, so an exact repeated structure
            // cannot monopolize all feature correspondences.
            if (!excluded_valid ||
                !samePlace(excluded_place, coarse.front().result.transform, odom))
              explore_other_places(coarse.front().result.transform);
          }
        }
      }
    }
    if (progress) progress(result.iterations, coarse.size(), elapsedMs(start));
  }
  if (cancelled()) return finish("search_cancelled");
  std::vector<SearchCandidate> refined;
  for (const auto &candidate : coarse) {
    if (cancelled()) return finish("search_cancelled");
    auto aligned = registration.align(input, candidate.result.transform, odom);
    if (aligned.good && !p.allowed(aligned.transform, odom)) {
      aligned.good = false;
      aligned.reason = "global_pose_out_of_bounds";
    }
    refined.push_back({aligned, candidateScore(aligned, p.settings.inlier_distance)});
  }
  const auto selected = selectGlobalCandidate(refined, odom, g.score_margin);
  result.good = selected.good;
  result.transform = selected.transform;
  result.score_gap = selected.score_gap;
  result.candidates = std::move(refined);
  return finish(selected.reason);
}
}  // namespace livo2_localization
