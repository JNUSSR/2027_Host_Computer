#include "fast_livo2_map_localizer/core.h"

#include <Eigen/Eigenvalues>
#include <pcl/common/transforms.h>
#include <pcl/features/normal_3d.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/gicp.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace livo2_localization {
namespace {
constexpr double kDegrees = 180.0 / 3.14159265358979323846;
Cloud::Ptr downsample(Cloud::ConstPtr source, double leaf) {
  auto out = pcl::make_shared<Cloud>();
  pcl::VoxelGrid<pcl::PointXYZ> filter;
  filter.setLeafSize(leaf, leaf, leaf);
  filter.setInputCloud(source);
  filter.filter(*out);
  return out;
}
bool finitePoint(const pcl::PointXYZ &p) {
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}
double tiltDegrees(const Pose &a, const Pose &b) {
  return std::acos(std::clamp(a.linear().col(2).dot(b.linear().col(2)), -1.0, 1.0)) * kDegrees;
}
}

void Settings::validate() const {
  for (double value : {fine_leaf, coarse_leaf, max_range, coarse_distance, fine_distance,
      inlier_distance, min_inlier_ratio, max_rmse, min_geometry_ratio, initial_translation,
      initial_rotation_deg, tracking_translation, tracking_rotation_deg, max_tilt_deg,
      consistency_translation, consistency_rotation_deg, timeout, rate}) {
    if (!std::isfinite(value) || value <= 0.0)
      throw std::invalid_argument("Localization thresholds must be finite and positive");
  }
  if (!std::isfinite(min_range) || min_range < 0 || max_range <= min_range ||
      fine_leaf > coarse_leaf || fine_distance > coarse_distance ||
      min_inlier_ratio > 1 || min_geometry_ratio > 1 || min_inliers < 20 ||
      max_iterations < 1 || confirmations < 1 || rate > 20 ||
      initial_rotation_deg > 180 || tracking_rotation_deg > 180 || max_tilt_deg > 180)
    throw std::invalid_argument("Inconsistent localization settings");
}
bool finitePose(const Pose &pose) {
  return pose.matrix().allFinite() &&
      (pose.linear().transpose() * pose.linear() - Eigen::Matrix3d::Identity()).norm() < 1e-5 &&
      std::abs(pose.linear().determinant() - 1.0) < 1e-5;
}
double rotationDegrees(const Pose &a, const Pose &b) {
  return Eigen::AngleAxisd(a.linear().transpose() * b.linear()).angle() * kDegrees;
}
double positionDifference(const Pose &a, const Pose &b, const Pose &body) {
  return ((a * body).translation() - (b * body).translation()).norm();
}
Pose initialTransform(const Eigen::Vector3d &position, double yaw_deg, const Pose &odom) {
  if (!position.allFinite() || !std::isfinite(yaw_deg) || !finitePose(odom))
    throw std::invalid_argument("Invalid initial pose");
  const double odom_yaw = std::atan2(odom.linear()(1, 0), odom.linear()(0, 0));
  Pose map_body = Pose::Identity();
  map_body.linear() = Eigen::AngleAxisd(yaw_deg / kDegrees - odom_yaw,
      Eigen::Vector3d::UnitZ()).toRotationMatrix() * odom.linear();
  map_body.translation() = position;
  return map_body * odom.inverse();
}

struct Registration::Impl {
  Settings settings;
  Cloud::Ptr map;
  pcl::PointCloud<pcl::Normal>::Ptr normals;
  pcl::KdTreeFLANN<pcl::PointXYZ> tree;
  pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> coarse, fine;
  Cloud::Ptr local_fine, local_coarse;
  Eigen::Vector3d local_center = Eigen::Vector3d::Constant(1e20);

  Impl(Cloud::ConstPtr input, const Settings &s) : settings(s) {
    s.validate();
    auto clean = pcl::make_shared<Cloud>();
    for (const auto &p : *input) if (finitePoint(p)) clean->push_back(p);
    map = downsample(clean, s.fine_leaf);
    if (map->size() < static_cast<std::size_t>(s.min_inliers))
      throw std::invalid_argument("Map contains too few finite downsampled points");
    tree.setInputCloud(map);
    normals = pcl::make_shared<pcl::PointCloud<pcl::Normal>>();
    pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> estimator;
    estimator.setInputCloud(map);
    estimator.setKSearch(20);
    estimator.compute(*normals);
    for (auto *gicp : {&coarse, &fine}) {
      gicp->setMaximumIterations(s.max_iterations);
      gicp->setMaximumOptimizerIterations(15);
      gicp->setTransformationEpsilon(1e-6);
      gicp->setEuclideanFitnessEpsilon(1e-6);
      gicp->setCorrespondenceRandomness(20);
    }
    coarse.setMaxCorrespondenceDistance(s.coarse_distance);
    fine.setMaxCorrespondenceDistance(s.fine_distance);
  }

  bool target(const Eigen::Vector3d &center) {
    if (local_fine && (center - local_center).norm() < 1.0) return true;
    std::vector<int> indices;
    std::vector<float> distances;
    pcl::PointXYZ point(center.x(), center.y(), center.z());
    tree.radiusSearch(point, settings.max_range + settings.coarse_distance + 1.0,
        indices, distances);
    auto next = pcl::make_shared<Cloud>();
    next->reserve(indices.size());
    for (int index : indices) next->push_back((*map)[index]);
    if (next->size() < static_cast<std::size_t>(settings.min_inliers)) return false;
    auto low = downsample(next, settings.coarse_leaf);
    if (low->size() < 20) return false;
    local_fine = next;
    local_coarse = low;
    local_center = center;
    fine.setInputTarget(local_fine);
    coarse.setInputTarget(local_coarse);
    return true;
  }
};

Registration::Registration(Cloud::ConstPtr map, const Settings &settings)
  : impl_(std::make_unique<Impl>(map, settings)) {}
Registration::~Registration() = default;
std::size_t Registration::mapPoints() const { return impl_->map->size(); }

Result Registration::align(Cloud::ConstPtr input, const Pose &seed, const Pose &odom) {
  const auto start = std::chrono::steady_clock::now();
  Result result;
  result.transform = seed;
  auto finish = [&](const std::string &reason) {
    result.reason = reason;
    result.processing_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - start).count();
    return result;
  };
  if (!finitePose(seed) || !finitePose(odom)) return finish("invalid_seed");
  auto &p = *impl_;
  const auto &s = p.settings;
  auto clean = pcl::make_shared<Cloud>();
  for (const auto &point : *input) {
    if (!finitePoint(point)) continue;
    const double distance = (point.getVector3fMap().cast<double>() - odom.translation()).norm();
    if (distance >= s.min_range && distance <= s.max_range) clean->push_back(point);
  }
  auto source = downsample(clean, s.fine_leaf);
  result.source_points = static_cast<int>(source->size());
  if (result.source_points < s.min_inliers) return finish("too_few_source_points");
  if (!p.target((seed * odom).translation())) return finish("no_local_map");
  auto low = downsample(source, s.coarse_leaf);
  if (low->size() < 20) return finish("too_few_coarse_points");
  Cloud aligned;
  p.coarse.setInputSource(low);
  p.coarse.align(aligned, seed.matrix().cast<float>());
  if (!p.coarse.hasConverged()) return finish("coarse_not_converged");
  p.fine.setInputSource(source);
  p.fine.align(aligned, p.coarse.getFinalTransformation());
  result.converged = p.fine.hasConverged();
  const Eigen::Matrix4d matrix = p.fine.getFinalTransformation().cast<double>();
  if (!matrix.allFinite()) return finish("nonfinite_registration");
  // Project the float registration rotation back onto SO(3).
  result.transform = Pose::Identity();
  Eigen::Quaterniond quaternion(matrix.block<3, 3>(0, 0));
  if (quaternion.norm() < 1e-6) return finish("invalid_registration_rotation");
  result.transform.linear() = quaternion.normalized().toRotationMatrix();
  result.transform.translation() = matrix.block<3, 1>(0, 3);
  if (!result.converged) return finish("fine_not_converged");

  std::vector<Eigen::Vector3d> arms, normals;
  double squared_error = 0, squared_lever = 0;
  const Eigen::Vector3d body = (result.transform * odom).translation();
  std::vector<int> index(1);
  std::vector<float> distance(1);
  for (const auto &point : *source) {
    const Eigen::Vector3d transformed = result.transform * point.getVector3fMap().cast<double>();
    pcl::PointXYZ query(transformed.x(), transformed.y(), transformed.z());
    if (p.tree.nearestKSearch(query, 1, index, distance) != 1 ||
        distance[0] > s.inlier_distance * s.inlier_distance) continue;
    const auto &normal = (*p.normals)[index[0]];
    Eigen::Vector3d n(normal.normal_x, normal.normal_y, normal.normal_z);
    if (!n.allFinite() || n.norm() < 0.5) continue;
    n.normalize();
    const Eigen::Vector3d arm = transformed - body;
    arms.push_back(arm);
    normals.push_back(n);
    squared_lever += arm.squaredNorm();
    squared_error += distance[0];
  }
  result.inliers = static_cast<int>(arms.size());
  result.inlier_ratio = static_cast<double>(result.inliers) / result.source_points;
  if (result.inliers < s.min_inliers) return finish("too_few_inliers");
  result.rmse = std::sqrt(squared_error / result.inliers);
  if (result.inlier_ratio < s.min_inlier_ratio) return finish("low_inlier_ratio");
  if (result.rmse > s.max_rmse) return finish("large_residual");

  // Scale rotation columns by the RMS lever arm before comparing information eigenvalues.
  const double lever = std::max(0.1, std::sqrt(squared_lever / result.inliers));
  Eigen::Matrix<double, 6, 6> information = Eigen::Matrix<double, 6, 6>::Zero();
  for (std::size_t i = 0; i < arms.size(); ++i) {
    Eigen::Matrix<double, 6, 1> jacobian;
    jacobian << arms[i].cross(normals[i]) / lever, normals[i];
    information += jacobian * jacobian.transpose();
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> eigen(information);
  if (eigen.info() != Eigen::Success || !eigen.eigenvalues().allFinite())
    return finish("invalid_information_matrix");
  const auto values = eigen.eigenvalues();
  result.geometry_ratio = std::max(0.0, values[0]) / std::max(1e-12, values[5]);
  if (result.geometry_ratio < s.min_geometry_ratio) return finish("weak_geometry");
  result.good = true;
  return finish("quality_passed");
}

Tracker::Tracker(const Settings &settings) : settings_(settings) { settings.validate(); }
void Tracker::initialize(const Pose &seed) {
  if (initialized_) return;
  if (!finitePose(seed)) throw std::invalid_argument("Invalid tracker seed");
  accepted_ = seed;
  initialized_ = true;
  reason_ = "waiting_for_alignment";
}
void Tracker::startSearching(const std::string &reason) {
  if (state_ == "ERROR" || ever_tracking_) return;
  initialized_ = false;
  pending_valid_ = false;
  streak_ = 0;
  state_ = "SEARCHING";
  reason_ = reason;
}
void Tracker::proposeGlobalSeed(const Pose &seed) {
  if (state_ == "ERROR" || ever_tracking_) return;
  if (!finitePose(seed)) throw std::invalid_argument("Invalid global seed");
  // A proposal establishes the confirmation reference without validating a map pose.
  accepted_ = seed;
  initialized_ = true;
  pending_valid_ = false;
  streak_ = 0;
  state_ = "INITIALIZING";
  reason_ = "confirming_global_candidate";
}
Pose Tracker::seed() const { return pending_valid_ ? pending_ : accepted_; }
void Tracker::reject(const std::string &reason) {
  if (state_ == "ERROR") return;
  streak_ = 0;
  pending_valid_ = false;
  state_ = ever_tracking_ ? "LOST" :
      (state_ == "SEARCHING" ? "SEARCHING" : "INITIALIZING");
  reason_ = reason;
}
void Tracker::error(const std::string &reason) {
  state_ = "ERROR";
  reason_ = reason;
  pending_valid_ = false;
  streak_ = 0;
}
void Tracker::expire(double now) {
  if (state_ == "ERROR") return;
  if ((state_ == "TRACKING" && now - last_good_ > settings_.timeout) ||
      (pending_valid_ && now - last_candidate_ > settings_.timeout))
    reject("alignment_stale");
}
bool Tracker::valid(double now) const {
  return state_ == "TRACKING" && last_good_ >= 0 && now - last_good_ <= settings_.timeout;
}
double Tracker::lastValidAge(double now) const {
  return last_good_ < 0 ? -1.0 : std::max(0.0, now - last_good_);
}
bool Tracker::observe(Result &result, const Pose &odom, double now) {
  if (state_ == "ERROR") { result.reason = reason_; return false; }
  expire(now);
  if (!initialized_ || !result.good || !finitePose(result.transform)) {
    reject(result.reason);
    return false;
  }
  result.translation = positionDifference(accepted_, result.transform, odom);
  result.rotation_deg = rotationDegrees(accepted_, result.transform);
  result.tilt_deg = tiltDegrees(accepted_, result.transform);
  const double translation_limit = ever_tracking_ ? settings_.tracking_translation : settings_.initial_translation;
  const double rotation_limit = ever_tracking_ ? settings_.tracking_rotation_deg : settings_.initial_rotation_deg;
  if (result.translation > translation_limit || result.rotation_deg > rotation_limit ||
      result.tilt_deg > settings_.max_tilt_deg) {
    result.good = false;
    result.reason = "correction_too_large";
    reject(result.reason);
    return false;
  }
  if (state_ != "TRACKING") {
    if (!pending_valid_ ||
        positionDifference(pending_, result.transform, odom) > settings_.consistency_translation ||
        rotationDegrees(pending_, result.transform) > settings_.consistency_rotation_deg)
      streak_ = 0;
    pending_ = result.transform;
    pending_valid_ = true;
    ++streak_;
    last_candidate_ = now;
    if (streak_ < settings_.confirmations) {
      reason_ = "confirming_alignment";
      result.reason = reason_;
      return false;
    }
  }
  accepted_ = result.transform;
  pending_valid_ = false;
  last_good_ = now;
  ever_tracking_ = true;
  state_ = "TRACKING";
  reason_ = "alignment_accepted";
  result.reason = reason_;
  return true;
}
}  // namespace livo2_localization
