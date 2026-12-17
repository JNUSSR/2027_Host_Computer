#pragma once

#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <memory>
#include <string>

namespace livo2_localization {
using Pose = Eigen::Isometry3d;
using Cloud = pcl::PointCloud<pcl::PointXYZ>;

struct Settings {
  double fine_leaf = 0.12;
  double coarse_leaf = 0.35;
  double min_range = 0.3;
  double max_range = 15.0;
  double coarse_distance = 1.0;
  double fine_distance = 0.4;
  double inlier_distance = 0.2;
  double min_inlier_ratio = 0.25;
  double max_rmse = 0.12;
  double min_geometry_ratio = 0.001;
  int min_inliers = 100;
  int max_iterations = 30;
  double initial_translation = 1.0;
  double initial_rotation_deg = 20.0;
  double tracking_translation = 0.3;
  double tracking_rotation_deg = 5.0;
  double max_tilt_deg = 3.0;
  double consistency_translation = 0.08;
  double consistency_rotation_deg = 2.0;
  int confirmations = 3;
  double timeout = 1.0;
  double rate = 2.0;
  void validate() const;
};

struct Result {
  Pose transform = Pose::Identity();
  bool converged = false;
  bool good = false;
  int source_points = 0;
  int inliers = 0;
  double inlier_ratio = 0.0;
  double rmse = 0.0;
  double geometry_ratio = 0.0;
  double translation = 0.0;
  double rotation_deg = 0.0;
  double tilt_deg = 0.0;
  double processing_ms = 0.0;
  std::string reason = "not_evaluated";
};

double rotationDegrees(const Pose &a, const Pose &b);
double positionDifference(const Pose &a, const Pose &b, const Pose &body);
Pose initialTransform(const Eigen::Vector3d &position, double yaw_deg, const Pose &odom);
bool finitePose(const Pose &pose);

class Registration {
public:
  Registration(Cloud::ConstPtr map, const Settings &settings);
  ~Registration();
  Result align(Cloud::ConstPtr source, const Pose &seed, const Pose &odom);
  std::size_t mapPoints() const;
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

class Tracker {
public:
  explicit Tracker(const Settings &settings);
  void initialize(const Pose &seed);
  void startSearching(const std::string &reason);
  void proposeGlobalSeed(const Pose &seed);
  bool hasTracked() const { return ever_tracking_; }
  Pose seed() const;
  bool observe(Result &result, const Pose &odom, double now);
  void reject(const std::string &reason);
  void expire(double now);
  void error(const std::string &reason);
  bool valid(double now) const;
  const Pose &transform() const { return accepted_; }
  const std::string &state() const { return state_; }
  const std::string &reason() const { return reason_; }
  double lastValidAge(double now) const;
  int streak() const { return streak_; }
private:
  Settings settings_;
  Pose accepted_ = Pose::Identity();
  Pose pending_ = Pose::Identity();
  bool initialized_ = false;
  bool ever_tracking_ = false;
  bool pending_valid_ = false;
  int streak_ = 0;
  double last_good_ = -1.0;
  double last_candidate_ = -1.0;
  std::string state_ = "INITIALIZING";
  std::string reason_ = "waiting_for_odometry";
};
}  // namespace livo2_localization
