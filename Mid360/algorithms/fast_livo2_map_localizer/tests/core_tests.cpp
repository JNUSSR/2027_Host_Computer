#include "fast_livo2_map_localizer/core.h"
#include <pcl/common/transforms.h>
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace livo2_localization;
void check(bool value, const char *message) {
  if (!value) throw std::runtime_error(message);
}
Result candidate(double x = 0) {
  Result result;
  result.good = true;
  result.transform.translation().x() = x;
  result.reason = "quality_passed";
  return result;
}
void trackerTests() {
  Settings settings;
  Tracker tracker(settings);
  const Pose body = Pose::Identity();
  tracker.initialize(body);
  for (int i = 0; i < 2; ++i) {
    auto result = candidate(.1);
    check(!tracker.observe(result, body, 1 + .4*i), "Initialization needs confirmations");
    check(!tracker.valid(1 + .4*i), "Pending pose must be invalid");
    check(tracker.lastValidAge(1 + .4*i) < 0, "Pending is not a valid timestamp");
  }
  auto result = candidate(.1);
  check(tracker.observe(result, body, 1.8), "Third consistent match must initialize");
  check(tracker.valid(1.8), "Accepted pose must be valid");
  result = candidate(5);
  check(!tracker.observe(result, body, 2), "Reject large jumps");
  check(tracker.state() == "LOST", "Jump must invalidate output");
  check(std::abs(tracker.transform().translation().x() - .1) < 1e-10,
      "Rejected correction must not change transform");
  for (int i = 0; i < 3; ++i) {
    result = candidate(.12);
    check(tracker.observe(result, body, 2.1 + .4*i) == (i == 2),
        "Recovery needs confirmations");
    tracker.expire(2.11 + .4*i);
  }
  tracker.expire(4);
  check(!tracker.valid(4) && tracker.state() == "LOST", "Stale pose must be lost");
  tracker.error("test_error");
  result = candidate(.1);
  check(!tracker.observe(result, body, 4.1) && tracker.state() == "ERROR",
      "Errors require restart");
  Pose odom = Pose::Identity();
  odom.translation() = Eigen::Vector3d(12, 6, .1);
  odom.linear() = Eigen::AngleAxisd(.5, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const auto transform = initialTransform(Eigen::Vector3d(1, 2, 3), -90, odom);
  const Pose actual = transform * odom;
  check((actual.translation() - Eigen::Vector3d(1, 2, 3)).norm() < 1e-9,
      "Initial position is body position");
  check(std::abs(std::atan2(actual.linear()(1,0), actual.linear()(0,0)) +
      std::acos(-1.0)/2) < 1e-9, "Initial yaw must anchor odometry");
  Settings invalid;
  invalid.rate = std::nan("");
  bool threw = false;
  try { invalid.validate(); } catch (const std::invalid_argument &) { threw = true; }
  check(threw, "NaN settings must be rejected");
  Tracker lever_tracker(settings);
  lever_tracker.initialize(Pose::Identity());
  for (int i = 0; i < 3; ++i) {
    result = candidate();
    lever_tracker.observe(result, body, 1 + .4*i);
  }
  Pose distant_body = Pose::Identity();
  distant_body.translation().x() = 10;
  result = candidate();
  result.transform.linear() = Eigen::AngleAxisd(.05,
      Eigen::Vector3d::UnitZ()).toRotationMatrix();
  check(!lever_tracker.observe(result, distant_body, 2.1),
      "Translation gate must be measured at current body position");
  check(result.reason == "correction_too_large", "Lever-arm correction must be rejected");

  Tracker inconsistent(settings);
  inconsistent.initialize(Pose::Identity());
  for (int i = 0; i < 8; ++i) {
    result = candidate(i % 2 ? .4 : .1);
    check(!inconsistent.observe(result, body, 1 + .4*i),
        "Inconsistent candidates must never initialize");
  }
  check(inconsistent.state() == "INITIALIZING" && inconsistent.streak() == 1,
      "Consistency confirmation must reset");
}
Cloud::Ptr room(bool flat) {
  auto cloud = pcl::make_shared<Cloud>();
  for (int i = 0; i < 48; ++i) for (int j = 0; j < 40; ++j) {
    const float a = -2.4f + i * .1f, b = -2.0f + j * .1f;
    cloud->push_back(pcl::PointXYZ(a, b, -1));
    if (!flat) {
      cloud->push_back(pcl::PointXYZ(2.5f, a, b + 1));
      cloud->push_back(pcl::PointXYZ(a, 2.0f, b + 1));
    }
  }
  return cloud;
}
void registrationTests() {
  Settings settings;
  auto map = room(false);
  Registration registration(map, settings);
  Pose expected = Pose::Identity();
  expected.translation() = Eigen::Vector3d(.12, -.08, .05);
  expected.linear() = Eigen::AngleAxisd(.025, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  auto source = pcl::make_shared<Cloud>();
  pcl::transformPointCloud(*map, *source, expected.inverse().matrix().cast<float>());
  auto result = registration.align(source, Pose::Identity(), Pose::Identity());
  std::cout << "Room " << result.reason << " rmse=" << result.rmse
      << " geometry=" << result.geometry_ratio << std::endl;
  check(result.good, "Three-plane room should register");
  check((result.transform.translation() - expected.translation()).norm() < .04,
      "Registration translation is inaccurate");
  check(rotationDegrees(result.transform, expected) < 1, "Registration yaw is inaccurate");
  auto plane = room(true);
  Registration flat(plane, settings);
  result = flat.align(plane, Pose::Identity(), Pose::Identity());
  check(!result.good && result.reason == "weak_geometry", "Single plane is degenerate");
  result = registration.align(pcl::make_shared<Cloud>(), Pose::Identity(), Pose::Identity());
  check(!result.good && result.reason == "too_few_source_points", "Empty cloud must fail");
  Pose far = Pose::Identity();
  far.translation().x() = 100;
  result = registration.align(map, far, Pose::Identity());
  check(!result.good && result.reason == "no_local_map", "Distant initialization must fail");
}
int main() {
  try {
    trackerTests();
    registrationTests();
    std::cout << "All localizer core tests passed" << std::endl;
    return 0;
  } catch (const std::exception &error) {
    std::cerr << error.what() << std::endl;
    return 1;
  }
}
