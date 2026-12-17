#include "fast_livo2_map_localizer/global_search.h"
#include <pcl/common/transforms.h>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace livo2_localization;
void check(bool value, const char *message) {
  if (!value) throw std::runtime_error(message);
}
Cloud::Ptr asymmetricRoom() {
  auto cloud = pcl::make_shared<Cloud>();
  for (int i = 0; i <= 64; ++i) for (int j = 0; j <= 40; ++j) {
    const float a = -3.2f + i * .1f, b = -2.0f + j * .1f;
    cloud->push_back(pcl::PointXYZ(a, b, -1));
    cloud->push_back(pcl::PointXYZ(a, 2.0f, b + 1));
    if (a < -.6f || a > .5f || b > .2f)
      cloud->push_back(pcl::PointXYZ(-3.2f, a * .6f, b + 1));
    if (i < 22 && j < 18) {
      cloud->push_back(pcl::PointXYZ(.6f + i * .06f, -.8f, -.9f + j * .08f));
      cloud->push_back(pcl::PointXYZ(.6f, -.8f + i * .04f, -.9f + j * .08f));
      cloud->push_back(pcl::PointXYZ(.6f + i * .06f, -.8f + j * .04f, .46f));
    }
  }
  return cloud;
}
Result candidate(double x, double ratio = .9) {
  Result result;
  result.good = result.converged = true;
  result.transform.translation().x() = x;
  result.inlier_ratio = ratio;
  result.rmse = .04;
  return result;
}
void selectionTests() {
  auto a = candidate(0), b = candidate(4), duplicate = candidate(.02, .89);
  auto selected = selectGlobalCandidate(
      {{a, .9}, {b, .88}, {duplicate, .89}}, Pose::Identity(), .05);
  check(!selected.good && selected.reason == "ambiguous_global_candidates",
      "Similar competing places must be rejected");
  selected = selectGlobalCandidate({{a, .9}, {b, .7}}, Pose::Identity(), .05);
  check(selected.good, "A separated best candidate should pass");
  selected = selectGlobalCandidate({{a, .9}, {duplicate, .89}}, Pose::Identity(), .05);
  check(selected.good && selected.candidates.size() == 1, "Deduplicate the same place");
  check(!selectGlobalCandidate({}, Pose::Identity(), .05).good, "No candidate must fail");
  check(candidateScore(a, .2) > candidateScore(candidate(0, .7), .2),
      "Higher overlap should score higher");
  GlobalSettings settings;
  Pose moved = Pose::Identity();
  moved.translation().x() = .11;
  check(searchMotionExceeded(Pose::Identity(), moved, settings), "Detect startup movement");
  Tracker tracker(Settings{});
  tracker.startSearching("test");
  check(tracker.state() == "SEARCHING" && !tracker.valid(0), "Search cannot publish poses");
  Pose seed = Pose::Identity();
  seed.translation().x() = 5;
  seed.linear() = Eigen::AngleAxisd(1.57, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  tracker.proposeGlobalSeed(seed);
  check(!tracker.valid(0), "A global proposal is not a valid pose");
  for (int i = 0; i < 3; ++i) {
    Result result = candidate(5);
    result.transform = seed;
    check(tracker.observe(result, Pose::Identity(), 1 + .3*i) == (i == 2),
        "Global proposal must require three confirmations without origin gating");
  }
  const auto accepted = tracker.transform();
  tracker.startSearching("must_be_ignored");
  tracker.proposeGlobalSeed(Pose::Identity());
  check(tracker.hasTracked() && tracker.state() == "TRACKING" &&
      positionDifference(accepted, tracker.transform(), Pose::Identity()) < 1e-9,
      "Never run global startup again after tracking");
}
void searchTests() {
  Settings settings;
  GlobalSettings global;
  global.max_iterations = 16384;
  global.budget_s = 12;
  auto map = asymmetricRoom();
  GlobalSearch search(map, settings, global);
  Registration registration(map, settings);
  for (int yaw : {0, 90, 180, 270}) {
    Pose body = Pose::Identity();
    body.translation() = Eigen::Vector3d(.8, -.4, .02);
    body.linear() = Eigen::AngleAxisd(yaw * std::acos(-1.0) / 180,
        Eigen::Vector3d::UnitZ()).toRotationMatrix();
    Pose odom = Pose::Identity();
    odom.translation() = Eigen::Vector3d(2, -1, 0);
    odom.linear() = Eigen::AngleAxisd(.27, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Pose expected = body * odom.inverse();
    auto source = pcl::make_shared<Cloud>();
    pcl::transformPointCloud(*map, *source, expected.inverse().matrix().cast<float>());
    const auto result = search.search(source, odom, registration, 100 + yaw);
    std::cout << "Yaw " << yaw << " " << result.reason << " candidates="
        << result.candidates.size() << " ms=" << result.processing_ms << std::endl;
    check(result.good, "Asymmetric room must initialize at all four headings");
    check(positionDifference(result.transform, expected, odom) < .10,
        "Global body position error exceeds 10 cm");
    check(rotationDegrees(result.transform, expected) < 2,
        "Global orientation error exceeds 2 degrees");
  }
  auto cancelled = search.search(map, Pose::Identity(), registration, 1, [] { return true; });
  check(!cancelled.good && cancelled.reason == "search_cancelled", "Cancel must be honored");
  auto empty = search.search(pcl::make_shared<Cloud>(), Pose::Identity(), registration, 1);
  check(!empty.good && empty.reason == "too_few_source_features", "Empty scan must fail");
  int polls = 0;
  auto interrupted = search.search(map, Pose::Identity(), registration, 1,
      [&] { return ++polls > 4; });
  check(!interrupted.good && interrupted.reason == "search_cancelled",
      "Cancel between search batches");
  auto plane = pcl::make_shared<Cloud>();
  for (const auto &point : *map) if (point.z == -1) plane->push_back(point);
  auto degenerate = search.search(plane, Pose::Identity(), registration, 2);
  check(!degenerate.good, "A single plane must not initialize");

  auto unrelated = pcl::make_shared<Cloud>();
  for (int latitude = -14; latitude <= 14; ++latitude)
    for (int longitude = 0; longitude < 64; ++longitude) {
      const double a = latitude * std::acos(-1.0) / 30;
      const double b = longitude * 2 * std::acos(-1.0) / 64;
      unrelated->push_back(pcl::PointXYZ(
          .8 * std::cos(a) * std::cos(b), .8 * std::cos(a) * std::sin(b), .8 * std::sin(a)));
    }
  auto wrong = search.search(unrelated, Pose::Identity(), registration, 21);
  std::cout << "Unrelated geometry " << wrong.reason << std::endl;
  check(!wrong.good, "Geometry unrelated to the map must not initialize");

  auto repeated = pcl::make_shared<Cloud>(*map);
  for (auto point : *map) {
    point.x += 10;
    repeated->push_back(point);
  }
  Registration repeated_registration(repeated, settings);
  GlobalSearch repeated_search(repeated, settings, global);
  auto ambiguous = repeated_search.search(map, Pose::Identity(), repeated_registration, 7);
  std::cout << "Repeated room " << ambiguous.reason << " candidates="
      << ambiguous.candidates.size() << " gap=" << ambiguous.score_gap << std::endl;
  check(!ambiguous.good && ambiguous.reason == "ambiguous_global_candidates",
      "Repeated rooms must remain ambiguous");
}
int main() {
  try {
    selectionTests();
    searchTests();
    std::cout << "All global search tests passed" << std::endl;
    return 0;
  } catch (const std::exception &error) {
    std::cerr << error.what() << std::endl;
    return 1;
  }
}
