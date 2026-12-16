#include "fast_livo2_map_localizer/core.h"

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <mutex>
#include <sstream>
#include <thread>

namespace livo2_localization {
namespace {
double clockSeconds() {
  return std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
}
int64_t stampNs(const builtin_interfaces::msg::Time &stamp) {
  return static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
}
std::string centimeters(double meters) {
  std::ostringstream out;
  out << std::fixed << std::setprecision(2) << meters * 100.0;
  return out.str();
}
void writePose(std::ostream &out, const Pose &pose) {
  const auto &p = pose.translation();
  const Eigen::Quaterniond q(pose.linear());
  out << centimeters(p.x()) << ',' << centimeters(p.y()) << ','
      << centimeters(p.z()) << ','
      << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w();
}
geometry_msgs::msg::Pose poseMessage(const Pose &pose) {
  geometry_msgs::msg::Pose message;
  const Eigen::Quaterniond q(pose.linear());
  message.position.x = pose.translation().x();
  message.position.y = pose.translation().y();
  message.position.z = pose.translation().z();
  message.orientation.x = q.x();
  message.orientation.y = q.y();
  message.orientation.z = q.z();
  message.orientation.w = q.w();
  return message;
}
}

class MapLocalizer : public rclcpp::Node {
public:
  MapLocalizer() : Node("fast_livo2_map_localizer") {
    const auto &overrides = get_node_parameters_interface()->get_parameter_overrides();
    for (const auto *name : {"initial_pose.x", "initial_pose.y", "initial_pose.z",
        "fine_leaf", "coarse_leaf", "min_range", "max_range", "coarse_distance",
        "fine_distance", "inlier_distance", "max_rmse", "initial_translation",
        "tracking_translation", "consistency_translation"})
      if (overrides.count(name))
        throw std::invalid_argument(
            std::string("Legacy meter parameter: ") + name +
            ". Multiply its value by 100 and append _cm to the parameter name.");
#define PARAM(name) settings_.name = declare_parameter(#name, settings_.name)
#define DISTANCE_PARAM(name) \
    settings_.name = declare_parameter(#name "_cm", settings_.name * 100.0) / 100.0
    DISTANCE_PARAM(fine_leaf); DISTANCE_PARAM(coarse_leaf);
    DISTANCE_PARAM(min_range); DISTANCE_PARAM(max_range);
    DISTANCE_PARAM(coarse_distance); DISTANCE_PARAM(fine_distance); DISTANCE_PARAM(inlier_distance);
    PARAM(min_inlier_ratio); DISTANCE_PARAM(max_rmse); PARAM(min_geometry_ratio);
    PARAM(min_inliers); PARAM(max_iterations); DISTANCE_PARAM(initial_translation);
    PARAM(initial_rotation_deg); DISTANCE_PARAM(tracking_translation); PARAM(tracking_rotation_deg);
    PARAM(max_tilt_deg); DISTANCE_PARAM(consistency_translation); PARAM(consistency_rotation_deg);
    PARAM(confirmations); PARAM(timeout); PARAM(rate);
#undef DISTANCE_PARAM
#undef PARAM
    settings_.validate();
    tracker_ = std::make_unique<Tracker>(settings_);
    initial_position_ = Eigen::Vector3d(declare_parameter("initial_pose.x_cm", 0.0),
        declare_parameter("initial_pose.y_cm", 0.0),
        declare_parameter("initial_pose.z_cm", 0.0)) / 100.0;
    initial_yaw_ = declare_parameter("initial_pose.yaw_deg", 0.0);
    if (!initial_position_.allFinite() || !std::isfinite(initial_yaw_))
      throw std::invalid_argument("Initial pose must be finite");
    const std::string map_path = declare_parameter("map_pcd", std::string());
    auto map = pcl::make_shared<Cloud>();
    if (map_path.empty() || pcl::io::loadPCDFile(map_path, *map) < 0)
      throw std::runtime_error("Cannot load map_pcd " + map_path);
    registration_ = std::make_unique<Registration>(map, settings_);
    const char *home = std::getenv("HOME");
    const std::string default_log = std::string(home ? home : "/tmp") +
        "/.ros/log/fast_livo2_map_localizer_" + std::to_string(
        std::chrono::system_clock::now().time_since_epoch().count());
    const auto directory = std::filesystem::path(declare_parameter("log_directory", default_log));
    std::filesystem::create_directories(directory);
    // Refuse to overwrite earlier trajectories even when launched without the wrapper.
    for (const auto *name : {"local_trajectory.csv", "map_trajectory.csv", "matches.csv",
                            "state_changes.csv"})
      if (std::filesystem::exists(directory / name))
        throw std::runtime_error("Log file already exists in " + directory.string());
    local_log_.open(directory / "local_trajectory.csv");
    map_log_.open(directory / "map_trajectory.csv");
    match_log_.open(directory / "matches.csv");
    state_log_.open(directory / "state_changes.csv");
    for (auto *file : {&local_log_, &map_log_, &match_log_, &state_log_}) {
      if (!*file) throw std::runtime_error("Cannot create localization logs");
      *file << std::setprecision(16);
    }
    local_log_ << "stamp_ns,elapsed_s,x_cm,y_cm,z_cm,qx,qy,qz,qw\n";
    map_log_ << "stamp_ns,elapsed_s,x_cm,y_cm,z_cm,qx,qy,qz,qw\n";
    match_log_ << "stamp_ns,elapsed_s,processing_ms,source_points,inliers,inlier_ratio,"
        "rmse_cm,geometry_ratio,correction_cm,correction_deg,tilt_deg,accepted,state,reason,"
        "replaced_clouds,sensor_lag_s,tx_cm,ty_cm,tz_cm,qx,qy,qz,qw\n";
    state_log_ << "elapsed_s,state,reason,last_valid_age_s,confirmations\n";
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
        "/mid360_localization/map_pose", 10);
    status_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
        "/mid360_localization/status", rclcpp::QoS(1).transient_local());
    const auto odom_topic = declare_parameter("odom_topic",
        std::string("/mid360_live/fastlivo2/odom"));
    const auto cloud_topic = declare_parameter("cloud_topic",
        std::string("/mid360_live/fastlivo2/cloud_registered"));
    const auto imu_topic = declare_parameter("imu_topic", std::string("/livox/imu"));
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(imu_topic,
        rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Imu::ConstSharedPtr message) {
          std::lock_guard<std::mutex> guard(mutex_);
          latest_imu_stamp_ = stampNs(message->header.stamp);
          imu_received_ = clockSeconds();
          if (has_odom_ && inputLag(clockSeconds()) > settings_.timeout)
            tracker_->reject("upstream_data_lag");
        });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(odom_topic,
        rclcpp::SensorDataQoS().keep_last(100),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr message) { odometry(message); });
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(cloud_topic,
        rclcpp::SensorDataQoS().keep_last(1),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {
          std::lock_guard<std::mutex> guard(mutex_);
          if (tracker_->state() == "ERROR") return;
          if (cloud_) ++replaced_;
          cloud_ = message;
          cloud_received_ = clockSeconds();
          changed_.notify_one();
        });
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] { tick(); });
    worker_ = std::thread([this] { work(); });
    RCLCPP_INFO(get_logger(), "LOCALIZER_READY map_points=%zu log=%s",
        registration_->mapPoints(), directory.c_str());
    std::cout << "LOCALIZER_READY" << std::endl;
  }

  ~MapLocalizer() override {
    {
      std::lock_guard<std::mutex> guard(mutex_);
      stopping_ = true;
    }
    changed_.notify_all();
    if (worker_.joinable()) worker_.join();
  }

private:
  struct Odom {
    Pose pose;
    builtin_interfaces::msg::Time stamp;
    std::string frame;
    double received;
  };
  void odometry(nav_msgs::msg::Odometry::ConstSharedPtr message) {
    std::lock_guard<std::mutex> guard(mutex_);
    if (tracker_->state() == "ERROR") return;
    const auto &p = message->pose.pose.position;
    const auto &q = message->pose.pose.orientation;
    Eigen::Quaterniond quaternion(q.w, q.x, q.y, q.z);
    Pose pose = Pose::Identity();
    pose.translation() = Eigen::Vector3d(p.x, p.y, p.z);
    if (!pose.translation().allFinite() || !quaternion.coeffs().allFinite() ||
        std::abs(quaternion.norm() - 1.0) > 0.01) {
      tracker_->error("invalid_odometry");
      return;
    }
    pose.linear() = quaternion.normalized().toRotationMatrix();
    const auto stamp = stampNs(message->header.stamp);
    if (stamp <= 0 || message->header.frame_id.empty() || message->child_frame_id.empty()) {
      tracker_->error("invalid_odometry_header");
      return;
    }
    if (has_odom_ && (message->header.frame_id != latest_.frame ||
        message->child_frame_id != child_frame_ || stamp < latest_stamp_)) {
      tracker_->error("odometry_reset_restart_required");
      return;
    }
    if (has_odom_ && stamp == latest_stamp_) return;
    const auto now = clockSeconds();
    latest_ = {pose, message->header.stamp, message->header.frame_id, now};
    latest_stamp_ = stamp;
    child_frame_ = message->child_frame_id;
    if (!has_odom_) tracker_->initialize(initialTransform(initial_position_, initial_yaw_, pose));
    has_odom_ = true;
    odometry_[stamp] = latest_;
    while (odometry_.size() > 400) odometry_.erase(odometry_.begin());
    local_log_ << stamp << ',' << now - started_ << ',';
    writePose(local_log_, pose);
    local_log_ << '\n';
    tracker_->expire(now);
    if (inputLag(now) > settings_.timeout) tracker_->reject("upstream_data_lag");
    if (tracker_->valid(now)) {
      geometry_msgs::msg::PoseStamped output;
      output.header.stamp = message->header.stamp;
      output.header.frame_id = "map";
      const Pose map_pose = tracker_->transform() * pose;
      output.pose = poseMessage(map_pose);
      pose_pub_->publish(output);
      map_log_ << stamp << ',' << now - started_ << ',';
      writePose(map_log_, map_pose);
      map_log_ << '\n';
    }
    changed_.notify_one();
  }

  void tick() {
    std::lock_guard<std::mutex> guard(mutex_);
    const auto now = clockSeconds();
    tracker_->expire(now);
    if (has_odom_ && now - latest_.received > settings_.timeout)
      tracker_->reject("odometry_stale");
    if (has_odom_ && inputLag(now) > settings_.timeout)
      tracker_->reject("upstream_data_lag");
    diagnostic_msgs::msg::DiagnosticArray message;
    message.header.stamp = get_clock()->now();
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "mid360_map_localization";
    status.hardware_id = "fast_livo2_map_localizer";
    status.level = tracker_->state() == "TRACKING" ? 0 :
        (tracker_->state() == "INITIALIZING" ? 1 : 2);
    status.message = tracker_->state();
    auto add = [&](const std::string &key, const std::string &value) {
      diagnostic_msgs::msg::KeyValue item;
      item.key = key;
      item.value = value;
      status.values.push_back(item);
    };
    add("state", tracker_->state());
    add("reason", tracker_->reason());
    add("last_valid_age_s", std::to_string(tracker_->lastValidAge(now)));
    add("confirmations", std::to_string(tracker_->streak()));
    add("required_confirmations", std::to_string(settings_.confirmations));
    add("processing_ms", std::to_string(last_result_.processing_ms));
    add("inlier_ratio", std::to_string(last_result_.inlier_ratio));
    add("rmse_cm", centimeters(last_result_.rmse));
    add("geometry_ratio", std::to_string(last_result_.geometry_ratio));
    add("replaced_clouds", std::to_string(replaced_));
    add("sensor_lag_s", std::to_string(has_odom_ ? inputLag(now) : -1.0));
    add("ready", "true");
    message.status.push_back(status);
    status_pub_->publish(message);
    const auto state_key = tracker_->state() + "/" + tracker_->reason();
    if (state_key != last_state_) {
      state_log_ << now - started_ << ',' << tracker_->state() << ',' << tracker_->reason()
          << ',' << tracker_->lastValidAge(now) << ',' << tracker_->streak() << '\n';
      RCLCPP_INFO(get_logger(), "%s %s", tracker_->state().c_str(), tracker_->reason().c_str());
      last_state_ = state_key;
    }
    local_log_.flush(); map_log_.flush(); match_log_.flush(); state_log_.flush();
  }

  void work() {
    try {
      double next_attempt = 0.0;
      std::unique_lock<std::mutex> lock(mutex_);
      while (!stopping_) {
        changed_.wait_for(lock, std::chrono::milliseconds(20));
        if (stopping_) break;
        const auto now = clockSeconds();
        if (tracker_->state() == "ERROR" || !cloud_ || !has_odom_ || now < next_attempt)
          continue;
        const auto stamp = stampNs(cloud_->header.stamp);
        if (stamp <= last_attempt_stamp_) {
          cloud_.reset();
          continue;
        }
        const auto paired = odometry_.find(stamp);
        if (paired == odometry_.end()) {
          if (latest_stamp_ > stamp || now - cloud_received_ > settings_.timeout) {
            tracker_->reject("cloud_odometry_not_synchronized");
            cloud_.reset();
          }
          continue;
        }
        const auto message = cloud_;
        const Odom odom = paired->second;
        last_attempt_stamp_ = stamp;
        const double received = cloud_received_;
        cloud_.reset();
        next_attempt = now + 1.0 / settings_.rate;
        if (message->header.frame_id != odom.frame) {
          tracker_->error("cloud_odometry_frame_mismatch");
          continue;
        }
        const Pose seed = tracker_->seed();
        lock.unlock();
        auto source = pcl::make_shared<Cloud>();
        pcl::fromROSMsg(*message, *source);
        Result result = registration_->align(source, seed, odom.pose);
        lock.lock();
        if (stopping_) break;
        const auto finished = clockSeconds();
        if (finished - received > settings_.timeout ||
            finished - latest_.received > settings_.timeout ||
            (latest_stamp_ - stamp) * 1e-9 > settings_.timeout) {
          result.good = false;
          result.reason = "registration_result_stale";
        }
        if (inputLag(finished) > settings_.timeout) {
          result.good = false;
          result.reason = "upstream_data_lag";
        }
        const bool accepted = tracker_->observe(result, odom.pose, finished);
        last_result_ = result;
        match_log_ << stamp << ',' << finished - started_ << ',' << result.processing_ms
            << ',' << result.source_points << ',' << result.inliers << ',' << result.inlier_ratio
            << ',' << centimeters(result.rmse) << ',' << result.geometry_ratio
            << ',' << centimeters(result.translation)
            << ',' << result.rotation_deg << ',' << result.tilt_deg << ',' << accepted
            << ',' << tracker_->state() << ',' << result.reason << ',' << replaced_
            << ',' << inputLag(finished) << ',';
        writePose(match_log_, result.transform);
        match_log_ << '\n';
      }
    } catch (const std::exception &error) {
      std::lock_guard<std::mutex> guard(mutex_);
      tracker_->error("registration_exception");
      RCLCPP_ERROR(get_logger(), "Registration failed: %s", error.what());
    }
  }

  double inputLag(double now) const {
    if (latest_imu_stamp_ <= 0 || now - imu_received_ > settings_.timeout) return 0.0;
    return std::max(0.0, (latest_imu_stamp_ - latest_stamp_) * 1e-9);
  }

  Settings settings_;
  std::unique_ptr<Tracker> tracker_;
  std::unique_ptr<Registration> registration_;
  Eigen::Vector3d initial_position_;
  double initial_yaw_ = 0.0;
  const double started_ = clockSeconds();
  std::mutex mutex_;
  std::condition_variable changed_;
  std::thread worker_;
  bool stopping_ = false, has_odom_ = false;
  Odom latest_;
  int64_t latest_stamp_ = 0;
  int64_t last_attempt_stamp_ = 0;
  int64_t latest_imu_stamp_ = 0;
  double imu_received_ = 0.0;
  std::string child_frame_, last_state_;
  std::map<int64_t, Odom> odometry_;
  sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud_;
  double cloud_received_ = 0.0;
  std::size_t replaced_ = 0;
  Result last_result_;
  std::ofstream local_log_, map_log_, match_log_, state_log_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace livo2_localization

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<livo2_localization::MapLocalizer>());
  } catch (const std::exception &error) {
    std::cerr << "Localizer startup/runtime error: " << error.what() << std::endl;
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
