#pragma once

#include <chrono>
#include <fstream>
#include <map>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include "common/ds.h"

namespace LI2Sup {
class ESKF;

// Localization only. Called by the mutually exclusive sensor/timer group, never by the search worker.
class LocalizationMonitor {
 public:
  enum class State : uint8_t { Initializing = 0, Normal = 1, SensorError = 2, Lost = 3 };
  explicit LocalizationMonitor(rclcpp::Node& node);
  State state() const { return state_; }
  // Without the watchdog, a stalled stream can leave the other queue growing even in NORMAL.
  bool limitSensorBuffers() const { return !sensor_check_enabled_ || state_ != State::Normal; }
  bool imu(const IMUData& sample);
  bool lidarPoints(size_t raw_points, double stamp);
  bool lidar(const LidarData& scan);
  void onSynchronized();
  void poll(bool searching);
  bool takeSensorReset();
  bool takeClockReset();
  void resetTracking();
  void initializing(const char* reason);
  bool observe(const ESKF& filter, const DynamicState* predicted, bool updated,
               size_t matches, size_t total, bool has_imu);

 private:
  using Clock = std::chrono::steady_clock;
  using Time = Clock::time_point;
  struct Stream {
    Time received{};
    double stamp = -1.;
    int bad = 0;
  };
  bool check(Stream& stream, double stamp, const char* issue, double value, double threshold = 0);
  void sensorError(const char* reason, double value, double limit, int count = 0, int required = 0);
  void transition(State next, const char* reason, const std::string& details = {});
  void publish();
  void record(const std::string& text);
  void warn(const char* reason, double value, double limit, int count = 0);
  bool lost(const char* reason, const std::string& details);

  bool lost_check_enabled_, sensor_check_enabled_;
  int normal_confirm_frames_, stable_frames_ = 0;
  double max_xy_, max_z_, critical_xy_, critical_z_, min_ratio_;
  int velocity_frames_, match_frames_, xy_ = 0, z_ = 0, match_ = 0;
  double imu_timeout_, lidar_timeout_, sync_timeout_, imu_gap_, imu_rollback_, lidar_gap_;
  double max_acc_g_, max_gyro_;
  int imu_fail_, lidar_fail_, min_points_, recover_frames_, recovered_ = 0;
  Stream imu_, lidar_;
  bool reset_pending_ = false, clock_reset_ = false;
  State state_ = State::Initializing;
  Time sync_time_{}, heartbeat_{}, sample_time_{};
  std::map<std::string, Time> warnings_;
  rclcpp::Logger logger_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr status_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr diagnostics_;
  std::ofstream log_;
};
}  // namespace LI2Sup
