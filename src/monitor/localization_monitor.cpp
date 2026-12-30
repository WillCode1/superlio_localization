#include "monitor/localization_monitor.h"
#include "backend/utility/color.h"
#include "lio/ESKF.h"

#include <cmath>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <numbers>
#include <sstream>
#include <utility>

namespace LI2Sup {
using namespace std::chrono_literals;

LocalizationMonitor::LocalizationMonitor(rclcpp::Node& node) : logger_(node.get_logger()) {
  const std::string prefix = "lio.localization.";
  auto positive = [&](const char* key, auto value) {
    const auto v = node.declare_parameter<decltype(value)>(prefix + key, value);
    if (!std::isfinite(v) || v <= 0) throw std::invalid_argument(prefix + key + " must be positive");
    return v;
  };
  lost_check_enabled_ = node.declare_parameter(prefix + "lost_check_enable", true);
  sensor_check_enabled_ = node.declare_parameter(prefix + "sensor_check_enable", true);
  normal_confirm_frames_ = positive("normal_confirm_frames", 10);
  max_xy_ = positive("max_velocity_xy", 1.2);
  max_z_ = positive("max_velocity_z", 0.8);
  critical_xy_ = positive("critical_velocity_xy", 3.0);
  critical_z_ = positive("critical_velocity_z", 2.0);
  if (critical_xy_ < max_xy_ || critical_z_ < max_z_)
    throw std::invalid_argument(prefix + "critical_velocity_xy/z must not be below the corresponding max_velocity_xy/z");
  velocity_frames_ = positive("velocity_fail_frames", 3);
  match_frames_ = positive("match_fail_frames", 5);
  min_ratio_ = node.declare_parameter(prefix + "min_match_ratio", 0.2);
  if (!(min_ratio_ >= 0 && min_ratio_ <= 1))
    throw std::invalid_argument(prefix + "min_match_ratio must be in [0,1]");

  imu_timeout_ = positive("imu_timeout", 0.3);
  lidar_timeout_ = positive("lidar_timeout", 0.5);
  sync_timeout_ = positive("sync_timeout", 1.0);
  imu_gap_ = positive("imu_gap", 0.05);
  imu_rollback_ = positive("imu_rollback", 0.02);
  lidar_gap_ = positive("lidar_gap", 0.2);
  imu_fail_ = positive("imu_fail_samples", 3);
  lidar_fail_ = positive("lidar_fail_frames", 3);
  recover_frames_ = positive("recover_frames", 3);
  min_points_ = positive("min_lidar_points", 10);
  max_acc_g_ = positive("max_acceleration", 4.0);
  if (g_lidar_type != LIVOX && (!std::isfinite(g_gravity_norm) || g_gravity_norm <= 0))
    throw std::invalid_argument("lio.sensor.gravity_norm must be positive for IMU conversion to g");
  max_gyro_ = positive("max_angular_velocity", 6.0);

  const auto dir = node.declare_parameter<std::string>(prefix + "log_dir", "");
  if (!dir.empty()) {
    const auto path = std::filesystem::path(dir);
    std::filesystem::create_directories(path);
    const auto file = path / "health.log";
    log_.open(file, std::ios::app);
    if (!log_) throw std::runtime_error("Cannot open localization log: " + file.string());
    RCLCPP_INFO(logger_, "Localization monitor log: %s", file.c_str());
  }
  status_ = node.create_publisher<std_msgs::msg::UInt8>("/localization/status", rclcpp::QoS(1).transient_local());
  diagnostics_ = node.create_publisher<std_msgs::msg::String>("/localization/diagnostics", 20);
  transition(State::Initializing, "startup");
}

void LocalizationMonitor::record(const std::string& text) {
  std_msgs::msg::String msg;
  msg.data = text;
  diagnostics_->publish(msg);
  if (log_.is_open()) {
    const auto now = std::chrono::system_clock::now();
    const auto time = std::chrono::system_clock::to_time_t(now);
    std::tm local{};
    localtime_r(&time, &local);
    log_ << std::put_time(&local, "%F %T") << ' ' << text << std::endl;
    if (!log_) {
      log_.close();
      RCLCPP_ERROR(logger_, "Localization log write failed; diagnostics topic remains active");
    }
  }
}

void LocalizationMonitor::publish() {
  std_msgs::msg::UInt8 msg;
  msg.data = static_cast<uint8_t>(state_);
  status_->publish(msg);
  heartbeat_ = Clock::now();
}

// Keep small violations visible when rounding to three decimals would hide the difference.
static std::string measurements(double value, double limit, int count = 0, int required = 0) {
  std::ostringstream out;
  const bool close = value != limit && std::round(value * 1000) == std::round(limit * 1000);
  out << std::fixed << std::setprecision(close ? 9 : 3) << " value=" << value << " limit=";
  if (std::isfinite(value)) out << limit;
  else out << "finite";
  if (count) out << " consecutive=" << count;
  if (required) out << " required=" << required;
  return out.str();
}

void LocalizationMonitor::transition(State next, const char* reason, const std::string& details) {
  static const char* names[] = {"INITIALIZING", "NORMAL", "SENSOR_ERROR", "LOST"};
  stable_frames_ = 0;
  state_ = next;
  publish();
  const std::string text = std::string("state=") + names[static_cast<int>(next)] + " reason=" + reason + details;
  record(text);
  if (next == State::Lost) {
    RCLCPP_ERROR(logger_, RED "%s" RESET, text.c_str());
  } else if (next == State::SensorError) {
    RCLCPP_ERROR(logger_, RED "%s" RESET, text.c_str());
  } else if (next == State::Initializing) {
    RCLCPP_INFO(logger_, MAGENTA "%s" RESET, text.c_str());
  } else {
    RCLCPP_INFO(logger_, GREEN "%s" RESET, text.c_str());
  }
}

void LocalizationMonitor::warn(const char* reason, double value, double limit, int count) {
  const auto now = Clock::now();
  auto& last = warnings_[reason];
  if (last != Time{} && now - last < 1s) return;
  last = now;
  const std::string text = std::string("WARNING reason=") + reason + measurements(value, limit, count);
  record(text);
  RCLCPP_WARN(logger_, YELLOW "%s" RESET, text.c_str());
}

void LocalizationMonitor::sensorError(const char* reason, double value, double limit, int count, int required) {
  recovered_ = 0;
  if (state_ == State::SensorError) return;
  reset_pending_ = true;
  transition(State::SensorError, reason, measurements(value, limit, count, required));
}

bool LocalizationMonitor::takeSensorReset() {
  return std::exchange(reset_pending_, false);
}

bool LocalizationMonitor::takeClockReset() {
  return std::exchange(clock_reset_, false);
}

// Input callbacks retain a valid sample after a gap as the new integration baseline.
bool LocalizationMonitor::check(Stream& stream, double stamp, const char* issue, double value, double threshold) {
  if (!sensor_check_enabled_) {
    // Keep invalid or out-of-order input out of the synchronizer without raising a fault.
    if (issue || stamp <= stream.stamp) return false;
    stream.stamp = stamp;
    return true;
  }
  const bool is_imu = &stream == &imu_;
  const double rollback = is_imu ? imu_rollback_ : lidar_gap_;
  const int limit = is_imu ? imu_fail_ : lidar_fail_;
  const auto now = Clock::now();
  if (sync_time_ == Time{}) sync_time_ = imu_.received = lidar_.received = now;
  stream.received = now;
  const double prev_stamp = stream.stamp;
  const double dt = stamp - prev_stamp;
  // Allow for rounding when subtracting epoch timestamps stored as doubles.
  const bool imu_gap = is_imu && prev_stamp >= 0 && std::isfinite(stamp) && dt > imu_gap_ + 1e-6;
  const bool gap_only = imu_gap && !issue;
  bool accept = !issue;
  if (gap_only) {
    issue = "imu_gap";  // Count the gap, but keep the valid sample.
    value = dt;
    threshold = imu_gap_;
  } else if (!issue && prev_stamp >= 0) {
    if (dt < -rollback) {
      // A second clock jump during recovery also invalidates both queued time lines.
      // Flush buffers only, not the filter or the search worker a second time.
      clock_reset_ = state_ == State::SensorError;
      stream.stamp = -1.;
      sensorError(is_imu ? "imu_clock_rollback" : "lidar_clock_rollback", -dt, rollback);
      return false;
    }
    if (dt <= 0) {
      accept = false;
      issue = is_imu ? "imu_timestamp" : "lidar_timestamp";
      value = dt;
    } else if (!is_imu && dt > lidar_gap_ + 1e-6) {
      issue = "lidar_gap";
      value = dt;
      threshold = lidar_gap_;
    }
  }
  // A rejected magnitude/point count is not also a missing timestamp on the next packet.
  if (accept || (issue && std::isfinite(stamp) && stamp > stream.stamp && stamp > 0))
    stream.stamp = stamp;
  if (!issue) {
    stream.bad = 0;
    return true;
  }
  recovered_ = 0;
  stable_frames_ = 0;
  if (stream.bad < limit) ++stream.bad;
  // Log each gap without double-counting a simultaneous sample fault.
  if (imu_gap) {
    std::ostringstream out;
    out << std::setprecision(17) << "WARNING reason=imu_gap prev_stamp=" << prev_stamp
        << " stamp=" << stamp << std::fixed << std::setprecision(3)
        << " dt_ms=" << dt * 1000. << " limit_ms=" << imu_gap_ * 1000.
        << " consecutive=" << stream.bad
        << " IMU integration may be unreliable; risk of localization drift";
    record(out.str());
    RCLCPP_WARN(logger_, YELLOW "%s" RESET, out.str().c_str());
  }
  if (!gap_only) warn(issue, value, threshold, stream.bad);
  if (stream.bad >= limit) sensorError(issue, value, threshold, stream.bad, limit);
  return accept;
}

bool LocalizationMonitor::imu(const IMUData &sample) {
  // Livox reports g; other drivers report m/s^2. Only normalize the diagnostic value.
  // A shared per-axis limit is exceeded iff any absolute component exceeds it.
  // Propagate NaN so a bad component cannot be hidden by a finite maximum.
  double acc_g = sample.acc.cwiseAbs().maxCoeff<Eigen::PropagateNaN>();
  if (g_lidar_type != LIVOX) acc_g /= g_gravity_norm;
  const double gyro = sample.gyr.cwiseAbs().maxCoeff<Eigen::PropagateNaN>();
  if (!std::isfinite(sample.secs) || sample.secs < 0)
    return check(imu_, sample.secs, "imu_timestamp", sample.secs);
  if (!std::isfinite(acc_g) || !std::isfinite(gyro))
    return check(imu_, sample.secs, "imu_invalid", !std::isfinite(acc_g) ? acc_g : gyro);
  if (sensor_check_enabled_ && acc_g > max_acc_g_)
    return check(imu_, sample.secs, "imu_acceleration", acc_g, max_acc_g_);
  if (sensor_check_enabled_ && gyro > max_gyro_)
    return check(imu_, sample.secs, "imu_angular_velocity", gyro, max_gyro_);
  return check(imu_, sample.secs, nullptr, 0);
}

bool LocalizationMonitor::lidarPoints(size_t raw_points, double stamp) {
  if (!sensor_check_enabled_) return raw_points != 0;
  // A large enough packet still needs timestamp validation before clearing the streak.
  if (raw_points >= static_cast<size_t>(min_points_)) return true;
  return check(lidar_, stamp, "lidar_points", raw_points, min_points_);
}

bool LocalizationMonitor::lidar(const LidarData& scan) {
  if (!scan.pc) return check(lidar_, scan.start_time, "lidar_invalid", 0, 1);
  if (!std::isfinite(scan.start_time) || scan.start_time < 0)
    return check(lidar_, scan.start_time, "lidar_timestamp", scan.start_time);
  if (!std::isfinite(scan.end_time) || scan.end_time < scan.start_time)
    return check(lidar_, scan.start_time, "lidar_timestamp", scan.end_time - scan.start_time);
  return check(lidar_, scan.start_time, nullptr, 0);
}

void LocalizationMonitor::poll(bool searching) {
  const auto now = Clock::now();
  if (now - heartbeat_ >= 1s) publish();
  // Before the first packet there is no time base. Search intentionally suspends sync only.
  if (!sensor_check_enabled_ || sync_time_ == Time{}) return;
  if (searching) sync_time_ = now;
  auto age = [now](Time t) { return std::chrono::duration<double>(now - t).count(); };
  if (const double elapsed = age(imu_.received); elapsed > imu_timeout_)
    sensorError("imu_timeout", elapsed, imu_timeout_);
  else if (const double elapsed = age(lidar_.received); elapsed > lidar_timeout_)
    sensorError("lidar_timeout", elapsed, lidar_timeout_);
  else if (const double elapsed = age(sync_time_); elapsed > sync_timeout_)
    sensorError("sync_timeout", elapsed, sync_timeout_);
}

void LocalizationMonitor::onSynchronized() {
  sync_time_ = Clock::now();
  if (state_ == State::SensorError) {
    if (!imu_.bad && !lidar_.bad && !reset_pending_ && ++recovered_ >= recover_frames_)
      initializing("sensors_recovered");
  } else if (state_ == State::Lost) {
    initializing("relocalizing");
  }
}

void LocalizationMonitor::initializing(const char* reason) {
  transition(State::Initializing, reason);
}

void LocalizationMonitor::resetTracking() {
  stable_frames_ = 0;
  xy_ = z_ = match_ = 0;
  sample_time_ = {};
  if (state_ == State::SensorError) {
    clock_reset_ = false;
    imu_.stamp = lidar_.stamp = -1.;
    imu_.bad = lidar_.bad = 0;
  }
}

bool LocalizationMonitor::lost(const char* reason, const std::string& details) {
  transition(State::Lost, reason, details);
  return false;
}

bool LocalizationMonitor::observe(const ESKF& filter, const DynamicState* predicted,
                                  bool updated, size_t matches, size_t total, bool has_imu) {
  if (!filter.Finite()) {
    // Locate the first invalid coefficient only on the failure path.
    const auto state = filter.GetSysState();
    auto invalid = [&](const char* field, const auto& matrix) {
      for (int r = 0; r < matrix.rows(); ++r) {
        for (int c = 0; c < matrix.cols(); ++c) {
          if (std::isfinite(matrix(r, c))) continue;
          lost("filter_nonfinite", measurements(matrix(r, c), 0) + " field=" + field +
               " row=" + std::to_string(r) + " col=" + std::to_string(c));
          return true;
        }
      }
      return false;
    };
    if (invalid("R", state.R.R_) || invalid("p", state.p) || invalid("v", state.v) ||
        invalid("bg", state.bg) || invalid("ba", state.ba) || invalid("g", filter.GetGravity()) ||
        invalid("P", filter.GetCov())) return false;
    return lost("filter_nonfinite", measurements(state.timestamp, 0) + " field=timestamp");
  }
  // An empty normal equation is a missing match, not a numerical fault.
  if (!updated && matches)
    return lost("filter_update_failed", " value=false limit=true matches=" + std::to_string(matches));
  const auto s = filter.GetSysState();
  const double xy = std::hypot(s.v.x(), s.v.y()), z = std::abs(s.v.z());
  const double ratio = total ? static_cast<double>(matches) / total : 0.;
  auto count = [](int& n, bool bad, int limit) {
    if (!bad) n = 0;
    else if (n < limit) ++n;
  };
  // Compare at the filter's precision so a value exactly at e.g. 1.2f is not over the limit.
  const bool critical_xy = xy > static_cast<BASIC::scalar>(critical_xy_);
  const bool critical_z = z > static_cast<BASIC::scalar>(critical_z_);
  count(xy_, xy > static_cast<BASIC::scalar>(max_xy_), velocity_frames_);
  count(z_, z > static_cast<BASIC::scalar>(max_z_), velocity_frames_);
  count(match_, ratio < min_ratio_, match_frames_);

  // Select the reset cause before warning, preserving critical XY/Z priority and other warnings.
  struct Check {
    const char* reason;
    double value, limit;
    int streak, required;
  };
  const Check horizontal{critical_xy ? "critical_velocity_xy" : "velocity_xy", xy,
                         critical_xy ? critical_xy_ : max_xy_, xy_, critical_xy ? 0 : velocity_frames_};
  const Check vertical{critical_z ? "critical_velocity_z" : "velocity_z", z,
                       critical_z ? critical_z_ : max_z_, z_, critical_z ? 0 : velocity_frames_};
  const Check match{"low_match_ratio", ratio, min_ratio_, match_, match_frames_};
  const Check* failure = nullptr;
  if (lost_check_enabled_) {
    if (critical_xy) failure = &horizontal;
    else if (critical_z) failure = &vertical;
    else if (xy_ >= velocity_frames_) failure = &horizontal;
    else if (z_ >= velocity_frames_) failure = &vertical;
    else if (match_ >= match_frames_) failure = &match;
  }
  for (const auto* check : {&horizontal, &vertical, &match}) {
    if (check->streak && check != failure)
      warn(check->reason, check->value, check->limit, check->streak);
  }

  const auto diag = filter.GetCov().diagonal().eval();
  if (diag.minCoeff() < -1e-6) warn("negative_variance", diag.minCoeff(), 0);

  // Only tracking observations count, never recovery or scan accumulation frames.
  const bool confirming = state_ == State::Initializing;
  if (confirming) {
    const bool stable = has_imu && !imu_.bad && !lidar_.bad && updated && matches && s.timestamp >= 0 &&
                        (!lost_check_enabled_ || (!xy_ && !z_ && !match_));
    stable_frames_ = stable ? stable_frames_ + 1 : 0;
  }
  const auto now = Clock::now();
  if (confirming || xy_ || z_ || match_ || now - sample_time_ >= 1s) {
    sample_time_ = now;
    double dp = 0., degrees = 0.;
    if (updated && predicted && predicted->time == s.timestamp) {
      dp = (s.p - predicted->p).norm();
      degrees = Eigen::AngleAxis<BASIC::scalar>(predicted->R.transpose() * s.R.R_).angle()
                * 180. / std::numbers::pi;
    }
    const double angle_var = diag.head<3>().maxCoeff();
    const double pos_var = diag.segment<3>(3).maxCoeff();
    const double vel_var = diag.segment<3>(6).maxCoeff();
    std::ostringstream out;
    out << std::setprecision(15) << "stamp=" << s.timestamp << std::setprecision(5)
        << " xy=" << xy << " vz=" << s.v.z() << " match=" << ratio << " points=" << matches << '/' << total
        << " streaks=" << xy_ << ',' << z_ << ',' << match_ << " bg=" << s.bg.norm() << " ba=" << s.ba.norm()
        << " correction_m=" << dp << " correction_deg=" << degrees << " var_rpv=" << angle_var << ','
        << pos_var << ',' << vel_var;
    if (confirming) out << " normal_confirm=" << stable_frames_ << '/' << normal_confirm_frames_;
    record(out.str());
  }
  if (failure) {
    return lost(failure->reason, measurements(failure->value, failure->limit,
                                             failure->required ? failure->streak : 0, failure->required));
  }
  if (confirming && stable_frames_ >= normal_confirm_frames_)
    transition(State::Normal, "tracking");
  return true;
}
}  // namespace LI2Sup
