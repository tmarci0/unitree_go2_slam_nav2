// Ground-aligned robot frame from filtered IMU tilt and body height.
// Publishes body -> base_footprint and a fixed odom -> camera_init transform.
#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2/exceptions.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <unitree_go/msg/sport_mode_state.hpp>

namespace
{

constexpr double kMaxSampleGap = 0.1;

constexpr int kImuWarmupSamples = 50;

constexpr double kRateTau = 1.0;

constexpr double kMaxDtRatio = 2.0;

constexpr double kRateTolerance = 0.05;

constexpr double kMaxCutoffRatio = 0.45;

constexpr double kQuatNormTolerance = 0.05;

// Measured IMU height above the belly contact plane (m).
constexpr double kImuAboveBelly = 0.139;

// Second-order low-pass filter, direct form II transposed.
class BiquadLowPass
{
public:
  void design(double cutoff_hz, double sample_hz, double q)
  {
    const double w0 = 2.0 * M_PI * cutoff_hz / sample_hz;
    const double cos_w0 = std::cos(w0);
    const double alpha = std::sin(w0) / (2.0 * q);
    const double a0 = 1.0 + alpha;
    b0_ = (1.0 - cos_w0) / 2.0 / a0;
    b1_ = (1.0 - cos_w0) / a0;
    b2_ = b0_;
    a1_ = -2.0 * cos_w0 / a0;
    a2_ = (1.0 - alpha) / a0;
  }

  // Initialize at steady state to avoid a startup transient.
  void reset(double x)
  {
    z1_ = x * (1.0 - b0_);
    z2_ = x * (b2_ - a2_);
  }

  double step(double x)
  {
    const double y = b0_ * x + z1_;
    z1_ = b1_ * x - a1_ * y + z2_;
    z2_ = b2_ * x - a2_ * y;
    return y;
  }

private:
  double b0_{1.0}, b1_{0.0}, b2_{0.0}, a1_{0.0}, a2_{0.0};
  double z1_{0.0}, z2_{0.0};
};

// Recover the yaw-free tilt rotation from gravity up.
tf2::Quaternion level_from_tilted(const tf2::Vector3 & up)
{
  const double roll = std::atan2(up.y(), up.z());
  const double pitch = std::atan2(-up.x(), std::hypot(up.y(), up.z()));
  tf2::Quaternion rotation;
  rotation.setRPY(roll, pitch, 0.0);
  return rotation;
}

geometry_msgs::msg::TransformStamped make_transform(
  const builtin_interfaces::msg::Time & stamp, const std::string & parent_frame,
  const std::string & child_frame, const tf2::Vector3 & origin,
  const tf2::Quaternion & rotation)
{
  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = stamp;
  transform.header.frame_id = parent_frame;
  transform.child_frame_id = child_frame;
  transform.transform.translation.x = origin.x();
  transform.transform.translation.y = origin.y();
  transform.transform.translation.z = origin.z();
  transform.transform.rotation.x = rotation.x();
  transform.transform.rotation.y = rotation.y();
  transform.transform.rotation.z = rotation.z();
  transform.transform.rotation.w = rotation.w();
  return transform;
}

}

class BaseFootprintPublisher : public rclcpp::Node
{
public:
  BaseFootprintPublisher()
  : Node("base_footprint_publisher")
  {
    const auto imu_topic = declare_parameter<std::string>("imu_topic", "/imu/data");
    const auto sport_state_topic =
      declare_parameter<std::string>("sport_state_topic", "/sportmodestate");
    parent_frame_ = declare_parameter<std::string>("parent_frame", "body");
    child_frame_ = declare_parameter<std::string>("child_frame", "base_footprint");

    tilt_cutoff_hz_ = range_parameter("tilt_cutoff_hz", 12.0, 2.0, 60.0);
    publish_period_ = 1.0 / positive_parameter("publish_rate", 50.0);

    body_height_when_lying_ = declare_parameter<double>("body_height_when_lying", 0.068);
    default_body_height_ = positive_parameter("default_body_height", 0.32);
    body_height_min_ = non_negative_parameter("body_height_min", 0.05);
    body_height_max_ = positive_parameter("body_height_max", 0.60);
    height_filter_tau_ = non_negative_parameter("height_filter_tau", 0.1);
    sport_state_timeout_ = positive_parameter("sport_state_timeout", 0.5);

    input_odom_frame_ = declare_parameter<std::string>("input_odom_frame", "camera_init");
    output_odom_frame_ = declare_parameter<std::string>("output_odom_frame", "odom");
    odom_averaging_time_ = positive_parameter("odom_averaging_time", 2.0);

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    if (!output_odom_frame_.empty()) {
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
      tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this);
      static_tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
    }

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic, rclcpp::SensorDataQoS(),
      std::bind(&BaseFootprintPublisher::imu_callback, this, std::placeholders::_1));
    sport_state_sub_ = create_subscription<unitree_go::msg::SportModeState>(
      sport_state_topic, rclcpp::SensorDataQoS(),
      std::bind(&BaseFootprintPublisher::sport_state_callback, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "%s -> %s from %s (tilt cutoff %.1f Hz, publish %.1f Hz) and %s "
      "(body height when lying %.3f m, default body height %.3f m)",
      parent_frame_.c_str(), child_frame_.c_str(), imu_topic.c_str(), tilt_cutoff_hz_,
      1.0 / publish_period_, sport_state_topic.c_str(), body_height_when_lying_,
      default_body_height_);
  }

private:
  double positive_parameter(const std::string & name, double fallback)
  {
    const double value = declare_parameter<double>(name, fallback);
    if (!std::isfinite(value) || value <= 0.0) {
      RCLCPP_WARN(get_logger(), "Parameter '%s' must be positive; using %.3f", name.c_str(), fallback);
      return fallback;
    }
    return value;
  }

  double non_negative_parameter(const std::string & name, double fallback)
  {
    const double value = declare_parameter<double>(name, fallback);
    if (!std::isfinite(value) || value < 0.0) {
      RCLCPP_WARN(get_logger(), "Parameter '%s' must be non-negative; using %.3f", name.c_str(), fallback);
      return fallback;
    }
    return value;
  }

  double range_parameter(const std::string & name, double fallback, double min, double max)
  {
    const double value = declare_parameter<double>(name, fallback);
    if (!std::isfinite(value) || value < min || value > max) {
      RCLCPP_WARN(
        get_logger(), "Parameter '%s' must be in [%.1f, %.1f]; using %.3f",
        name.c_str(), min, max, fallback);
      return fallback;
    }
    return value;
  }

  void sport_state_callback(const unitree_go::msg::SportModeState::SharedPtr msg)
  {
    const double height = msg->body_height;
    if (!std::isfinite(height) || height < body_height_min_ || height > body_height_max_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Ignoring SportModeState.body_height %.3f m (valid range [%.2f, %.2f])",
        height, body_height_min_, body_height_max_);
      return;
    }

    const rclcpp::Time stamp = now();
    if (!body_height_fresh(stamp)) {
      RCLCPP_INFO(get_logger(), "Using SportModeState.body_height (%.3f m)", height);
      body_height_ = height;
    } else {

      const double dt = (stamp - last_sport_state_time_).seconds();
      const double alpha = height_filter_tau_ > 0.0 ? dt / (height_filter_tau_ + dt) : 1.0;
      body_height_ += alpha * (height - body_height_);
    }
    last_sport_state_time_ = stamp;
    have_sport_state_ = true;
  }

  bool body_height_fresh(const rclcpp::Time & now_time) const
  {
    return have_sport_state_ &&
           (now_time - last_sport_state_time_).seconds() <= sport_state_timeout_;
  }

  double current_body_height()
  {
    if (body_height_fresh(now())) {
      return body_height_;
    }
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "No fresh SportModeState.body_height; using default_body_height %.3f m",
      default_body_height_);
    return default_body_height_;
  }

  void design_filter(double sample_hz)
  {
    const bool was_limited = filter_running_ && filter_cutoff_hz_ < tilt_cutoff_hz_;
    const double cutoff_hz = std::min(tilt_cutoff_hz_, kMaxCutoffRatio * sample_hz);
    if (cutoff_hz < tilt_cutoff_hz_ && !was_limited) {
      RCLCPP_WARN(
        get_logger(), "tilt_cutoff_hz too high for %.1f Hz IMU rate; using %.1f Hz", sample_hz,
        cutoff_hz);
    }
    for (auto & filter : tilt_filters_) {
      filter.design(cutoff_hz, sample_hz, M_SQRT1_2);
    }
    filter_sample_hz_ = sample_hz;
    filter_cutoff_hz_ = cutoff_hz;
  }

  void start_filter(const tf2::Vector3 & up)
  {
    design_filter(1.0 / dt_mean_);
    reset_filter(up);
    filter_running_ = true;
    RCLCPP_INFO(
      get_logger(), "Tilt filter started: %.1f Hz, cutoff %.1f Hz", filter_sample_hz_,
      filter_cutoff_hz_);
  }

  void retune_filter()
  {
    design_filter(1.0 / dt_mean_);
    RCLCPP_INFO(get_logger(), "Tilt filter re-tuned: IMU rate changed to %.1f Hz", filter_sample_hz_);
  }

  void restart_filter(const tf2::Vector3 & up)
  {
    RCLCPP_WARN(get_logger(), "Tilt filter restarted: IMU stamp gap %.1f ms", 1.0e3 * last_dt_);
    reset_filter(up);
    have_published_ = false;
  }

  void reset_filter(const tf2::Vector3 & up)
  {
    for (size_t i = 0; i < tilt_filters_.size(); ++i) {
      tilt_filters_[i].reset(up[i]);
    }
  }

  // Estimate the IMU period; reject reversed timestamps and long gaps.
  bool update_rate(const rclcpp::Time & stamp)
  {
    if (!have_last_stamp_) {
      have_last_stamp_ = true;
      last_stamp_ = stamp;
      return false;
    }
    const double dt = (stamp - last_stamp_).seconds();
    last_stamp_ = stamp;
    last_dt_ = dt;
    if (dt <= 0.0 || dt > kMaxSampleGap) {
      return false;
    }

    if (rate_samples_ < kImuWarmupSamples) {

      ++rate_samples_;
      dt_mean_ += (dt - dt_mean_) / rate_samples_;
    } else {

      // Limit dropped-sample influence on the rate estimate.
      const double alpha = std::min(1.0, dt_mean_ / kRateTau);
      dt_mean_ += alpha * (std::min(dt, kMaxDtRatio * dt_mean_) - dt_mean_);
    }
    return true;
  }

  void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    tf2::Quaternion q(
      msg->orientation.x, msg->orientation.y, msg->orientation.z, msg->orientation.w);
    const double norm = q.length();
    if (!std::isfinite(norm) || std::fabs(norm - 1.0) > kQuatNormTolerance) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Ignoring IMU orientation with invalid quaternion norm %.3f", norm);
      return;
    }
    q /= norm;

    const tf2::Matrix3x3 rotation(q);
    // Gravity up in body coordinates: R^T * [0, 0, 1].
    const tf2::Vector3 up_raw = rotation.getRow(2);

    const rclcpp::Time stamp(msg->header.stamp);
    const bool continuous = update_rate(stamp);
    if (rate_samples_ < kImuWarmupSamples) {
      return;
    }

    if (!filter_running_) {
      start_filter(up_raw);
    } else if (!continuous) {
      restart_filter(up_raw);
    } else if (
      std::fabs(1.0 / dt_mean_ - filter_sample_hz_) > kRateTolerance * filter_sample_hz_)
    {
      retune_filter();
    }

    tf2::Vector3 up;
    for (size_t i = 0; i < tilt_filters_.size(); ++i) {
      up[i] = tilt_filters_[i].step(up_raw[i]);
    }
    const double up_norm = up.length();
    if (up_norm < 1.0e-6) {
      return;
    }
    up /= up_norm;

    // Publish the filtered signal at the configured TF rate.
    if (have_published_ &&
      (stamp - last_publish_stamp_).seconds() < publish_period_ - 0.5 * dt_mean_)
    {
      return;
    }

    const tf2::Quaternion footprint_rotation = level_from_tilted(up).inverse();
    // Convert sport-state height to the IMU height above the floor.
    const double height = current_body_height() - body_height_when_lying_ + kImuAboveBelly;
    const tf2::Vector3 footprint_origin =
      tf2::quatRotate(footprint_rotation, tf2::Vector3(0.0, 0.0, -height));

    tf_broadcaster_->sendTransform(make_transform(
      msg->header.stamp, parent_frame_, child_frame_, footprint_origin, footprint_rotation));

    last_publish_stamp_ = stamp;
    have_published_ = true;

    if (tf_buffer_ && !odom_published_) {
      accumulate_odom_frame(stamp);
    }
  }

  // Average gravity and floor height before fixing the odom reference.
  void accumulate_odom_frame(const rclcpp::Time & stamp)
  {
    geometry_msgs::msg::TransformStamped footprint_in_odometry;
    try {
      footprint_in_odometry = tf_buffer_->lookupTransform(
        input_odom_frame_, child_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException & e) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 5000, "Waiting for %s -> %s to define %s: %s",
        input_odom_frame_.c_str(), child_frame_.c_str(), output_odom_frame_.c_str(), e.what());
      return;
    }

    const auto & rotation_msg = footprint_in_odometry.transform.rotation;
    const auto & origin_msg = footprint_in_odometry.transform.translation;
    const tf2::Quaternion footprint_rotation(
      rotation_msg.x, rotation_msg.y, rotation_msg.z, rotation_msg.w);
    const tf2::Vector3 floor_point(origin_msg.x, origin_msg.y, origin_msg.z);
    const tf2::Vector3 up = tf2::quatRotate(footprint_rotation, tf2::Vector3(0.0, 0.0, 1.0));

    if (odom_samples_ == 0) {
      odom_averaging_start_ = stamp;
    }
    odom_up_sum_ += up;

    odom_height_sum_ += -up.dot(floor_point);
    ++odom_samples_;

    if ((stamp - odom_averaging_start_).seconds() >= odom_averaging_time_) {
      publish_odom_frame(stamp);
    }
  }

  void publish_odom_frame(const rclcpp::Time & stamp)
  {
    const tf2::Vector3 up = odom_up_sum_.normalized();
    const double height = odom_height_sum_ / odom_samples_;
    const tf2::Quaternion rotation = level_from_tilted(up);

    static_tf_broadcaster_->sendTransform(make_transform(
      stamp, output_odom_frame_, input_odom_frame_, tf2::Vector3(0.0, 0.0, height), rotation));
    odom_published_ = true;

    double roll, pitch, yaw;
    tf2::Matrix3x3(rotation).getRPY(roll, pitch, yaw);
    RCLCPP_INFO(
      get_logger(), "%s -> %s latched from %d samples: roll %.2f deg, pitch %.2f deg, height %.3f m",
      output_odom_frame_.c_str(), input_odom_frame_.c_str(), odom_samples_,
      roll * 180.0 / M_PI, pitch * 180.0 / M_PI, height);
  }

  std::string parent_frame_;
  std::string child_frame_;
  double tilt_cutoff_hz_{12.0};
  double publish_period_{0.02};
  double body_height_when_lying_{0.068};
  double default_body_height_{0.32};
  double body_height_min_{0.05};
  double body_height_max_{0.60};
  double height_filter_tau_{0.1};
  double sport_state_timeout_{0.5};

  std::array<BiquadLowPass, 3> tilt_filters_;
  bool filter_running_{false};
  double filter_sample_hz_{0.0};
  double filter_cutoff_hz_{0.0};

  bool have_last_stamp_{false};
  rclcpp::Time last_stamp_;
  double last_dt_{0.0};
  int rate_samples_{0};
  double dt_mean_{0.0};

  bool have_published_{false};
  rclcpp::Time last_publish_stamp_;

  bool have_sport_state_{false};
  rclcpp::Time last_sport_state_time_;
  double body_height_{0.0};

  std::string input_odom_frame_;
  std::string output_odom_frame_;
  double odom_averaging_time_{2.0};
  int odom_samples_{0};
  rclcpp::Time odom_averaging_start_;
  tf2::Vector3 odom_up_sum_{0.0, 0.0, 0.0};
  double odom_height_sum_{0.0};
  bool odom_published_{false};

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<unitree_go::msg::SportModeState>::SharedPtr sport_state_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BaseFootprintPublisher>());
  rclcpp::shutdown();
  return 0;
}
