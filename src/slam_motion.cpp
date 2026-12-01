#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <functional>
#include <memory>
#include <string>

#include <Go2Motion.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <yaml-cpp/yaml.h>

class SlamMotion : public rclcpp::Node
{
public:
  SlamMotion()
  : Node("slam_motion")
  {
    cmd_vel_topic_ = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");

    // An empty interface lets the SDK share the ROS DDS domain and CYCLONEDDS_URI.
    network_interface_ = declare_parameter<std::string>("network_interface", "");
    motion_config_file_ = declare_parameter<std::string>("motion_config_file", "");
    motion_config_key_ = declare_parameter<std::string>("motion_config_key", "motion");

    enable_motion_ = declare_parameter<bool>("enable_motion", false);
    cmd_vel_timeout_ = positive_parameter("cmd_vel_timeout", 0.35);
    max_vx_ = positive_parameter("max_vx", 0.50);
    max_vy_ = non_negative_parameter("max_vy", 0.50);
    max_vyaw_ = positive_parameter("max_vyaw", 0.50);

    // Agile selects the Go2 FreeWalk gait.
    const std::string gait = declare_parameter<std::string>("gait", "Agile");
    const bool stand_on_start = declare_parameter<bool>("stand_on_start", false);

    YAML::Node motion_config;
    if (!motion_config_file_.empty()) {
      YAML::Node root = YAML::LoadFile(motion_config_file_);
      motion_config = motion_config_key_.empty() ? root : root[motion_config_key_];
    }

    motion_ = std::make_unique<Go2Motion>();
    motion_->init(motion_config, network_interface_);
    motion_->start();

    if (stand_on_start && !motion_->letsdo(Go2Motion::Pose::Stand)) {
      RCLCPP_WARN(get_logger(), "Go2Motion rejected startup Pose::Stand request");
    }
    if (!motion_->set(parse_gait(gait))) {
      RCLCPP_WARN(get_logger(), "Go2Motion rejected startup gait '%s'", gait.c_str());
    }
    if (!motion_->letsdo(Go2Motion::Movement::ManualRef)) {
      RCLCPP_WARN(get_logger(), "Go2Motion rejected Movement::ManualRef request");
    }
    motion_->setAllowMotion(enable_motion_);

    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      cmd_vel_topic_, 10,
      std::bind(&SlamMotion::cmd_vel_callback, this, std::placeholders::_1));
    watchdog_timer_ = create_wall_timer(
      std::chrono::milliseconds(50), std::bind(&SlamMotion::watchdog_callback, this));

    RCLCPP_INFO(
      get_logger(), "Motion %s on %s (vx<=%.2f vy<=%.2f vyaw<=%.2f, timeout %.2f s)",
      enable_motion_ ? "ENABLED" : "disabled (dry-run)", cmd_vel_topic_.c_str(),
      max_vx_, max_vy_, max_vyaw_, cmd_vel_timeout_);
  }

  ~SlamMotion() override
  {
    try {
      publish_zero_ref();
      if (motion_) {
        motion_->setAllowMotion(false);
        motion_->stop();
      }
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "Exception during slam_motion shutdown: %s", e.what());
    }
  }

private:
  double positive_parameter(const std::string & name, double fallback)
  {
    const double value = declare_parameter<double>(name, fallback);
    if (!std::isfinite(value) || value <= 0.0) {
      RCLCPP_WARN(
        get_logger(), "Parameter '%s' must be positive; using %.3f", name.c_str(), fallback);
      return fallback;
    }
    return value;
  }

  double non_negative_parameter(const std::string & name, double fallback)
  {
    const double value = declare_parameter<double>(name, fallback);
    if (!std::isfinite(value) || value < 0.0) {
      RCLCPP_WARN(
        get_logger(), "Parameter '%s' must be non-negative; using %.3f", name.c_str(), fallback);
      return fallback;
    }
    return value;
  }

  static double clamp(double value, double limit)
  {
    return std::clamp(value, -limit, limit);
  }

  static Go2Motion::Gait parse_gait(const std::string & gait)
  {
    if (gait == "Trot") return Go2Motion::Gait::Trot;
    if (gait == "Bound") return Go2Motion::Gait::Bound;
    if (gait == "Jump") return Go2Motion::Gait::Jump;
    if (gait == "Upright") return Go2Motion::Gait::Upright;
    if (gait == "Handstand") return Go2Motion::Gait::Handstand;
    if (gait == "Cross") return Go2Motion::Gait::Cross;
    if (gait == "Classic") return Go2Motion::Gait::Classic;
    if (gait == "Regular") return Go2Motion::Gait::Regular;
    if (gait == "Economic") return Go2Motion::Gait::Economic;
    return Go2Motion::Gait::Agile;
  }

  void publish_zero_ref()
  {
    if (!motion_) {
      return;
    }
    motion_->setMovementRef(Go2Motion::movementRef_t{});
    motion_active_ = false;
  }

  void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    Go2Motion::movementRef_t movement_reference;
    movement_reference.xvMps = static_cast<float>(clamp(msg->linear.x, max_vx_));
    movement_reference.yvMps = static_cast<float>(clamp(msg->linear.y, max_vy_));
    movement_reference.yawRateRps = static_cast<float>(clamp(msg->angular.z, max_vyaw_));

    last_cmd_time_ = now();
    have_last_cmd_ = true;
    motion_active_ = std::fabs(movement_reference.xvMps) > 1.0e-4 ||
      std::fabs(movement_reference.yvMps) > 1.0e-4 ||
      std::fabs(movement_reference.yawRateRps) > 1.0e-4;

    if (motion_) {
      motion_->setMovementRef(movement_reference);
    }
  }

  void watchdog_callback()
  {
    if (!motion_active_ || !have_last_cmd_) {
      return;
    }

    const double command_age = (now() - last_cmd_time_).seconds();
    if (command_age > cmd_vel_timeout_) {

      publish_zero_ref();
      RCLCPP_DEBUG(get_logger(), "cmd_vel timeout; sent zero movement reference");
    }
  }

  std::string cmd_vel_topic_;
  std::string network_interface_;
  std::string motion_config_file_;
  std::string motion_config_key_;

  bool enable_motion_{false};
  bool motion_active_{false};
  bool have_last_cmd_{false};
  double cmd_vel_timeout_{0.35};
  double max_vx_{0.50};
  double max_vy_{0.50};
  double max_vyaw_{0.50};
  rclcpp::Time last_cmd_time_{};

  std::unique_ptr<Go2Motion> motion_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<SlamMotion>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("slam_motion"), "Unhandled exception: %s", e.what());
  }
  rclcpp::shutdown();
  return 0;
}
