// C++ port of scripts/slip_stop.py (2026-12-11, user approved 14:09: "slip stop은 많이 줄이세요").
// scripts/slip_stop.py stays in the repo as the behaviour reference; this node must behave the
// same: same topics, QoS (depth 10, reliable), constants, thresholds, files and log lines.
//
// Halts if wheel travel (MCU speed from /ackermann_steering_controller/odometry or /vel_raw)
// exceeds the TF pose travel (map, else odom) by SLIP_HALT_REVS wheel revolutions within
// WINDOW_S. Halt output:
//   R2_CMD_CHAIN unset (legacy): writes /tmp/r2_halt and publishes zero Twist on /cmd_vel.
//   R2_CMD_CHAIN=std           : writes /tmp/r2_halt and holds the twist_mux lock /r2_halt
//                                (std_msgs/Bool) True; False is published again once the file is gone.
// Why C++: the Python version spent ~31 % of a core, measured mostly on receiving the 100 Hz
// controller odometry (+ 47 Hz /tf) in Python.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <string>
#include <tuple>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace
{
const char * const HALT = "/tmp/r2_halt";
const char * const STATUS = "/tmp/r2_status.txt";
constexpr double PI = 3.14159265358979323846;
constexpr double WHEEL_REV_M = PI * 0.065;  // 65 mm wheel circumference
constexpr double SLIP_HALT_REVS = 2.0;
constexpr double SLIP_HALT_M = SLIP_HALT_REVS * WHEEL_REV_M;
constexpr double WINDOW_S = 2.0;
constexpr double CMD_MIN = 0.04;
constexpr double TICK_S = 0.1;
constexpr double MAP_RETRY_S = 1.0;
constexpr double MAX_DT = 0.20;

double mono_s()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string fmt(const char * f, ...) __attribute__((format(printf, 1, 2)));
std::string fmt(const char * f, ...)
{
  char buf[1024];
  va_list ap;
  va_start(ap, f);
  vsnprintf(buf, sizeof(buf), f, ap);
  va_end(ap);
  return std::string(buf);
}
}  // namespace

class SlipStop : public rclcpp::Node
{
public:
  SlipStop()
  : Node("slip_stop"),
    buf_(this->get_clock()),
    listener_(buf_, this, false)  // spin_thread=false: /tf callbacks run on this node's executor
  {
    last_t_ = mono_s();
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10, [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {cmd_vx_ = m->linear.x;});
    board_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/vel_raw", 10, [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {board_vx_ = m->linear.x;});
    // ros2_control: MCU-reported speed integrated by ackermann_steering_controller
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/ackermann_steering_controller/odometry", 10,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {board_vx_ = m->twist.twist.linear.x;});
    // 2026-11-30 operator: in joystick mode the operator decides.
    joy_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/JoyState", 10, [this](std_msgs::msg::Bool::ConstSharedPtr m) {
        joy_active_ = m->data;
        samples_.clear();
      });
    const char * chain = std::getenv("R2_CMD_CHAIN");
    std_ = (chain != nullptr && std::string(chain) == "std");
    if (!std_) {
      pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    } else {
      lock_pub_ = create_publisher<std_msgs::msg::Bool>("/r2_halt", 10);
    }
    RCLCPP_INFO(
      get_logger(), "halt output: %s",
      std_ ? "/tmp/r2_halt + twist_mux lock /r2_halt (STD_CMD)" : "/tmp/r2_halt + zero /cmd_vel (legacy)");
    RCLCPP_INFO(
      get_logger(),
      "rates: tick %.1f Hz (period %.3f s), map lookup retry after a failure every %.1f s, "
      "MAX_DT %.2f s, WINDOW_S %.1f s (~%d samples/window), SLIP_HALT_REVS %.1f (%.3f m) [C++ port]",
      1.0 / TICK_S, TICK_S, MAP_RETRY_S, MAX_DT, WINDOW_S, static_cast<int>(WINDOW_S / TICK_S),
      SLIP_HALT_REVS, SLIP_HALT_M);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(TICK_S)),
      [this]() {tick();});
  }

private:
  struct Sample {double t; double wheel; double pose;};

  void stop_output(bool halted)
  {
    // Legacy: zero /cmd_vel while halted. STD: keep the twist_mux lock state published.
    if (!std_) {
      if (halted) {
        pub_->publish(geometry_msgs::msg::Twist());
      }
      return;
    }
    const double now = mono_s();
    const int h = halted ? 1 : 0;
    if (h != locked_ || now - last_lock_pub_ >= 0.5) {
      if (h != locked_) {
        RCLCPP_WARN(get_logger(), "twist_mux lock /r2_halt -> %s", halted ? "True" : "False");
      }
      std_msgs::msg::Bool b;
      b.data = halted;
      lock_pub_->publish(b);
      locked_ = h;
      last_lock_pub_ = now;
    }
  }

  std::optional<std::tuple<std::string, double, double>> lookup_pose()
  {
    const double now = mono_s();
    for (const char * parent : {"map", "odom"}) {
      const bool is_map = std::string(parent) == "map";
      if (is_map && now < map_retry_at_) {
        continue;
      }
      geometry_msgs::msg::TransformStamped tf;
      try {
        tf = buf_.lookupTransform(parent, "base_footprint", tf2::TimePointZero);
      } catch (const tf2::TransformException & e) {
        if (is_map) {
          map_retry_at_ = now + MAP_RETRY_S;
          map_err_ = std::string(e.what()).substr(0, 100);
        }
        continue;
      }
      if (src_logged_ != parent) {
        RCLCPP_INFO(
          get_logger(), "pose source %s -> %s (map_err='%s', map retry every %.1f s)",
          src_logged_.empty() ? "none" : src_logged_.c_str(), parent,
          is_map ? "" : map_err_.c_str(), MAP_RETRY_S);
        src_logged_ = parent;
      }
      return std::make_tuple(
        std::string(parent), tf.transform.translation.x, tf.transform.translation.y);
    }
    return std::nullopt;
  }

  void halt()
  {
    {
      std::ofstream h(HALT);
      if (h) {h << "slip\n";}
      std::ofstream s(STATUS);
      if (s) {s << "바퀴가 헛돌아 중지합니다.\n";}
    }
    RCLCPP_ERROR(get_logger(), "바퀴 슬립 1회전 — 정지");
    stop_output(true);
  }

  void tick()
  {
    std::error_code ec;
    if (std::filesystem::exists(HALT, ec)) {
      stop_output(true);
      return;
    }
    if (std_) {
      stop_output(false);
    }
    const double now = mono_s();
    const double dt = std::max(1e-3, std::min(MAX_DT, now - last_t_));
    last_t_ = now;
    auto pose = lookup_pose();
    if (!pose) {
      return;
    }
    const std::string frame = std::get<0>(*pose);
    const double x = std::get<1>(*pose);
    const double y = std::get<2>(*pose);
    if (!have_last_pose_ || frame != last_frame_) {
      last_x_ = x;
      last_y_ = y;
      have_last_pose_ = true;
      last_frame_ = frame;
      samples_.clear();
      return;
    }
    const double pose_inc = std::hypot(x - last_x_, y - last_y_);
    last_x_ = x;
    last_y_ = y;
    // 2026-11-30: encoder (MCU) travel only. Commanded speed is not wheel travel.
    const double wheel_vx = std::fabs(board_vx_);
    if (joy_active_ || wheel_vx < CMD_MIN) {
      samples_.clear();
      return;
    }
    samples_.push_back({now, wheel_vx * dt, pose_inc});
    const double cutoff = now - WINDOW_S;
    while (!samples_.empty() && samples_.front().t < cutoff) {
      samples_.pop_front();
    }
    double wheel_m = 0.0;
    double pose_m = 0.0;
    for (const auto & s : samples_) {
      wheel_m += s.wheel;
      pose_m += s.pose;
    }
    if (wheel_m - pose_m >= SLIP_HALT_M) {
      RCLCPP_ERROR(
        get_logger(),
        "SLIP HALT wheel_m=%.3f pose_m=%.3f diff=%.3f >= limit=%.3f (%.1f rev) "
        "window=%.1fs samples=%d board_vx=%.3f frame=%s",
        wheel_m, pose_m, wheel_m - pose_m, SLIP_HALT_M, SLIP_HALT_REVS, WINDOW_S,
        static_cast<int>(samples_.size()), board_vx_, frame.c_str());
      halt();
    } else if (wheel_m - pose_m >= 0.5 * SLIP_HALT_M && now - last_near_log_ >= 1.0) {
      last_near_log_ = now;
      RCLCPP_WARN(
        get_logger(),
        "SLIP near wheel_m=%.3f pose_m=%.3f diff=%.3f limit=%.3f board_vx=%.3f frame=%s",
        wheel_m, pose_m, wheel_m - pose_m, SLIP_HALT_M, board_vx_, frame.c_str());
    }
  }

  double cmd_vx_{0.0};
  double board_vx_{0.0};
  bool have_last_pose_{false};
  double last_x_{0.0};
  double last_y_{0.0};
  std::string last_frame_;
  double last_t_{0.0};
  std::deque<Sample> samples_;
  tf2_ros::Buffer buf_;
  tf2_ros::TransformListener listener_;
  bool joy_active_{false};
  bool std_{false};
  int locked_{-1};  // -1 = None
  double last_lock_pub_{0.0};
  double map_retry_at_{0.0};
  std::string map_err_;
  std::string src_logged_;
  double last_near_log_{0.0};
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_, board_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr joy_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr lock_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<SlipStop>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
