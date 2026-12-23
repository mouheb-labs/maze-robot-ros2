// ROS 2 wrapper around maze_logic.h, the same logic that runs on the ESP32.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "maze_logic.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"

using sensor_msgs::msg::LaserScan;

class MazeNode : public rclcpp::Node {
 public:
  MazeNode() : Node("maze_node") {
    const std::array<std::string, 4> names = {"front", "left", "right", "back"};
    for (size_t i = 0; i < names.size(); i++) {
      _subs[i] = create_subscription<LaserScan>(
          "/ultrasonic/" + names[i], rclcpp::SensorDataQoS(),
          [this, i](const LaserScan& scan) {
            _range[i] = nearest(scan);
            _lastSeen[i] = now();
          });
      _lastSeen[i] = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    }
    _motionPub = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    _statePub = create_publisher<std_msgs::msg::String>("/maze/state", rclcpp::QoS(1).transient_local());
    _timer = rclcpp::create_timer(this, get_clock(), std::chrono::milliseconds(50), [this] { step(); });
  }

 private:
  // An ultrasonic sensor reports the nearest object in its cone.
  static float nearest(const LaserScan& scan) {
    float best = MazeLogic::MAX_RANGE;
    for (float r : scan.ranges)
      if (std::isfinite(r)) best = std::min(best, r);
      else if (r < 0) best = 0.02f;  // -inf: closer than the sensor can measure
    return best;
  }

  void step() {
    geometry_msgs::msg::Twist cmd;  // zero = stop
    for (const auto& t : _lastSeen) {
      if (t.nanoseconds() == 0 || (now() - t).seconds() > 0.3) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Sensor data missing: robot stopped");
        _motionPub->publish(cmd);
        return;
      }
    }
    const Motion m = _logic.update({_range[0], _range[1], _range[2], _range[3]}, 0.05f);
    cmd.linear.x = m.forward;
    cmd.angular.z = m.turn;
    _motionPub->publish(cmd);

    const std::string state = stateName(_logic.state());
    if (state != _shown) {
      RCLCPP_INFO(get_logger(), "%-12s front %.2f  left %.2f  right %.2f  back %.2f", state.c_str(),
                  _range[0], _range[1], _range[2], _range[3]);
      std_msgs::msg::String msg;
      msg.data = _shown = state;
      _statePub->publish(msg);
    }
  }

  MazeLogic _logic;
  std::array<float, 4> _range{};
  std::array<rclcpp::Time, 4> _lastSeen;
  std::array<rclcpp::Subscription<LaserScan>::SharedPtr, 4> _subs;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr _motionPub;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr _statePub;
  rclcpp::TimerBase::SharedPtr _timer;
  std::string _shown;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MazeNode>());
  rclcpp::shutdown();
}
