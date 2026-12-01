// Fine alignment of the base in front of the wall with the front lidar
// (structure of the publisher/subscriber nodes of the course package ros2_package).
//
// After blocked_passage.py has stopped the base in front of the blocked passage, the node fits a line to the wall face
// in the scan and drives the base in front of the face, at the grasp distance and facing it (as in Basiri et al.,
// Fig. 9: go to the point, then rotate to face the wall), then stops and exits.

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <utility>
#include <vector>


#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

using std::placeholders::_1;

class LaserAlignNode : public rclcpp::Node
{
public:
  LaserAlignNode()
  : Node("laser_align_node")
  {
    // Target: wall straight ahead, its face at this distance from the base centre (wall at 0.80 m in phase 3)
    target_distance_ = this->declare_parameter("target_distance", 0.75);  // m
    search_angle_ = this->declare_parameter("search_angle", 0.5);         // rad, half width of the search cone
    jump_distance_ = this->declare_parameter("jump_distance", 0.10);      // m, gap that ends the wall segment
    k_v_ = this->declare_parameter("k_v", 0.8);                           // 1/s, gain of the distance error
    k_w_ = this->declare_parameter("k_w", 1.0);                           // 1/s, gain of the bearing error
    max_v_ = this->declare_parameter("max_v", 0.25);                      // m/s
    max_w_ = this->declare_parameter("max_w", 0.3);                       // rad/s, slow rotations: skid-steer slip
    align_angle_ = this->declare_parameter("align_angle", 0.5);           // rad, above this bearing the base only turns
    tolerance_distance_ = this->declare_parameter("tolerance_distance", 0.15);  // m, goal point reached
    tolerance_angle_ = this->declare_parameter("tolerance_angle", 0.02);        // rad
    reposition_distance_ = this->declare_parameter("reposition_distance", 0.30);  // m, move again if drifted away
    track_distance_ = this->declare_parameter("track_distance", 0.20);    // m, search radius around the previous wall
    min_points_ = this->declare_parameter("min_points", 5);               // points needed to fit the line
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("/platform/cmd_vel_unstamped", 10);
    subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/platform/scan", 10, std::bind(&LaserAlignNode::scan_callback, this, _1));

    RCLCPP_INFO(this->get_logger(), "Aligning the base: facing the wall, face at %.2f m, straight ahead", target_distance_);
  }

private:
  void scan_callback(const sensor_msgs::msg::LaserScan & msg)
  {
    // Pose of the lidar in the base frame: fixed joint, read once from TF
    if (!lidar_found_) {
      try {
        auto tf = tf_buffer_->lookupTransform("base_footprint", msg.header.frame_id, tf2::TimePointZero);
        lidar_x_ = tf.transform.translation.x;
        lidar_y_ = tf.transform.translation.y;
        const auto & q = tf.transform.rotation;
        lidar_yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        lidar_found_ = true;
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Lidar pose not available: %s", ex.what());
        return;
      }
    }

    // Point i of the scan in the base frame; false if the ray has no echo
    auto point = [&](int i, double & x, double & y) {
      const double r = msg.ranges[i];
      if (!(r > msg.range_min && r < msg.range_max)) {
        return false;
      }
      const double a = lidar_yaw_ + msg.angle_min + i * msg.angle_increment;
      x = lidar_x_ + r * std::cos(a);
      y = lidar_y_ + r * std::sin(a);
      return true;
    };

    // Seed of the wall segment. First scan: the closest point in the search cone in front of the base.
    // Then: the point closest to the wall centre of the previous scan, so that the wall is followed while the
    // base turns, instead of jumping to the edges of the door
    const int n = msg.ranges.size();
    int seed = -1;
    double best = 0.0;
    for (int i = 0; i < n; ++i) {
      double x, y;
      if (!point(i, x, y)) {
        continue;
      }
      double key;
      if (wall_found_) {
        key = std::hypot(x - wall_x_, y - wall_y_);
        if (key > track_distance_) {
          continue;
        }
      } else {
        const double a = msg.angle_min + i * msg.angle_increment;
        if (std::abs(a) > search_angle_) {
          continue;
        }
        key = msg.ranges[i];
      }
      if (seed < 0 || key < best) {
        seed = i;
        best = key;
      }
    }
    if (seed < 0) {
      stop();
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Wall not found in the scan");
      return;
    }

    // Wall segment: points next to the seed, on both sides, until a jump larger than jump_distance
    double x0, y0;
    point(seed, x0, y0);
    std::vector<std::pair<double, double>> wall = {{x0, y0}};
    for (int dir : {-1, 1}) {
      double prev_x = x0, prev_y = y0;
      for (int i = seed + dir; i >= 0 && i < n; i += dir) {
        double x, y;
        if (!point(i, x, y) || std::hypot(x - prev_x, y - prev_y) > jump_distance_) {
          break;
        }
        wall.push_back({x, y});
        prev_x = x;
        prev_y = y;
      }
    }
    if (static_cast<int>(wall.size()) < min_points_) {
      stop();
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "Wall segment too short: %zu points", wall.size());
      return;
    }

    // Line of the wall face (total least squares): centroid and principal direction of the points
    double cx = 0.0, cy = 0.0;
    for (const auto & p : wall) {
      cx += p.first;
      cy += p.second;
    }
    cx /= wall.size();
    cy /= wall.size();
    double sxx = 0.0, syy = 0.0, sxy = 0.0;
    for (const auto & p : wall) {
      const double dx = p.first - cx;
      const double dy = p.second - cy;
      sxx += dx * dx;
      syy += dy * dy;
      sxy += dx * dy;
    }
    const double phi = 0.5 * std::atan2(2.0 * sxy, sxx - syy);   // direction of the face
    // Normal of the face, pointing from the base into the wall
    double nx = -std::sin(phi);
    double ny = std::cos(phi);
    if (nx * cx + ny * cy < 0.0) {
      nx = -nx;
      ny = -ny;
    }
    wall_x_ = cx;
    wall_y_ = cy;
    wall_found_ = true;

    // Goal: on the normal through the centre of the face, at target_distance, facing the wall
    const double gx = cx - target_distance_ * nx;
    const double gy = cy - target_distance_ * ny;
    const double e_p = std::hypot(gx, gy);       // distance of the base centre from the goal point
    const double e_psi = std::atan2(ny, nx);     // yaw of the base with respect to the normal of the face
    // Diagnostics, once per second: wall segment, normal of the face, goal point (base frame)
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
      "points %zu, centre (%.2f, %.2f), normal %.2f rad, goal (%.2f, %.2f), e_p %.3f, e_psi %.3f, at_goal %d",
      wall.size(), cx, cy, std::atan2(ny, nx), gx, gy, e_p, e_psi, at_goal_);

    // Goal point reached: from now on only rotate; move again only if the base drifts away (hysteresis)
    if (e_p < tolerance_distance_) {
      at_goal_ = true;
    } else if (e_p > reposition_distance_) {
      at_goal_ = false;
    }

    geometry_msgs::msg::Twist cmd;
    if (!at_goal_) {
      // Go to the goal point: turn towards it while moving (backwards if it is behind the base)
      double heading = std::atan2(gy, gx);
      double direction = 1.0;
      if (std::abs(heading) > M_PI / 2.0) {
        heading = std::atan2(-gy, -gx);
        direction = -1.0;
      }
      cmd.angular.z = std::clamp(k_w_ * heading, -max_w_, max_w_);
      // Turn and move together: the forward speed is scaled by cos(heading), so the base slows down when it
      // does not face the goal; above align_angle it only turns, not to move away from the goal
      if (std::abs(heading) < align_angle_) {
        cmd.linear.x = direction * std::min(k_v_ * e_p, max_v_) * std::cos(heading);
      }
    } else if (std::abs(e_psi) > tolerance_angle_) {
      // Face the wall: rotate on the spot until the base x axis is along the normal
      cmd.angular.z = std::clamp(k_w_ * e_psi, -max_w_, max_w_);
    } else {
      stop();
      RCLCPP_INFO(this->get_logger(),
        "Base aligned: wall face at %.3f m, yaw error %.3f rad, position error %.3f m (%zu points)",
        nx * cx + ny * cy, e_psi, e_p, wall.size());
      rclcpp::shutdown();
      return;
    }
    publisher_->publish(cmd);
  }

  void stop()
  {
    publisher_->publish(geometry_msgs::msg::Twist());
  }

  double target_distance_, search_angle_, jump_distance_;
  double k_v_, k_w_, max_v_, max_w_, align_angle_;
  double tolerance_distance_, tolerance_angle_;
  double reposition_distance_, track_distance_;
  int min_points_;

  // Wall centre of the previous scan (base frame) and phase of the control
  bool wall_found_ = false;
  bool at_goal_ = false;
  double wall_x_ = 0.0, wall_y_ = 0.0;

  bool lidar_found_ = false;
  double lidar_x_ = 0.0, lidar_y_ = 0.0, lidar_yaw_ = 0.0;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LaserAlignNode>());
  rclcpp::shutdown();
  return 0;
}