// Fine alignment of the base in front of the wall with the front lidar
// (structure of the publisher/subscriber nodes of the course package ros2_package).
//
// Action server /platform/align_base: after blocked_passage.py has stopped the base in front of the blocked passage,
// the node fits a line to the wall face in the scan and drives the base in front of the face, at the requested
// distance and facing it (as in Basiri et al., Fig. 9: go to the point, then rotate to face the wall).
// The goal is kept in the odom frame, so that the base reaches it also when the wall leaves the field of view.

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

#include "rclcpp_action/rclcpp_action.hpp"
#include "husky_ur_interfaces/action/align_base.hpp"


using std::placeholders::_1;
using std::placeholders::_2;
using AlignBase = husky_ur_interfaces::action::AlignBase;
using GoalHandleAlignBase = rclcpp_action::ServerGoalHandle<AlignBase>;


class LaserAlignNode : public rclcpp::Node
{
public:
  LaserAlignNode()
  : Node("laser_align_node")
  {
    search_angle_ = this->declare_parameter("search_angle", 0.5);         // rad, half width of the search cone
    jump_distance_ = this->declare_parameter("jump_distance", 0.10);      // m, gap that ends the wall segment
    k_v_ = this->declare_parameter("k_v", 0.8);                           // 1/s, gain of the distance error
    k_w_ = this->declare_parameter("k_w", 1.0);                           // 1/s, gain of the bearing error
    max_v_ = this->declare_parameter("max_v", 0.25);                      // m/s
    max_w_ = this->declare_parameter("max_w", 0.3);                       // rad/s, slow rotations: skid-steer slip
    align_angle_ = this->declare_parameter("align_angle", 0.5);           // rad, above this bearing the base only turns
    tolerance_distance_ = this->declare_parameter("tolerance_distance", 0.15);  // m, goal point reached
    tolerance_angle_ = this->declare_parameter("tolerance_angle", 0.02);        // rad
    tolerance_normal_ = this->declare_parameter("tolerance_normal", 0.02);    // m, face distance at the end
    reposition_distance_ = this->declare_parameter("reposition_distance", 0.30);  // m, move again if drifted away
    track_distance_ = this->declare_parameter("track_distance", 0.20);    // m, search radius around the previous wall
    min_points_ = this->declare_parameter("min_points", 5);               // points needed to fit the line
    lost_timeout_ = this->declare_parameter("lost_timeout", 2.0);         // s, wall not seen: the goal fails
    min_clearance_ = this->declare_parameter("min_clearance", 0.60);      // m, circumscribed radius of the footprint
    odom_frame_ = this->declare_parameter("odom_frame", std::string("odom"));  // frame where the goal is kept
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("/platform/cmd_vel_unstamped", 10);
    subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/platform/scan", 10, std::bind(&LaserAlignNode::scan_callback, this, _1));

    action_server_ = rclcpp_action::create_server<AlignBase>(this, "/platform/align_base",
      std::bind(&LaserAlignNode::handle_goal, this, _1, _2),
      std::bind(&LaserAlignNode::handle_cancel, this, _1),
      std::bind(&LaserAlignNode::handle_accepted, this, _1));

    RCLCPP_INFO(this->get_logger(), "Waiting for alignment goals on /platform/align_base");
  }

private:
  // Action server (tutorial "Writing an action server and client (C++)"): one alignment at a time
  rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID & uuid,
                                          std::shared_ptr<const AlignBase::Goal> goal)
  {
    (void)uuid;
    if (goal_handle_) {
      RCLCPP_WARN(this->get_logger(), "Alignment goal rejected: an alignment is already running");
      return rclcpp_action::GoalResponse::REJECT;
    }
    // The base may stop up to tolerance_distance closer than the target and then turns on the spot:
    // the face must stay beyond the circumscribed radius of the base
    if (goal->target_distance < min_clearance_ + tolerance_distance_) {
      RCLCPP_WARN(this->get_logger(), "Alignment goal rejected: target distance below %.2f m",
        min_clearance_ + tolerance_distance_);
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleAlignBase> goal_handle)
  {
    (void)goal_handle;
    RCLCPP_INFO(this->get_logger(), "Cancel request received");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  // No execute thread as in the tutorial: scan_callback runs the alignment at every scan and ends the goal
  void handle_accepted(const std::shared_ptr<GoalHandleAlignBase> goal_handle)
  {
    goal_handle_ = goal_handle;
    target_distance_ = goal_handle->get_goal()->target_distance;
    has_goal_ = false;       // no goal until the wall is seen: search it in the cone in front of the base
    at_goal_ = false;
    last_seen_ = this->now();
    RCLCPP_INFO(this->get_logger(), "Aligning the base: facing the wall, face at %.2f m", target_distance_);
  }

  void scan_callback(const sensor_msgs::msg::LaserScan & msg)
  {
    // No goal: no command, the base is driven by Nav2 on the same topic
    if (!goal_handle_) {
      return;
    }
    // Goal canceled by the client: stop the base and end the goal
    if (goal_handle_->is_canceling()) {
      stop();
      auto result = std::make_shared<AlignBase::Result>();
      result->success = false;
      result->message = "Alignment canceled";
      goal_handle_->canceled(result);
      goal_handle_.reset();
      RCLCPP_INFO(this->get_logger(), "Alignment canceled");
      return;
    }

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

    // Pose of the base in the odom frame (wheel odometry), where the goal is kept
    double bx, by, byaw;
    try {
      auto tf = tf_buffer_->lookupTransform(odom_frame_, "base_footprint", tf2::TimePointZero);
      bx = tf.transform.translation.x;
      by = tf.transform.translation.y;
      const auto & q = tf.transform.rotation;
      byaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    } catch (const tf2::TransformException & ex) {
      stop();
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Base pose not available: %s", ex.what());
      return;
    }
    const double c = std::cos(byaw);
    const double s = std::sin(byaw);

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

    // Expected wall centre in the base frame: the centre seen last, kept in odom, moved into the current base frame
    double track_x = 0.0, track_y = 0.0;
    if (has_goal_) {
      track_x = c * (wall_ox_ - bx) + s * (wall_oy_ - by);
      track_y = -s * (wall_ox_ - bx) + c * (wall_oy_ - by);
    }

    // Seed of the wall segment. Wall not seen yet: the closest point in the search cone in front of the base.
    // Then: the point closest to the expected wall centre, so that the wall is followed while the base moves,
    // instead of jumping to the edges of the door
    const int n = msg.ranges.size();
    int seed = -1;
    double best = 0.0;
    for (int i = 0; i < n; ++i) {
      double x, y;
      if (!point(i, x, y)) {
        continue;
      }
      double key;
      if (has_goal_) {
        key = std::hypot(x - track_x, y - track_y);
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

    // Wall segment: points next to the seed, on both sides, until a jump larger than jump_distance
    std::vector<std::pair<double, double>> wall;
    if (seed >= 0) {
      double x0, y0;
      point(seed, x0, y0);
      wall.push_back({x0, y0});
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
    }
    const bool seen = static_cast<int>(wall.size()) >= min_points_;

    double cx = 0.0, cy = 0.0, nx = 0.0, ny = 0.0, face_distance = 0.0;
    if (seen) {
      // Line of the wall face (total least squares): centroid and principal direction of the points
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
      nx = -std::sin(phi);
      ny = std::cos(phi);
      if (nx * cx + ny * cy < 0.0) {
        nx = -nx;
        ny = -ny;
      }

      // Safety: face closer than the circumscribed radius, the base would hit the wall while turning
      face_distance = nx * cx + ny * cy;
      if (face_distance < min_clearance_) {
        stop();
        auto result = std::make_shared<AlignBase::Result>();
        result->success = false;
        result->message = "too close to the wall";
        result->wall_distance = face_distance;
        result->yaw_error = std::atan2(ny, nx);
        goal_handle_->abort(result);
        goal_handle_.reset();
        RCLCPP_WARN(this->get_logger(), "Alignment aborted: wall face at %.2f m, below min_clearance", face_distance);
        return;
      }

      // Goal on the normal through the centre of the face, at target_distance, facing the wall:
      // computed in the base frame, kept in odom together with the wall centre
      const double gx_b = cx - target_distance_ * nx;
      const double gy_b = cy - target_distance_ * ny;
      goal_ox_ = bx + c * gx_b - s * gy_b;
      goal_oy_ = by + s * gx_b + c * gy_b;
      goal_oyaw_ = byaw + std::atan2(ny, nx);
      wall_ox_ = bx + c * cx - s * cy;
      wall_oy_ = by + s * cx + c * cy;
      has_goal_ = true;
      last_seen_ = this->now();
    } else if (!has_goal_) {
      // Wall never seen since the goal was accepted: no goal to drive to
      stop();
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Wall not found in the scan");
      check_lost("wall not found in the scan");
      return;
    }

    // Errors with respect to the goal kept in odom, in the current base frame
    const double gx = c * (goal_ox_ - bx) + s * (goal_oy_ - by);
    const double gy = -s * (goal_ox_ - bx) + c * (goal_oy_ - by);
    const double e_p = std::hypot(gx, gy);       // distance of the base centre from the goal point
    const double e_psi = std::atan2(std::sin(goal_oyaw_ - byaw), std::cos(goal_oyaw_ - byaw));  // in (-pi, pi]

    // Diagnostics, once per second: wall visible, goal point (base frame), errors
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
      "seen %d, points %zu, goal (%.2f, %.2f), e_p %.3f, e_psi %.3f, at_goal %d",
      seen, wall.size(), gx, gy, e_p, e_psi, at_goal_);

    // Action feedback at every scan (10 Hz)
    auto feedback = std::make_shared<AlignBase::Feedback>();
    feedback->position_error = e_p;
    feedback->yaw_error = e_psi;
    goal_handle_->publish_feedback(feedback);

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
    } else if (!seen) {
      // At the goal and facing the wall, but the wall is not in the scan: it is not where it was
      stop();
      check_lost("wall not found at the goal");
      return;
    } else if (std::abs(face_distance - target_distance_) > tolerance_normal_) {
      // Facing the wall: correct the distance along the normal with a straight motion, keeping the heading
      cmd.linear.x = std::clamp(k_v_ * (face_distance - target_distance_), -max_v_, max_v_);
      cmd.angular.z = std::clamp(k_w_ * e_psi, -max_w_, max_w_);
    } else {
      stop();
      auto result = std::make_shared<AlignBase::Result>();
      result->success = true;
      result->message = "Base aligned";
      result->wall_distance = nx * cx + ny * cy;
      result->yaw_error = e_psi;
      goal_handle_->succeed(result);
      goal_handle_.reset();
      RCLCPP_INFO(this->get_logger(),
        "Base aligned: wall face at %.3f m, yaw error %.3f rad, position error %.3f m (%zu points)",
        nx * cx + ny * cy, e_psi, e_p, wall.size());
      return;
    }
    publisher_->publish(cmd);
  }

  void stop()
  {
    publisher_->publish(geometry_msgs::msg::Twist());
  }

  // Ends the goal if the wall has not been seen for lost_timeout seconds
  void check_lost(const std::string & reason)
  {
    if ((this->now() - last_seen_).seconds() > lost_timeout_) {
      auto result = std::make_shared<AlignBase::Result>();
      result->success = false;
      result->message = reason;
      goal_handle_->abort(result);
      goal_handle_.reset();
      RCLCPP_WARN(this->get_logger(), "Alignment aborted: %s", reason.c_str());
    }
  }

  
  double target_distance_, search_angle_, jump_distance_;
  double k_v_, k_w_, max_v_, max_w_, align_angle_;
  double tolerance_distance_, tolerance_angle_, tolerance_normal_;
  double reposition_distance_, track_distance_, lost_timeout_, min_clearance_;
  int min_points_;
  std::string odom_frame_;

  // Goal pose and wall centre in the odom frame, valid once the wall has been seen; phase of the control
  bool has_goal_ = false;
  bool at_goal_ = false;
  double goal_ox_ = 0.0, goal_oy_ = 0.0, goal_oyaw_ = 0.0;
  double wall_ox_ = 0.0, wall_oy_ = 0.0;
  rclcpp::Time last_seen_;    // last scan with the wall, to abort when it is lost

  bool lidar_found_ = false;
  double lidar_x_ = 0.0, lidar_y_ = 0.0, lidar_yaw_ = 0.0;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
  rclcpp_action::Server<AlignBase>::SharedPtr action_server_;
  std::shared_ptr<GoalHandleAlignBase> goal_handle_;   // goal being executed, null if none
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LaserAlignNode>());
  rclcpp::shutdown();
  return 0;
}