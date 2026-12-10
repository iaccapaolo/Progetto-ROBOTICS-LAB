// Fine alignment of the base in front of the wall with the front lidar
// (structure of the publisher/subscriber nodes of the course package ros2_package).
//
// Action server /platform/align_base: after blocked_passage.py has stopped the base in front of the blocked passage,
// the node fits a line to the wall face in the scan and drives the base in front of the face, at the requested
// distance and facing it (as in Basiri et al., Fig. 9: go to the point, then rotate to face the wall).
// The goal is kept in the odom frame, so that the base reaches it also when the wall leaves the field of view.
// At every scan, also without a goal, the node publishes on wall_segments the segments of the scan as long as the
// wall face (Basiri et al., Sect. 3.4), for the detection of the blocked passage in blocked_passage.py.
// A wall seen from a corner gives two faces in one piece of the scan (the long face and the end of the wall): the
// pieces are split at their corners before their length is checked (phase 6.4).

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "rclcpp_action/rclcpp_action.hpp"
#include "husky_ur_interfaces/action/align_base.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"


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
    corner_distance_ = this->declare_parameter("corner_distance", 0.03);  // m, a point this far from the chord is a corner
    k_v_ = this->declare_parameter("k_v", 0.8);                           // 1/s, gain of the distance error
    k_w_ = this->declare_parameter("k_w", 1.0);                           // 1/s, gain of the bearing error
    max_v_ = this->declare_parameter("max_v", 0.25);                      // m/s
    max_w_ = this->declare_parameter("max_w", 0.3);                       // rad/s, slow rotations: skid-steer slip
    align_angle_ = this->declare_parameter("align_angle", 0.5);           // rad, above this bearing the base only turns
    tolerance_distance_ = this->declare_parameter("tolerance_distance", 0.15);  // m, goal point reached
    tolerance_angle_ = this->declare_parameter("tolerance_angle", 0.02);        // rad
    tolerance_normal_ = this->declare_parameter("tolerance_normal", 0.02);    // m, face distance at the end
    reposition_distance_ = this->declare_parameter("reposition_distance", 0.30);  // m, move again if drifted away
    track_distance_ = this->declare_parameter("track_distance", 0.30);    // m, search radius around the previous wall
    hint_distance_ = this->declare_parameter("hint_distance", 0.40);      // m, search radius around the wall hint
    segment_radius_ = this->declare_parameter("segment_radius", 0.45);    // m, wall points within this of the seed
    wall_length_ = this->declare_parameter("wall_length", 0.40);          // m, face of the wall
    length_tolerance_ = this->declare_parameter("length_tolerance", 0.05);  // m, face seen whole
    min_points_ = this->declare_parameter("min_points", 5);               // points needed to fit the line
    lost_timeout_ = this->declare_parameter("lost_timeout", 2.0);         // s, wall not seen: the goal fails
    min_clearance_ = this->declare_parameter("min_clearance", 0.60);      // m, circumscribed radius of the footprint
    odom_frame_ = this->declare_parameter("odom_frame", std::string("odom"));  // frame where the goal is kept
    base_frame_ = this->declare_parameter("base_frame", std::string("base_footprint"));  // frame of the base
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Relative topic names, remapped by the launch file (base controller now, a twist_mux input later)
    publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    segments_publisher_ = this->create_publisher<geometry_msgs::msg::PoseArray>("wall_segments", 10);
    subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", 10, std::bind(&LaserAlignNode::scan_callback, this, _1));
  

    action_server_ = rclcpp_action::create_server<AlignBase>(this, "/platform/align_base",
      std::bind(&LaserAlignNode::handle_goal, this, _1, _2),
      std::bind(&LaserAlignNode::handle_cancel, this, _1),
      std::bind(&LaserAlignNode::handle_accepted, this, _1));

    RCLCPP_INFO(this->get_logger(), "Waiting for alignment goals on /platform/align_base");
  }

private:
  // How a goal ends
  enum class Outcome { kSucceeded, kAborted, kCanceled };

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
    // or around the wall hint of the goal, if any (e.g. wall seen by the camera), kept in odom
    has_hint_ = false;
    has_whole_ = false;
    const auto & hint = goal_handle->get_goal()->wall_hint;
    if (!hint.header.frame_id.empty()) {
      tf2::Transform hint_frame;
      if (lookup_pose(odom_frame_, hint.header.frame_id, hint_frame)) {
        wall_odom_ = hint_frame * tf2::Vector3(hint.point.x, hint.point.y, 0.0);
        wall_odom_.setZ(0.0);
        has_hint_ = true;
      }
    }
    at_goal_ = false;
    last_seen_ = this->now();
    RCLCPP_INFO(this->get_logger(), "Aligning the base: facing the wall, face at %.2f m", target_distance_);
  }

  // Line fitted to the points of a segment (total least squares): centroid, direction (principal axis of the
  // points), normal pointing from the base origin into the wall, length (extent of the points along the direction)
  struct Line
  {
    tf2::Vector3 centre, direction, normal;
    double length;
  };

  static Line fit_line(const std::vector<tf2::Vector3> & points)
  {
    Line line;
    line.centre = tf2::Vector3(0.0, 0.0, 0.0);
    for (const auto & p : points) {
      line.centre += p;
    }
    line.centre /= static_cast<double>(points.size());
    double sxx = 0.0, syy = 0.0, sxy = 0.0;
    for (const auto & p : points) {
      const tf2::Vector3 d = p - line.centre;
      sxx += d.x() * d.x();
      syy += d.y() * d.y();
      sxy += d.x() * d.y();
    }
    const double phi = 0.5 * std::atan2(2.0 * sxy, sxx - syy);   // direction of the face
    line.direction = tf2::Vector3(std::cos(phi), std::sin(phi), 0.0);
    line.normal = tf2::Vector3(-std::sin(phi), std::cos(phi), 0.0);
    if (line.normal.dot(line.centre) < 0.0) {
      line.normal = -line.normal;
    }
    double low = 0.0, high = 0.0;
    for (const auto & p : points) {
      const double s = (p - line.centre).dot(line.direction);
      low = std::min(low, s);
      high = std::max(high, s);
    }
    line.length = high - low;
    return line;
  }

  // Faces of a piece of the scan (points in scan order): the piece is split at the point farthest from the chord
  // between its ends, while that point is more than corner_distance from it (recursive split of the
  // split-and-merge method). A wall seen from a corner gives its long face and its end
  void split_at_corners(const std::vector<tf2::Vector3> & points, std::vector<std::vector<tf2::Vector3>> & faces) const
  {
    const int n = points.size();
    if (n >= 3) {
      const tf2::Vector3 & a = points.front();
      const tf2::Vector3 chord = points.back() - a;
      const double length = chord.length();
      int corner = -1;
      double farthest = corner_distance_;
      for (int i = 1; i < n - 1 && length > 0.0; ++i) {
        const double d = std::abs(chord.cross(points[i] - a).z()) / length;   // distance from the chord
        if (d > farthest) {
          farthest = d;
          corner = i;
        }
      }
      if (corner > 0) {
        // the corner point belongs to both faces
        split_at_corners(std::vector<tf2::Vector3>(points.begin(), points.begin() + corner + 1), faces);
        split_at_corners(std::vector<tf2::Vector3>(points.begin() + corner, points.end()), faces);
        return;
      }
    }
    faces.push_back(points);
  }

  // Segments of the scan as long as the wall face (Basiri et al., Sect. 3.4, Fig. 9): the scan is split at rays
  // without echo, where two consecutive points are farther than jump_distance, and at corners. Published for blocked_passage.py
  // as centre and normal (x axis, from the base into the wall) in the base frame, at the time of the scan
  void publish_wall_segments(const sensor_msgs::msg::LaserScan & msg, const std::vector<tf2::Vector3> & points,
                             const std::vector<bool> & valid)
  {
    geometry_msgs::msg::PoseArray segments;
    segments.header.stamp = msg.header.stamp;
    segments.header.frame_id = base_frame_;
    std::vector<tf2::Vector3> segment;
    const int n = points.size();
    for (int i = 0; i <= n; ++i) {
      const bool ends = i == n || !valid[i] ||
        (!segment.empty() && points[i].distance(segment.back()) > jump_distance_);
      if (ends) {
        std::vector<std::vector<tf2::Vector3>> faces;
        split_at_corners(segment, faces);
        for (const auto & face : faces) {
          if (static_cast<int>(face.size()) < min_points_) {
            continue;
          }
          const Line line = fit_line(face);
          if (std::abs(line.length - wall_length_) <= length_tolerance_) {
            geometry_msgs::msg::Pose pose;
            pose.position.x = line.centre.x();
            pose.position.y = line.centre.y();
            tf2::Quaternion facing;
            facing.setRPY(0.0, 0.0, std::atan2(line.normal.y(), line.normal.x()));
            pose.orientation = tf2::toMsg(facing);
            segments.poses.push_back(pose);
          }
        }
        segment.clear();
      }
      if (i < n && valid[i]) {
        segment.push_back(points[i]);
      }
    }
    segments_publisher_->publish(segments);
  }

  void scan_callback(const sensor_msgs::msg::LaserScan & msg)
  {
    // Pose of the lidar in the base frame (fixed joint, read once)
    if (!lidar_found_) {
      lidar_found_ = lookup_pose(base_frame_, msg.header.frame_id, lidar_);
      if (!lidar_found_) {
        return;
      }
    }

    // Points of the scan in the base frame, computed once: polar coordinates in the lidar frame, moved by the
    // lidar pose; valid false where the ray has no echo
    const int n = msg.ranges.size();
    std::vector<tf2::Vector3> points(n);
    std::vector<bool> valid(n, false);
    for (int i = 0; i < n; ++i) {
      const double r = msg.ranges[i];
      if (r > msg.range_min && r < msg.range_max) {
        const double a = msg.angle_min + i * msg.angle_increment;
        points[i] = lidar_ * tf2::Vector3(r * std::cos(a), r * std::sin(a), 0.0);
        points[i].setZ(0.0);   // the scan plane: only x and y are used
        valid[i] = true;
      }
    }
    publish_wall_segments(msg, points, valid);

    // No goal: no command, the base is driven by Nav2 on the same topic
    if (!goal_handle_) {
      return;
    }
    // Goal canceled by the client: stop the base and end the goal
    if (goal_handle_->is_canceling()) {
      end_goal(Outcome::kCanceled, "Alignment canceled");
      return;
    }

    // Pose of the base in the odom frame (odometry)
    tf2::Transform base;
    if (!lookup_pose(odom_frame_, base_frame_, base)) {
      stop();
      return;
    }
    const tf2::Transform odom_to_base = base.inverse();   // odom coordinates -> base coordinates

    // Expected wall centre in the base frame: the centre seen last (or the hint), kept in odom
    const tf2::Vector3 track = odom_to_base * wall_odom_;

    // Seed of the wall segment. Wall not seen yet: the closest point in the search cone in front of the base, or
    // the point closest to the wall hint. Then: the point closest to the expected wall centre, so that the wall is
    // followed while the base moves, instead of jumping to the edges of the door
    int seed = -1;
    double best = 0.0;
    for (int i = 0; i < n; ++i) {
      if (!valid[i]) {
        continue;
      }
      const tf2::Vector3 & p = points[i];
      double key;
      if (has_goal_ || has_hint_) {
        key = p.distance(track);
        if (key > (has_goal_ ? track_distance_ : hint_distance_)) {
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

    // Wall segment: points next to the seed, on both sides, until a jump larger than jump_distance or farther
    // than segment_radius from the seed (the wall is 0.40 m long: the edges of the door are not part of it)
    int low = seed, high = seed;
    if (seed >= 0) {
      for (int dir : {-1, 1}) {
        int last = seed;
        for (int i = seed + dir; i >= 0 && i < n; i += dir) {
          if (!valid[i] || points[i].distance(points[last]) > jump_distance_ ||
            points[i].distance(points[seed]) > segment_radius_)
          {
            break;
          }
          last = i;
        }
        (dir < 0 ? low : high) = last;
      }
    }
    // Seen from a corner the segment holds the long face and the end of the wall: the face is the longest piece
    // between the corners (the end is 0.10 m long). A face, not both: their common line would give a wrong normal
    std::vector<tf2::Vector3> wall;
    int faces_seen = 0;
    if (seed >= 0) {
      std::vector<std::vector<tf2::Vector3>> faces;
      split_at_corners(std::vector<tf2::Vector3>(points.begin() + low, points.begin() + high + 1), faces);
      faces_seen = faces.size();
      double longest = -1.0;
      for (const auto & face : faces) {
        const double length = face.front().distance(face.back());
        if (static_cast<int>(face.size()) >= min_points_ && length > longest) {
          longest = length;
          wall = face;
        }
      }
    }
    const bool seen = static_cast<int>(wall.size()) >= min_points_;

    double face_distance = 0.0;
    if (seen) {
      // Line of the wall face: centroid, normal pointing from the base into the wall, length of the face seen
      const Line line = fit_line(wall);
      tf2::Vector3 c = line.centre;
      tf2::Vector3 normal = line.normal;

      // Seen only in part (an end out of the field of view of the lidar, or hidden), the centroid is not the centre
      // of the wall and the line is pulled by the end of the wall: the face last seen whole is kept, in odom (the
      // wall does not move)
      const bool whole = line.length >= wall_length_ - length_tolerance_;
      const double base_yaw = tf2::getYaw(base.getRotation());
      if (whole || !has_whole_) {
        normal_yaw_odom_ = std::atan2(normal.y(), normal.x()) + base_yaw;
        has_whole_ = whole;
      } else {
        c = track;
        normal = tf2::Vector3(std::cos(normal_yaw_odom_ - base_yaw), std::sin(normal_yaw_odom_ - base_yaw), 0.0);
      }
      const double normal_yaw = std::atan2(normal.y(), normal.x());

      // Safety: face closer than the circumscribed radius, the base would hit the wall while turning. Distance
      // from the face itself, not from its line: seen from a corner, the base may be beside the wall, close to the
      // line of the face but far from the face
      face_distance = normal.dot(c);
      const double along = std::max(std::abs(normal.y() * c.x() - normal.x() * c.y()) - 0.5 * wall_length_, 0.0);
      if (std::hypot(face_distance, along) < min_clearance_) {
        end_goal(Outcome::kAborted, "too close to the wall", face_distance, normal_yaw);
        return;
      }

      // Goal pose: on the normal through the centre of the face, at target_distance, x axis along the normal.
      // Built in the base frame, kept in odom together with the wall centre
      tf2::Quaternion facing;
      facing.setRPY(0.0, 0.0, normal_yaw);
      goal_odom_ = base * tf2::Transform(facing, c - target_distance_ * normal);
      wall_odom_ = base * c;
      has_goal_ = true;
      last_seen_ = this->now();
    } else if (!has_goal_) {
      // Wall never seen since the goal was accepted: no goal to drive to
      stop();
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Wall not found in the scan");
      check_lost("wall not found in the scan");
      return;
    }

    // Goal pose in the current base frame: its position is the position error, its yaw the yaw error
    const tf2::Transform goal = odom_to_base * goal_odom_;
    const double gx = goal.getOrigin().x();
    const double gy = goal.getOrigin().y();
    const double e_p = std::hypot(gx, gy);                  // distance of the base centre from the goal point
    const double e_psi = tf2::getYaw(goal.getRotation());   // in (-pi, pi], from atan2

    // Diagnostics, once per second: wall visible, goal point (base frame), errors
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
      "seen %d, points %zu, faces %d, goal (%.2f, %.2f), e_p %.3f, e_psi %.3f, at_goal %d",
      seen, wall.size(), faces_seen, gx, gy, e_p, e_psi, at_goal_);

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
      RCLCPP_INFO(this->get_logger(),
        "Base aligned: wall face at %.3f m, yaw error %.3f rad, position error %.3f m (%zu points)",
        face_distance, e_psi, e_p, wall.size());
      end_goal(Outcome::kSucceeded, "Base aligned", face_distance, e_psi);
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
      end_goal(Outcome::kAborted, reason);
    }
  }

  // Pose of `child` in `parent` from TF; false, with a warning, if it is not available
  bool lookup_pose(const std::string & parent, const std::string & child, tf2::Transform & pose)
  {
    try {
      tf2::fromMsg(tf_buffer_->lookupTransform(parent, child, tf2::TimePointZero).transform, pose);
      return true;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "Pose of %s in %s not available: %s", child.c_str(), parent.c_str(), ex.what());
      return false;
    }
  }

  // Ends the goal being executed with its result, stopping the base
  void end_goal(Outcome outcome, const std::string & message, double wall_distance = 0.0, double yaw_error = 0.0)
  {
    stop();
    auto result = std::make_shared<AlignBase::Result>();
    result->success = (outcome == Outcome::kSucceeded);
    result->message = message;
    result->wall_distance = wall_distance;
    result->yaw_error = yaw_error;
    if (outcome == Outcome::kSucceeded) {
      goal_handle_->succeed(result);
    } else if (outcome == Outcome::kAborted) {
      goal_handle_->abort(result);
      RCLCPP_WARN(this->get_logger(), "Alignment aborted: %s", message.c_str());
    } else {
      goal_handle_->canceled(result);
      RCLCPP_INFO(this->get_logger(), "Alignment canceled");
    }
    goal_handle_.reset();
  }




  double target_distance_, search_angle_, jump_distance_, corner_distance_;
  double k_v_, k_w_, max_v_, max_w_, align_angle_;
  double tolerance_distance_, tolerance_angle_, tolerance_normal_;
  double reposition_distance_, track_distance_, hint_distance_, segment_radius_, lost_timeout_, min_clearance_;
  double wall_length_, length_tolerance_;
  int min_points_;
  std::string odom_frame_, base_frame_;

  // Goal pose and wall centre in the odom frame, valid once the wall has been seen; phase of the control
  bool has_goal_ = false;
  bool has_hint_ = false;
  bool has_whole_ = false;         // the face has been seen whole: normal_yaw_odom_ and wall_odom_ are reliable
  double normal_yaw_odom_ = 0.0;
  bool at_goal_ = false;
  tf2::Transform goal_odom_ = tf2::Transform::getIdentity();
  tf2::Vector3 wall_odom_{0.0, 0.0, 0.0};
  rclcpp::Time last_seen_;    // last scan with the wall, to abort when it is lost

  // Pose of the lidar in the base frame, read once from TF
  bool lidar_found_ = false;
  tf2::Transform lidar_ = tf2::Transform::getIdentity();

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr segments_publisher_;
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