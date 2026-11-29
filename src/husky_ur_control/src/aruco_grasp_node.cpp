// Grasp sequence driven by the ArUco marker on the wall.
// Keeps the latest marker pose (published by aruco_ros in arm_base_link) and, on command,
// sends goals to ros2_kdl_node and attach/detach requests to the gripper, after checking
// with TF that the gripper is where it should be.

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include <kdl/frames.hpp>

using std::placeholders::_1;

class ArucoGraspNode : public rclcpp::Node
{
    public:
        ArucoGraspNode()
        : Node("aruco_grasp_node")
        {
            // poses along the vertical, relative to the marker height (m)
            declare_parameter("approach_height", 0.30);   // camera must still see the marker
            get_parameter("approach_height", approach_height_);
            declare_parameter("grasp_depth", 0.001);
            get_parameter("grasp_depth", grasp_depth_);
            declare_parameter("lift_height", 0.35);
            get_parameter("lift_height", lift_height_);
            declare_parameter("drop_height", 0.008);
            get_parameter("drop_height", drop_height_);
            declare_parameter("retreat_height", 0.25);
            get_parameter("retreat_height", retreat_height_);
            // deposit point (x, y) and yaw of the wall there
            declare_parameter("place_position", std::vector<double>{0.35, 0.55});
            get_parameter("place_position", place_position_);
            declare_parameter("place_yaw", 1.5708);
            get_parameter("place_yaw", place_yaw_);
            // checks: arrival, position and yaw of the gripper, wall moved, age of the detection
            declare_parameter("arrive_tol", 0.005);
            get_parameter("arrive_tol", arrive_tol_);
            declare_parameter("xy_tol", 0.01);
            get_parameter("xy_tol", xy_tol_);
            declare_parameter("z_tol", 0.005);
            get_parameter("z_tol", z_tol_);
            declare_parameter("yaw_tol", 0.05);
            get_parameter("yaw_tol", yaw_tol_);
            declare_parameter("move_tol", 0.01);
            get_parameter("move_tol", move_tol_);
            declare_parameter("max_marker_age", 0.5);
            get_parameter("max_marker_age", max_marker_age_);
            // frames: goals and marker pose, and the gripper
            declare_parameter("reference_frame", "arm_base_link");
            get_parameter("reference_frame", reference_frame_);
            declare_parameter("gripper_frame", "arm_grasp_point");
            get_parameter("gripper_frame", gripper_frame_);

            // TF: measured pose of the gripper
            tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

            markerSubscriber_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
                "/aruco_single/pose", 10, std::bind(&ArucoGraspNode::marker_subscriber, this, _1));
            commandSubscriber_ = this->create_subscription<std_msgs::msg::String>(
                "/arm/vision_command", 10, std::bind(&ArucoGraspNode::command_subscriber, this, _1));
            gripperSubscriber_ = this->create_subscription<std_msgs::msg::String>(
                "/arm/gripper/state", 10, std::bind(&ArucoGraspNode::gripper_subscriber, this, _1));
            goalPublisher_ = this->create_publisher<geometry_msgs::msg::Pose>("/arm/goal_pose", 10);
            attachPublisher_ = this->create_publisher<std_msgs::msg::Empty>("/arm/gripper/attach", 10);
            detachPublisher_ = this->create_publisher<std_msgs::msg::Empty>("/arm/gripper/detach", 10);

            RCLCPP_INFO(get_logger(), "Commands on /arm/vision_command: "
                        "approach, grasp, attach, lift, place, lower, release");
        }

    private:

        // latest marker pose, with its time stamp
        void marker_subscriber(const geometry_msgs::msg::PoseStamped& msg){
            if (msg.header.frame_id != reference_frame_){
                RCLCPP_WARN_ONCE(get_logger(), "Marker pose in frame '%s', expected '%s': ignored",
                                 msg.header.frame_id.c_str(), reference_frame_.c_str());
                return;
            }
            last_marker_ = msg;
            marker_seen_ = true;
        }

        // state of the detachable joint; after a release, move up once the wall is free
        void gripper_subscriber(const std_msgs::msg::String& msg){
            attached_ = (msg.data == "attached");
            if (msg.data == "detached" && releasing_){
                releasing_ = false;
                publish_goal(place_position_[0], place_position_[1],
                             target_.position.z + retreat_height_, place_yaw_);
            }
        }

        void command_subscriber(const std_msgs::msg::String& msg){
            const std::string& cmd = msg.data;

            if (cmd == "approach"){
                if (!marker_fresh()){
                    RCLCPP_WARN(get_logger(), "Approach rejected: marker not visible"); return;
                }
                // snapshot of the marker pose, the target of the whole grasp
                set_target(last_marker_.pose);
                RCLCPP_INFO(get_logger(), "Marker at [%.4f, %.4f, %.4f], yaw %.3f rad",
                            target_.position.x, target_.position.y, target_.position.z, target_yaw_);
                publish_goal(target_.position.x, target_.position.y,
                             target_.position.z + approach_height_, target_yaw_);
            }
            else if (cmd == "grasp"){
                if (!target_set_){
                    RCLCPP_WARN(get_logger(), "Grasp rejected: send 'approach' first"); return;
                }
                if (!arrived()){
                    RCLCPP_WARN(get_logger(), "Grasp rejected: the arm is not at the approach pose yet"); return;
                }
                if (!marker_fresh()){
                    RCLCPP_WARN(get_logger(), "Grasp rejected: marker not visible from the approach pose"); return;
                }
                // look at the marker again: if the wall moved, approach its new pose
                const auto& p = last_marker_.pose.position;
                double d = std::sqrt(std::pow(p.x - target_.position.x, 2) +
                                     std::pow(p.y - target_.position.y, 2) +
                                     std::pow(p.z - target_.position.z, 2));
                double dyaw = angle_diff(marker_yaw(last_marker_.pose), target_yaw_);
                if (d > move_tol_ || std::fabs(dyaw) > yaw_tol_){
                    RCLCPP_WARN(get_logger(), "The wall moved (%.1f mm, %.3f rad): new approach, "
                                "send 'grasp' again when the arm stops", 1000*d, dyaw);
                    set_target(last_marker_.pose);
                    publish_goal(target_.position.x, target_.position.y,
                                 target_.position.z + approach_height_, target_yaw_);
                    return;
                }
                publish_goal(target_.position.x, target_.position.y,
                             target_.position.z - grasp_depth_, target_yaw_);
            }
            else if (cmd == "attach"){
                if (!target_set_){
                    RCLCPP_WARN(get_logger(), "Attach rejected: no target"); return;
                }
                if (!arrived()){
                    RCLCPP_WARN(get_logger(), "Attach rejected: the arm has not reached the grasp pose"); return;
                }
                double gx, gy, gz, gyaw;
                if (!gripper_pose(gx, gy, gz, gyaw)) return;
                // the magnet holds only if the gripper is on the plate, centred and aligned
                double dxy = std::hypot(gx - target_.position.x, gy - target_.position.y);
                double dz = std::fabs(gz - target_.position.z);
                double dyaw = std::fabs(angle_diff(gyaw, target_yaw_));
                if (dxy > xy_tol_ || dz > z_tol_ || dyaw > yaw_tol_){
                    RCLCPP_WARN(get_logger(), "Attach rejected: gripper off the plate "
                                "(xy %.1f mm, z %.1f mm, yaw %.3f rad)", 1000*dxy, 1000*dz, dyaw);
                    return;
                }
                attachPublisher_->publish(std_msgs::msg::Empty());
                RCLCPP_INFO(get_logger(), "Attach sent (xy %.1f mm, z %.1f mm, yaw %.3f rad)",
                            1000*dxy, 1000*dz, dyaw);
            }
            else if (cmd == "lift" || cmd == "place" || cmd == "lower"){
                if (!attached_){
                    RCLCPP_WARN(get_logger(), "%s rejected: the wall is not attached", cmd.c_str()); return;
                }
                if (cmd == "lift")
                    publish_goal(target_.position.x, target_.position.y,
                                 target_.position.z + lift_height_, target_yaw_);
                else if (cmd == "place")
                    publish_goal(place_position_[0], place_position_[1],
                                 target_.position.z + lift_height_, place_yaw_);
                else
                    publish_goal(place_position_[0], place_position_[1],
                                 target_.position.z + drop_height_, place_yaw_);
            }
            else if (cmd == "release"){
                if (!attached_){
                    RCLCPP_WARN(get_logger(), "Release rejected: the wall is not attached"); return;
                }
                if (!arrived()){
                    RCLCPP_WARN(get_logger(), "Release rejected: the arm has not reached the drop pose"); return;
                }
                releasing_ = true;   // the retreat goal is sent when the state becomes 'detached'
                detachPublisher_->publish(std_msgs::msg::Empty());
                RCLCPP_INFO(get_logger(), "Detach sent");
            }
            else {
                RCLCPP_WARN(get_logger(), "Unknown command '%s'", cmd.c_str());
            }
        }

        // goal of the grasp point: gripper looking down, turned by yaw about the vertical
        void publish_goal(double x, double y, double z, double yaw){
            KDL::Rotation R_goal = KDL::Rotation::RotZ(yaw)*KDL::Rotation::RotY(M_PI);
            geometry_msgs::msg::Pose goal;
            goal.position.x = x;
            goal.position.y = y;
            goal.position.z = z;
            R_goal.GetQuaternion(goal.orientation.x, goal.orientation.y,
                                 goal.orientation.z, goal.orientation.w);
            goalPublisher_->publish(goal);
            last_goal_ = goal.position;
            RCLCPP_INFO(get_logger(), "Goal sent: [%.4f, %.4f, %.4f], yaw %.3f rad", x, y, z, yaw);
        }

        void set_target(const geometry_msgs::msg::Pose& pose){
            target_ = pose;
            target_yaw_ = marker_yaw(pose);
            target_set_ = true;
        }

        // the latest detection is recent (the marker is in view now)
        bool marker_fresh(){
            if (!marker_seen_) return false;
            double age = (this->get_clock()->now() - rclcpp::Time(last_marker_.header.stamp)).seconds();
            return age < max_marker_age_;
        }

        // measured pose of the gripper from TF: position and yaw about the vertical
        bool gripper_pose(double& x, double& y, double& z, double& yaw){
            geometry_msgs::msg::TransformStamped tf;
            try {
                tf = tf_buffer_->lookupTransform(reference_frame_, gripper_frame_, tf2::TimePointZero);
            } catch (const tf2::TransformException& ex) {
                RCLCPP_WARN(get_logger(), "No gripper pose from TF: %s", ex.what());
                return false;
            }
            x = tf.transform.translation.x;
            y = tf.transform.translation.y;
            z = tf.transform.translation.z;
            const auto& q = tf.transform.rotation;
            KDL::Rotation R = KDL::Rotation::Quaternion(q.x, q.y, q.z, q.w);
            // R = Rz(yaw) Ry(pi): its second column is (-sin(yaw), cos(yaw), 0)
            yaw = std::atan2(-R(0, 1), R(1, 1));
            return true;
        }

        // the gripper is within arrive_tol of the last goal sent
        bool arrived(){
            double x, y, z, yaw;
            if (!gripper_pose(x, y, z, yaw)) return false;
            double d = std::sqrt(std::pow(x - last_goal_.x, 2) + std::pow(y - last_goal_.y, 2) +
                                 std::pow(z - last_goal_.z, 2));
            return d < arrive_tol_;
        }

        // yaw of the marker about the vertical (the top of the wall is horizontal)
        static double marker_yaw(const geometry_msgs::msg::Pose& pose){
            const auto& q = pose.orientation;
            KDL::Rotation R = KDL::Rotation::Quaternion(q.x, q.y, q.z, q.w);
            return std::atan2(R(1, 0), R(0, 0));
        }

        // difference of two angles, in (-pi, pi]
        static double angle_diff(double a, double b){
            return std::atan2(std::sin(a - b), std::cos(a - b));
        }

        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr markerSubscriber_;
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr commandSubscriber_;
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr gripperSubscriber_;
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr goalPublisher_;
        rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr attachPublisher_;
        rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr detachPublisher_;
        std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

        double approach_height_, grasp_depth_, lift_height_, drop_height_, retreat_height_;
        std::vector<double> place_position_;
        double place_yaw_;
        double arrive_tol_, xy_tol_, z_tol_, yaw_tol_, move_tol_, max_marker_age_;
        std::string reference_frame_, gripper_frame_;

        geometry_msgs::msg::PoseStamped last_marker_;   // latest detection
        geometry_msgs::msg::Pose target_;               // marker pose used for the grasp
        geometry_msgs::msg::Point last_goal_;           // last goal sent to ros2_kdl_node
        double target_yaw_ = 0.0;
        bool marker_seen_ = false;
        bool target_set_ = false;
        bool attached_ = false;
        bool releasing_ = false;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ArucoGraspNode>());
    rclcpp::shutdown();
    return 0;
}