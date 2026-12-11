// Grasp sequence driven by the pose of the wall, as an action server (/arm/grasp_step).
// Keeps the latest wall pose (topic wall_pose, remapped by the launch file: the ArUco marker of aruco_ros now,
// a markerless detector later) and, for each step, sends goals to the MoveArm action of ros2_kdl_node and
// attach/detach requests to the gripper, after checking with TF that the gripper is where it should be.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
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
#include "tf2_kdl/tf2_kdl.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "husky_ur_interfaces/action/move_arm.hpp"
#include "husky_ur_interfaces/action/grasp_step.hpp"
#include <kdl/frames.hpp>


using std::placeholders::_1;
using std::placeholders::_2;
using MoveArm = husky_ur_interfaces::action::MoveArm;
using GraspStep = husky_ur_interfaces::action::GraspStep;
using GoalHandleMoveArm = rclcpp_action::ClientGoalHandle<MoveArm>;     // client side: a goal sent
using GoalHandleGraspStep = rclcpp_action::ServerGoalHandle<GraspStep>; // server side: a goal received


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

            // pose of the wall, from any detector (remapped by the launch file)
            wallSubscriber_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
                "wall_pose", 10, std::bind(&ArucoGraspNode::wall_pose_subscriber, this, _1));
            gripperSubscriber_ = this->create_subscription<std_msgs::msg::String>(
                "/arm/gripper/state", 10, std::bind(&ArucoGraspNode::gripper_subscriber, this, _1));
            attachPublisher_ = this->create_publisher<std_msgs::msg::Empty>("/arm/gripper/attach", 10);
            detachPublisher_ = this->create_publisher<std_msgs::msg::Empty>("/arm/gripper/detach", 10);


            // client of the arm motions of ros2_kdl_node, server of the grasp steps
            move_client_ = rclcpp_action::create_client<MoveArm>(this, "/arm/move_arm");
            step_server_ = rclcpp_action::create_server<GraspStep>(this, "/arm/grasp_step",
                std::bind(&ArucoGraspNode::handle_goal, this, _1, _2),
                std::bind(&ArucoGraspNode::handle_cancel, this, _1),
                std::bind(&ArucoGraspNode::handle_accepted, this, _1));
            // ends a canceled step that has no arm motion to cancel (attach, release: they wait for the gripper)
            cancelTimer_ = this->create_wall_timer(std::chrono::milliseconds(100),
                std::bind(&ArucoGraspNode::check_cancel, this));

            RCLCPP_INFO(get_logger(), "Grasp steps on /arm/grasp_step: "
                        "approach, grasp, attach, lift, place, lower, release");
        }

    private:

        // How a step ends
        enum class Outcome { kSucceeded, kAborted, kCanceled };

        // latest wall pose, with its time stamp
        void wall_pose_subscriber(const geometry_msgs::msg::PoseStamped& msg){
            if (msg.header.frame_id != reference_frame_){
                RCLCPP_WARN_ONCE(get_logger(), "Wall pose in frame '%s', expected '%s': ignored",
                                 msg.header.frame_id.c_str(), reference_frame_.c_str());
                return;
            }
            last_wall_ = msg;
            wall_seen_ = true;
        }

        // state of the detachable joint: ends the attach step; after a release, move back once the wall is free
        void gripper_subscriber(const std_msgs::msg::String& msg){
            attached_ = (msg.data == "attached");
            if (attached_ && waiting_attach_){
                finish_step(Outcome::kSucceeded, "Wall attached");
            }
            if (msg.data == "detached" && releasing_){
                releasing_ = false;
                send_move(backed_off(place_, retreat_height_));
            }
        }

        // Action server (tutorial "Writing an action server and client (C++)"): one step at a time
        rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID & uuid,
                                                std::shared_ptr<const GraspStep::Goal> goal){
            (void)uuid;
            static const std::vector<std::string> commands =
                {"approach", "grasp", "attach", "lift", "place", "lower", "release"};
            if (std::find(commands.begin(), commands.end(), goal->command) == commands.end()){
                RCLCPP_WARN(get_logger(), "Step rejected: unknown command '%s'", goal->command.c_str());
                return rclcpp_action::GoalResponse::REJECT;
            }
            if (goal->command == "place" && !goal->side.empty() && goal->side != "left" && goal->side != "right"){
                RCLCPP_WARN(get_logger(), "Step rejected: unknown side '%s'", goal->side.c_str());
                return rclcpp_action::GoalResponse::REJECT;
            }
            if (step_handle_){
                RCLCPP_WARN(get_logger(), "Step rejected: another step is running");
                return rclcpp_action::GoalResponse::REJECT;
            }
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        }

        // Every step can be canceled. An arm motion running: the cancel is forwarded to ros2_kdl_node and the step
        // ends with its result. A step waiting for the gripper (attach, release), whose state may never come (attach
        // refused by magnet_gripper.py): check_cancel ends it, so the next steps are not rejected
        rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleGraspStep> goal_handle){
            (void)goal_handle;
            if (move_handle_){
                move_client_->async_cancel_goal(move_handle_);
                RCLCPP_INFO(get_logger(), "Cancel request forwarded to ros2_kdl_node");
            } else {
                RCLCPP_INFO(get_logger(), "Cancel request received");
            }
            return rclcpp_action::CancelResponse::ACCEPT;
        }

        // A step being canceled with no arm motion running or about to start ends here
        void check_cancel(){
            if (step_handle_ && step_handle_->is_canceling() && !move_handle_ && !move_pending_){
                finish_step(Outcome::kCanceled, "Step canceled");
            }
        }

        // the checks of the step run here: a failed check ends the step with its reason
        void handle_accepted(const std::shared_ptr<GoalHandleGraspStep> goal_handle){
            step_handle_ = goal_handle;
            const std::string cmd = goal_handle->get_goal()->command;
            side_ = goal_handle->get_goal()->side;
            RCLCPP_INFO(get_logger(), "Step '%s'", cmd.c_str());
            if (cmd != "attach" && !move_client_->action_server_is_ready()){
                finish_step(Outcome::kAborted, "MoveArm action server not available");
                return;
            }
            std::string reason = run_step(cmd);
            if (!reason.empty()){
                finish_step(Outcome::kAborted, reason);
            }
        }

        // goal of the grasp point sent to ros2_kdl_node
        void send_move(const KDL::Frame& goal_frame){
            MoveArm::Goal goal;
            goal.pose = tf2::toMsg(goal_frame);
            last_goal_ = goal_frame.p;

            // client side of the tutorial: three callbacks, none of them blocks the executor
            auto options = rclcpp_action::Client<MoveArm>::SendGoalOptions();
            options.goal_response_callback = std::bind(&ArucoGraspNode::move_response, this, _1);
            options.feedback_callback = std::bind(&ArucoGraspNode::move_feedback, this, _1, _2);
            options.result_callback = std::bind(&ArucoGraspNode::move_result, this, _1);
            move_pending_ = true;   // until ros2_kdl_node accepts or rejects it
            move_client_->async_send_goal(goal, options);
            RCLCPP_INFO(get_logger(), "Goal sent: [%.4f, %.4f, %.4f]",
                        goal_frame.p.x(), goal_frame.p.y(), goal_frame.p.z());
        }

        // ros2_kdl_node accepted or rejected the motion
        void move_response(const GoalHandleMoveArm::SharedPtr & goal_handle){
            move_pending_ = false;
            if (!goal_handle){
                if (step_handle_) finish_step(Outcome::kAborted, "arm goal rejected by ros2_kdl_node (see its log)");
                return;
            }
            move_handle_ = goal_handle;
            // step canceled while the goal was on its way: cancel the motion too
            if (step_handle_ && step_handle_->is_canceling()){
                move_client_->async_cancel_goal(move_handle_);
            }
        }

        // error of the arm motion, forwarded as feedback of the step
        void move_feedback(GoalHandleMoveArm::SharedPtr, const std::shared_ptr<const MoveArm::Feedback> feedback){
            if (!step_handle_) return;
            auto step_feedback = std::make_shared<GraspStep::Feedback>();
            step_feedback->position_error = feedback->position_error;
            step_handle_->publish_feedback(step_feedback);
        }

        // end of the arm motion: end of the step
        void move_result(const GoalHandleMoveArm::WrappedResult & result){
            move_handle_.reset();
            if (!step_handle_) return;
            if (result.code == rclcpp_action::ResultCode::CANCELED){
                finish_step(Outcome::kCanceled, "Step canceled");
            }
            else if (result.code != rclcpp_action::ResultCode::SUCCEEDED){
                finish_step(Outcome::kAborted, "arm motion failed: " + result.result->message);
            }
            else if (retry_){
                finish_step(Outcome::kAborted, "the wall moved: new approach done, send 'grasp' again");
            }
            else {
                finish_step(Outcome::kSucceeded, "Motion completed");
            }
        }

        // ends the step being executed, with its result
        void finish_step(Outcome outcome, const std::string& message){
            auto result = std::make_shared<GraspStep::Result>();
            result->success = (outcome == Outcome::kSucceeded);
            result->message = message;
            if (outcome == Outcome::kSucceeded){
                step_handle_->succeed(result);
                RCLCPP_INFO(get_logger(), "Step done: %s", message.c_str());
            } else if (outcome == Outcome::kAborted){
                step_handle_->abort(result);
                RCLCPP_WARN(get_logger(), "Step failed: %s", message.c_str());
            } else {
                step_handle_->canceled(result);
                RCLCPP_INFO(get_logger(), "Step canceled");
            }
            step_handle_.reset();
            waiting_attach_ = false;
            releasing_ = false;
            retry_ = false;
        }

        // Gripper orientation for a grasp on the wall: tool z axis into the plate. The top of the wall is
        // horizontal, so the wall rotation is reduced to its yaw (roll and pitch are detection noise);
        // for a tilted wall this becomes R_wall * Ry(pi)
        static KDL::Rotation grasp_rotation(const KDL::Rotation& R_wall){
            double roll, pitch, yaw;
            R_wall.GetRPY(roll, pitch, yaw);
            return KDL::Rotation::RotZ(yaw)*KDL::Rotation::RotY(M_PI);
        }

        // grasp frame on a wall pose: centre of the plate, gripper orientation
        static KDL::Frame grasp_frame(const geometry_msgs::msg::Pose& wall){
            KDL::Frame F;
            tf2::fromMsg(wall, F);
            return KDL::Frame(grasp_rotation(F.M), F.p);
        }

        // frame at distance h from F, back along the tool z axis (above F for a gripper looking down)
        static KDL::Frame backed_off(const KDL::Frame& F, double h){
            return KDL::Frame(F.M, F.p - h*F.M.UnitZ());
        }

        // angle of the rotation from Ra to Rb: the whole orientation error in one number
        static double rotation_angle(const KDL::Rotation& Ra, const KDL::Rotation& Rb){
            KDL::Vector axis;
            return (Ra.Inverse()*Rb).GetRotAngle(axis);
        }

        // grasp frame on the wall and at the deposit (given point and yaw, at the height of the plate)
        void set_target(const geometry_msgs::msg::Pose& wall){
            target_ = grasp_frame(wall);
            place_ = KDL::Frame(KDL::Rotation::RotZ(place_yaw_)*KDL::Rotation::RotY(M_PI),
                                KDL::Vector(place_position_[0], place_position_[1], target_.p.z()));
            target_set_ = true;
        }

        // the latest wall pose is recent (the wall is in view now)
        bool wall_fresh(){
            if (!wall_seen_) return false;
            double age = (this->get_clock()->now() - rclcpp::Time(last_wall_.header.stamp)).seconds();
            return age < max_marker_age_;
        }

        // measured pose of the gripper from TF
        bool measured_gripper(KDL::Frame& G){
            try {
                G = tf2::transformToKDL(
                    tf_buffer_->lookupTransform(reference_frame_, gripper_frame_, tf2::TimePointZero));
                return true;
            } catch (const tf2::TransformException& ex) {
                RCLCPP_WARN(get_logger(), "No gripper pose from TF: %s", ex.what());
                return false;
            }
        }

        // the gripper is within arrive_tol of the last goal sent
        bool arrived(){
            KDL::Frame G;
            if (!measured_gripper(G)) return false;
            double d = (G.p - last_goal_).Norm();
            if (d >= arrive_tol_){
                RCLCPP_WARN(get_logger(), "Gripper %.1f mm from the last goal (tolerance %.1f mm)",
                            1000*d, 1000*arrive_tol_);
            }
            return d < arrive_tol_;
        }

        // starts a step; returns why it cannot be done, empty if it started
        std::string run_step(const std::string& cmd){
            if (cmd == "approach"){
                if (!wall_fresh()) return "wall not visible";
                // snapshot of the wall pose, the target of the whole grasp
                set_target(last_wall_.pose);
                RCLCPP_INFO(get_logger(), "Wall at [%.4f, %.4f, %.4f]",
                            target_.p.x(), target_.p.y(), target_.p.z());
                send_move(backed_off(target_, approach_height_));
            }
            else if (cmd == "grasp"){
                if (!target_set_) return "send 'approach' first";
                if (!arrived()) return "the arm is not at the approach pose";
                if (!wall_fresh()) return "wall not visible from the approach pose";
                // look at the wall again: if it moved, approach its new pose
                const KDL::Frame seen = grasp_frame(last_wall_.pose);
                double d = (seen.p - target_.p).Norm();
                double angle = rotation_angle(target_.M, seen.M);
                if (d > move_tol_ || angle > yaw_tol_){
                    RCLCPP_WARN(get_logger(), "The wall moved (%.1f mm, %.3f rad): new approach", 1000*d, angle);
                    set_target(last_wall_.pose);
                    retry_ = true;   // the step ends with success false once the arm is at the new approach pose
                    send_move(backed_off(target_, approach_height_));
                    return "";
                }
                send_move(backed_off(target_, -grasp_depth_));   // grasp_depth into the plate
            }
            else if (cmd == "attach"){
                if (!target_set_) return "no target";
                if (!arrived()) return "the arm has not reached the grasp pose";
                KDL::Frame G;
                if (!measured_gripper(G)) return "no gripper pose from TF";
                // the magnet holds only if the gripper is on the plate: offset along the approach axis (height),
                // offset across it (centring) and rotation with respect to the grasp frame
                const KDL::Vector e = G.p - target_.p;
                const KDL::Vector axis = target_.M.UnitZ();
                double dz = std::fabs(KDL::dot(e, axis));
                double dxy = (e - KDL::dot(e, axis)*axis).Norm();
                double angle = rotation_angle(target_.M, G.M);
                if (dxy > xy_tol_ || dz > z_tol_ || angle > yaw_tol_){
                    char reason[100];
                    std::snprintf(reason, sizeof(reason), "gripper off the plate (xy %.1f mm, z %.1f mm, %.3f rad)",
                                  1000*dxy, 1000*dz, angle);
                    return reason;
                }
                waiting_attach_ = true;   // the step ends when the gripper state becomes 'attached'
                attachPublisher_->publish(std_msgs::msg::Empty());
                RCLCPP_INFO(get_logger(), "Attach sent (xy %.1f mm, z %.1f mm, %.3f rad)",
                            1000*dxy, 1000*dz, angle);
            }
            else if (cmd == "lift" || cmd == "place" || cmd == "lower"){
                if (!attached_) return "the wall is not attached";
                if (cmd == "lift")
                    send_move(backed_off(target_, lift_height_));
                else if (cmd == "place"){
                    // deposit on the side chosen by the mission coordinator: the right one is the left one
                    // (place_position, place_yaw) mirrored about the axis of the base
                    const double sign = (side_ == "right") ? -1.0 : 1.0;
                    place_ = KDL::Frame(KDL::Rotation::RotZ(sign*place_yaw_)*KDL::Rotation::RotY(M_PI),
                                        KDL::Vector(place_position_[0], sign*place_position_[1], target_.p.z()));
                    RCLCPP_INFO(get_logger(), "Deposit on the %s", sign > 0 ? "left" : "right");
                    send_move(backed_off(place_, lift_height_));
                }
                else
                    send_move(backed_off(place_, drop_height_));
            }
            else if (cmd == "release"){
                if (!attached_) return "the wall is not attached";
                if (!arrived()) return "the arm has not reached the drop pose";
                releasing_ = true;   // the retreat motion starts when the state becomes 'detached'
                detachPublisher_->publish(std_msgs::msg::Empty());
                RCLCPP_INFO(get_logger(), "Detach sent");
            }
            return "";
        }


        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr wallSubscriber_;
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr gripperSubscriber_;
        rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr attachPublisher_;
        rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr detachPublisher_;
        std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
        rclcpp_action::Client<MoveArm>::SharedPtr move_client_;
        rclcpp_action::Server<GraspStep>::SharedPtr step_server_;
        GoalHandleMoveArm::SharedPtr move_handle_;            // arm motion of the step, null if none
        std::shared_ptr<GoalHandleGraspStep> step_handle_;    // step being executed, null if none
        rclcpp::TimerBase::SharedPtr cancelTimer_;

        double approach_height_, grasp_depth_, lift_height_, drop_height_, retreat_height_;
        std::vector<double> place_position_;
        double place_yaw_;
        double arrive_tol_, xy_tol_, z_tol_, yaw_tol_, move_tol_, max_marker_age_;
        std::string reference_frame_, gripper_frame_;

        geometry_msgs::msg::PoseStamped last_wall_;   // latest wall pose
        KDL::Frame target_;                          // grasp frame on the wall, frozen at the approach
        KDL::Frame place_;                           // grasp frame at the deposit
        KDL::Vector last_goal_;                      // position of the last goal sent to MoveArm
        bool wall_seen_ = false;
        bool target_set_ = false;
        bool attached_ = false;
        bool releasing_ = false;
        bool waiting_attach_ = false;   // attach sent, waiting for the gripper state
        bool retry_ = false;            // the wall moved during 'grasp': new approach running
        bool move_pending_ = false;     // MoveArm goal sent, not yet accepted or rejected
        std::string side_;              // side of the deposit in the step being run (place)
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ArucoGraspNode>());
    rclcpp::shutdown();
    return 0;
}