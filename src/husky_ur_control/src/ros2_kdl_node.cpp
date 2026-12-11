// Copyright  (C)  2007  Francois Cauwe <francois at cauwe dot org>
 
// This library is free software; you can redistribute it and/or
// modify it under the terms of the GNU Lesser General Public
// License as published by the Free Software Foundation; either
// version 2.1 of the License, or (at your option) any later version.
 
#include <chrono>
#include <memory>
#include <algorithm>
#include <stdexcept>
#include <thread>

#include "std_msgs/msg/float64_multi_array.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "std_msgs/msg/string.hpp"

#include "rclcpp/rclcpp.hpp"

#include "rclcpp_action/rclcpp_action.hpp"
#include "husky_ur_interfaces/action/move_arm.hpp"

#include "kdl_robot.h"
#include "kdl_control.h"
#include "kdl_planner.h"
#include "kdl_parser/kdl_parser.hpp"
 
using namespace KDL;
using FloatArray = std_msgs::msg::Float64MultiArray;
using namespace std::chrono_literals;
using MoveArm = husky_ur_interfaces::action::MoveArm;
using GoalHandleMoveArm = rclcpp_action::ServerGoalHandle<MoveArm>;


class ArmControlNode : public rclcpp::Node
{
    public:
        ArmControlNode()
        : Node("ros2_kdl_node"),
        // non-owning pointer to this node, for the parameter client and spin_some in the constructor: the node is
        // owned by the shared_ptr of main, so the deleter does nothing (an owning one would delete it twice)
        node_handle_(std::shared_ptr<ArmControlNode>(this, [](ArmControlNode*){}))
        {
            // held object: mass, centre of mass and inertia about it, in the grasp point frame
            declare_parameter("payload_mass", 0.0);
            get_parameter("payload_mass", payload_mass_);
            declare_parameter("payload_com", std::vector<double>{0.0, 0.0, 0.0});
            get_parameter("payload_com", payload_com_);
            declare_parameter("payload_inertia", std::vector<double>{0.0, 0.0, 0.0});
            get_parameter("payload_inertia", payload_inertia_);
            
            // declare s_type parameter (trapezoidal, cubic)
            declare_parameter("s_type", "trapezoidal");
            get_parameter("s_type", s_type_);
            RCLCPP_INFO(get_logger(),"Current s type is: '%s'", s_type_.c_str());
            if (!(s_type_ == "trapezoidal" || s_type_ == "cubic"))
            {
                throw std::invalid_argument("s_type '" + s_type_ + "' not valid: use trapezoidal or cubic"); 
            }

            declare_parameter("traj_duration", 1.5);
            get_parameter("traj_duration", traj_duration_);

            declare_parameter("acc_duration", 0.5);
            get_parameter("acc_duration", acc_duration_);

            declare_parameter("trajectory_len", 150);
            get_parameter("trajectory_len", trajectory_len_);

            declare_parameter("Kp", 5.0);
            get_parameter("Kp", Kp_);

            // KDL chain, arm joint names, gains of the joint-space inverse dynamics
            declare_parameter("base_link", "arm_base_link");
            get_parameter("base_link", base_link_);
            declare_parameter("tip_link", "arm_tool0");
            get_parameter("tip_link", tip_link_);
            declare_parameter("joint_names", std::vector<std::string>{});
            get_parameter("joint_names", joint_names_);
            declare_parameter("Kp_joint", 100.0);
            get_parameter("Kp_joint", Kp_joint_);
            declare_parameter("Kd_joint", 20.0);
            get_parameter("Kd_joint", Kd_joint_);
            declare_parameter("start_delay", 2.0);               
            get_parameter("start_delay", start_delay_);

            // Orientation parameters
            declare_parameter("Ko", 10.0);
            get_parameter("Ko", Ko_);
            declare_parameter("max_reach", 0.80);
            get_parameter("max_reach", max_reach_);

            // trajectory times: the trapezoidal profile divides by t_c^2 - T t_c and is valid only for 0 < t_c <= T/2
            if (traj_duration_ <= 0.0) {
                throw std::invalid_argument("traj_duration must be positive");
            }
            if (s_type_ == "trapezoidal" && (acc_duration_ <= 0.0 || acc_duration_ > 0.5*traj_duration_)) {
                throw std::invalid_argument("acc_duration must be in (0, traj_duration/2]");
            }
            if (trajectory_len_ <= 0) {
                throw std::invalid_argument("trajectory_len must be positive");
            }

            t_ = 0;
            joint_state_available_ = false; 

            // retrieve robot_description param
            auto parameters_client = std::make_shared<rclcpp::SyncParametersClient>(node_handle_, "robot_state_publisher");
            while (!parameters_client->wait_for_service(1s)) {
                if (!rclcpp::ok()) {
                    throw std::runtime_error("interrupted while waiting for robot_state_publisher");
                }
                RCLCPP_INFO(this->get_logger(), "service not available, waiting again...");
            }
            auto parameter = parameters_client->get_parameters({"robot_description"});

            // create KDLrobot structure
            KDL::Tree robot_tree;
            if (!kdl_parser::treeFromString(parameter[0].value_to_string(), robot_tree)){
                throw std::runtime_error("robot_description is not a valid URDF");
            }
            // the chain must exist: KDLRobot reads its last segment in the constructor
            KDL::Chain chain;
            if (!robot_tree.getChain(base_link_, tip_link_, chain)){
                throw std::runtime_error("no KDL chain from '" + base_link_ + "' to '" + tip_link_ + "'");
            }
            robot_ = std::make_shared<KDLRobot>(robot_tree, base_link_, tip_link_);  //Chain between named links

            // Create joint array
            unsigned int nj = robot_->getNrJnts();
            if (joint_names_.size() != nj){
                throw std::invalid_argument("joint_names has " + std::to_string(joint_names_.size()) +
                                            " names, the chain has " + std::to_string(nj) + " joints");
            }
            joint_positions_.resize(nj);
            joint_velocities_.resize(nj);
            // joint references of the inverse dynamics: velocity and acceleration start from zero
            joint_positions_cmd_.resize(nj);
            joint_velocities_cmd_.resize(nj);     joint_velocities_cmd_.data.setZero();
            joint_accelerations_cmd_.resize(nj); joint_accelerations_cmd_.data.setZero();

            // Subscriber to jnt states
            jointSubscriber_ = this->create_subscription<sensor_msgs::msg::JointState>(
                "/platform/joint_states", 10, std::bind(&ArmControlNode::joint_state_subscriber, this, std::placeholders::_1));

            // Wait for the joint_state topic (the simulation starts paused): a short sleep, not a busy loop
            while(!joint_state_available_){
                if (!rclcpp::ok()){
                    throw std::runtime_error("interrupted while waiting for the joint states");
                }
                RCLCPP_INFO_ONCE(this->get_logger(), "No data received yet! ...");
                rclcpp::spin_some(node_handle_);
                std::this_thread::sleep_for(10ms);
            }

            // KDL model at the measured configuration; the end-effector is the tip of the chain (arm_grasp_point)
            robot_->addEE(KDL::Frame::Identity());
            robot_->update(joint_positions_.data, joint_velocities_.data);
            controller_ = std::make_shared<KDLController>(*robot_);

            // new goals, position and orientation of the grasp point, while the node is running
            goalSubscriber_ = this->create_subscription<geometry_msgs::msg::Pose>(
                "/arm/goal_pose", 10, std::bind(&ArmControlNode::goal_subscriber, this, std::placeholders::_1));

            // the same goals as an action: feedback during the motion, result at the end, cancel
            moveArmServer_ = rclcpp_action::create_server<MoveArm>(this, "/arm/move_arm",
                std::bind(&ArmControlNode::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
                std::bind(&ArmControlNode::handle_cancel, this, std::placeholders::_1),
                std::bind(&ArmControlNode::handle_accepted, this, std::placeholders::_1));

            // state of the gripper, to add or remove the payload in the dynamic model
            gripperSubscriber_ = this->create_subscription<std_msgs::msg::String>(
                "/arm/gripper/state", 10, std::bind(&ArmControlNode::gripper_subscriber, this, std::placeholders::_1));

            // effort commands to the arm controller (the only command interface of the arm), one control step for
            // every joint state message
            cmdPublisher_ = this->create_publisher<FloatArray>("/arm_effort_controller/commands", 10);

            // no motion at start: the trajectory is over, the arm holds the measured configuration until a goal arrives
            t_ = traj_duration_;
            joint_positions_cmd_ = joint_positions_;
            publish_command(compute_torques());
            RCLCPP_INFO(get_logger(), "Holding the home pose, waiting for goals on /arm/move_arm");
        }

    private:

        // torques of the joint-space inverse dynamics that track the joint references
        Eigen::VectorXd compute_torques(){
            return controller_->idCntr(joint_positions_cmd_, joint_velocities_cmd_,
                                       joint_accelerations_cmd_, Kp_joint_, Kd_joint_);
        }

        void publish_command(const Eigen::VectorXd& tau){
            std_msgs::msg::Float64MultiArray cmd_msg;
            cmd_msg.data = toStdVector(tau);
            cmdPublisher_->publish(cmd_msg);
        }

        // One control step: reference of the straight line, CLIK, joint references, inverse dynamics
        void cmd_publisher(){

            // control period measured from the joint state stamps (joint_state_subscriber)
            const double dt = dt_;
            elapsed_ += dt;

            // update the model with the latest measurement before computing the command
            robot_->update(joint_positions_.data, joint_velocities_.data);

            // hold the initial configuration while the robot settles on the ground
            if (elapsed_ <= start_delay_){
                publish_command(compute_torques());
                return;
            }
            t_ += dt;

            // motion canceled by the action client: end the trajectory here, the arm holds the last reference
            if (goal_handle_ && goal_handle_->is_canceling()){
                t_ = traj_duration_;
                moving_ = false;
                end_motion(true);
                RCLCPP_INFO(get_logger(), "Motion canceled");
            }

            if (t_ < traj_duration_){

                // first step of a motion: reset the error statistics
                if (!moving_){
                    moving_ = true;
                    err_sum_ = 0.0; err_max_ = 0.0;
                    o_err_sum_ = 0.0; o_err_max_ = 0.0;
                    err_steps_ = 0;
                    RCLCPP_INFO(get_logger(), "Motion started (%.1f s)", traj_duration_);
                }

                // time law s(t), shared by the position on the line and the rotation about the fixed axis
                double s, s_dot, s_ddot;
                if (s_type_ == "trapezoidal") planner_.trapezoidal_vel(t_, acc_duration_, s, s_dot, s_ddot);
                else planner_.cubic_polynomial(t_, s, s_dot, s_ddot);
                const trajectory_point p = planner_.compute_linear_trajectory(s, s_dot, s_ddot);
                const KDL::Rotation R_d = R_init_*KDL::Rotation::Rot(rot_axis_, s*rot_angle_);
                const Eigen::Vector3d omega_d = s_dot*rot_angle_*toEigen(R_init_*rot_axis_);

                // errors of the grasp point
                const KDL::Frame cartpos = robot_->getEEFrame();
                const Eigen::Vector3d error = computeLinearError(p.pos, Eigen::Vector3d(cartpos.p.data));
                const Eigen::Vector3d o_error = computeOrientationError(toEigen(R_d), toEigen(cartpos.M));

                // error statistics of the motion, printed at the end
                err_sum_ += error.norm();      err_max_ = std::max(err_max_, error.norm());
                o_err_sum_ += o_error.norm();  o_err_max_ = std::max(o_err_max_, o_error.norm());
                err_last_ = error.norm();      o_err_last_ = o_error.norm();
                err_steps_++;

                // action feedback every 50 control steps (about 7 Hz with joint states at 333 Hz)
                if (goal_handle_ && err_steps_ % 50 == 0){
                    auto feedback = std::make_shared<MoveArm::Feedback>();
                    feedback->elapsed = t_;
                    feedback->position_error = err_last_;
                    goal_handle_->publish_feedback(feedback);
                }

                // CLIK: joint velocities from the desired twist with the error feedback
                Vector6d cartvel; cartvel << p.vel + Kp_*error, omega_d + Ko_*o_error;
                const Eigen::VectorXd dq_new = pseudoinverse(robot_->getEEJacobian().data)*cartvel;

                // joint references: integrate the velocity, differentiate for the acceleration
                joint_accelerations_cmd_.data = (dq_new - joint_velocities_cmd_.data)/dt;
                joint_velocities_cmd_.data = dq_new;
                joint_positions_cmd_.data += joint_velocities_cmd_.data*dt;
            }
            else{
                // first step after a motion: print the error statistics once
                if (moving_){
                    moving_ = false;
                    RCLCPP_INFO(get_logger(),
                        "Motion completed. Position error [mm]: mean %.3f, max %.3f, final %.3f. "
                        "Orientation error [mrad]: mean %.3f, max %.3f, final %.3f",
                        1000*err_sum_/err_steps_, 1000*err_max_, 1000*err_last_,
                        1000*o_err_sum_/err_steps_, 1000*o_err_max_, 1000*o_err_last_);
                    end_motion(false);
                }
                // hold the last reference, at rest
                joint_velocities_cmd_.data.setZero();
                joint_accelerations_cmd_.data.setZero();
            }

            publish_command(compute_torques());
        }


        // reason why a goal cannot be executed now, empty if it can (goals from the topic and from the action)
        std::string check_goal(const geometry_msgs::msg::Pose& pose){
            if (t_ < traj_duration_) return "the arm is still moving";
            Eigen::Vector3d end_position(pose.position.x, pose.position.y, pose.position.z);
            if (end_position.norm() > max_reach_){
                return std::to_string(end_position.norm()) + " m from the arm base, beyond max_reach";
            }
            return "";
        }

        // straight line from the current pose of the grasp point to the goal pose
        void start_motion(const geometry_msgs::msg::Pose& pose){
            Eigen::Vector3d end_position(pose.position.x, pose.position.y, pose.position.z);
            // the new motion starts from the current pose of the grasp point
            KDL::Frame cartpos = robot_->getEEFrame();
            Eigen::Vector3d init_position(cartpos.p.data);
            // rotation from the current to the goal orientation, as axis (in the current frame) and angle
            R_init_ = cartpos.M;
            KDL::Rotation R_end = KDL::Rotation::Quaternion(pose.orientation.x, pose.orientation.y,
                                                            pose.orientation.z, pose.orientation.w);
            rot_angle_ = (R_init_.Inverse()*R_end).GetRotAngle(rot_axis_);

            planner_ = KDLPlanner(traj_duration_, acc_duration_, init_position, end_position);
            t_ = 0;
            RCLCPP_INFO(get_logger(), "New goal: [%f, %f, %f], rotation of %.1f deg",
                        end_position[0], end_position[1], end_position[2], rot_angle_*180.0/M_PI);
        }

        void goal_subscriber(const geometry_msgs::msg::Pose& msg){
            std::string reason = check_goal(msg);
            if (!reason.empty()){
                RCLCPP_WARN(get_logger(), "Goal rejected: %s", reason.c_str()); return;
            }
            start_motion(msg);
        }

        // action server (tutorial "Writing an action server and client (C++)"): same checks as the topic
        rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID & uuid,
                                                std::shared_ptr<const MoveArm::Goal> goal){
            (void)uuid;
            std::string reason = check_goal(goal->pose);
            if (!reason.empty()){
                RCLCPP_WARN(get_logger(), "Action goal rejected: %s", reason.c_str());
                return rclcpp_action::GoalResponse::REJECT;
            }
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        }

        rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleMoveArm> goal_handle){
            (void)goal_handle;
            RCLCPP_INFO(get_logger(), "Cancel request received");
            return rclcpp_action::CancelResponse::ACCEPT;
        }

        // no execute thread as in the tutorial: the control loop (cmd_publisher) runs the motion,
        // publishes the feedback and ends the goal
        void handle_accepted(const std::shared_ptr<GoalHandleMoveArm> goal_handle){
            goal_handle_ = goal_handle;
            start_motion(goal_handle->get_goal()->pose);
        }

        // ends the action goal being executed, if any, with the final error of the motion
        void end_motion(bool canceled){
            if (!goal_handle_) return;
            auto result = std::make_shared<MoveArm::Result>();
            result->success = !canceled;
            result->message = canceled ? "Motion canceled" : "Motion completed";
            result->final_error = err_last_;
            if (canceled) goal_handle_->canceled(result);
            else goal_handle_->succeed(result);
            goal_handle_.reset();
        }
        
        void gripper_subscriber(const std_msgs::msg::String& msg){
            if (msg.data == "attached"){
                KDL::RigidBodyInertia payload(payload_mass_,
                    KDL::Vector(payload_com_[0], payload_com_[1], payload_com_[2]),
                    KDL::RotationalInertia(payload_inertia_[0], payload_inertia_[1], payload_inertia_[2], 0, 0, 0));
                robot_->setPayload(payload);
                RCLCPP_INFO(get_logger(), "Object attached: payload of %.2f kg added to the model", payload_mass_);
            }
            else if (msg.data == "detached"){
                robot_->setPayload(KDL::RigidBodyInertia::Zero());
                RCLCPP_INFO(get_logger(), "Object detached: payload removed from the model");
            }
        }



        void joint_state_subscriber(const sensor_msgs::msg::JointState& sensor_msg){

            std::vector<size_t> index(joint_names_.size());
            for (unsigned int i = 0; i < joint_names_.size(); i++){
                auto it = std::find(sensor_msg.name.begin(), sensor_msg.name.end(), joint_names_[i]);
                if (it == sensor_msg.name.end()) return;
                index[i] = std::distance(sensor_msg.name.begin(), it);
                if (index[i] >= sensor_msg.position.size() || index[i] >= sensor_msg.velocity.size()){
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Joint state without position or velocity");
                    return;
                }
            }
            for (unsigned int i = 0; i < joint_names_.size(); i++){
                joint_positions_.data[i] = sensor_msg.position[index[i]];
                joint_velocities_.data[i] = sensor_msg.velocity[index[i]];
            }
            // control period from the stamps of the joint states (simulation time): a late or lost message
            // does not stretch the trajectory. Nominal period if the stamp is missing
            const double nominal_dt = traj_duration_ / trajectory_len_;
            const rclcpp::Time stamp(sensor_msg.header.stamp);
            dt_ = nominal_dt;
            if (has_stamp_ && stamp.nanoseconds() > 0){
                const double d = (stamp - last_stamp_).seconds();
                if (d <= 0.0) return;                    // same or older measurement: no new control step
                dt_ = std::min(d, 5.0*nominal_dt);       // a long gap (pause) must not make the reference jump
            }
            last_stamp_ = stamp;
            has_stamp_ = true;
            joint_state_available_ = true;

            // one control step for every new measurement, once the publisher exists
            if (cmdPublisher_) cmd_publisher();
        }

        rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr jointSubscriber_;
        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr goalSubscriber_;
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr gripperSubscriber_;
        rclcpp::Publisher<FloatArray>::SharedPtr cmdPublisher_;
        rclcpp::Node::SharedPtr node_handle_;
        rclcpp_action::Server<MoveArm>::SharedPtr moveArmServer_;
        std::shared_ptr<GoalHandleMoveArm> goal_handle_;   // action goal being executed, null if none

        KDL::JntArray joint_positions_;
        KDL::JntArray joint_velocities_;

        KDL::JntArray joint_positions_cmd_;
        KDL::JntArray joint_velocities_cmd_;
        KDL::JntArray joint_accelerations_cmd_;                  

        std::shared_ptr<KDLRobot> robot_;
        KDLPlanner planner_;

        bool joint_state_available_;
        double t_;
        double dt_ = 0.0;              // s, time since the previous joint state (control period)
        double elapsed_ = 0.0;         // s, time since the first control step, for start_delay
        bool has_stamp_ = false;
        rclcpp::Time last_stamp_;      // stamp of the previous joint state

        std::string s_type_;


        double traj_duration_;
        double acc_duration_;
        int    trajectory_len_;
        double Kp_;
        
        
        std::string base_link_, tip_link_;
        std::vector<std::string> joint_names_;
        double Kp_joint_, Kd_joint_;
        double start_delay_;            
        double Ko_, max_reach_;
        KDL::Rotation R_init_;     // orientation at the start of the motion
        KDL::Vector rot_axis_;     // rotation axis from R_init_ to the goal, in the R_init_ frame
        double rot_angle_;         // rotation angle from R_init_ to the goal                  
        
        // error statistics of the current motion
        bool moving_ = false;
        int err_steps_ = 0;
        double err_sum_ = 0.0, err_max_ = 0.0, err_last_ = 0.0;
        double o_err_sum_ = 0.0, o_err_max_ = 0.0, o_err_last_ = 0.0;
        std::shared_ptr<KDLController> controller_;              

        double payload_mass_;
        std::vector<double> payload_com_, payload_inertia_;
};

 
int main( int argc, char** argv )
{
    rclcpp::init(argc, argv);
    int code = 0;
    try {
        rclcpp::spin(std::make_shared<ArmControlNode>());
    } catch (const std::exception & e) {
        // configuration errors of the constructor: the node stops with the reason
        RCLCPP_FATAL(rclcpp::get_logger("ros2_kdl_node"), "%s", e.what());
        code = 1;
    }
    rclcpp::shutdown();
    return code;
}