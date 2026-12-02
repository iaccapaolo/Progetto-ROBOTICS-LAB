// Copyright  (C)  2007  Francois Cauwe <francois at cauwe dot org>
 
// This library is free software; you can redistribute it and/or
// modify it under the terms of the GNU Lesser General Public
// License as published by the Free Software Foundation; either
// version 2.1 of the License, or (at your option) any later version.
 
#include <stdio.h>
#include <iostream>
#include <chrono>
#include <cstdlib>
#include <memory>
#include <algorithm>

#include "std_msgs/msg/float64_multi_array.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "std_msgs/msg/string.hpp"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/wait_for_message.hpp"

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


class Iiwa_pub_sub : public rclcpp::Node
{
    public:
        Iiwa_pub_sub()
        : Node("ros2_kdl_node"), 
        node_handle_(std::shared_ptr<Iiwa_pub_sub>(this))
        {
            // declare cmd_interface parameter (position, velocity)
            declare_parameter("cmd_interface", "position"); // default to "position"
            get_parameter("cmd_interface", cmd_interface_);
            // held object: mass, centre of mass and inertia about it, in the grasp point frame
            declare_parameter("payload_mass", 0.0);
            get_parameter("payload_mass", payload_mass_);
            declare_parameter("payload_com", std::vector<double>{0.0, 0.0, 0.0});
            get_parameter("payload_com", payload_com_);
            declare_parameter("payload_inertia", std::vector<double>{0.0, 0.0, 0.0});
            get_parameter("payload_inertia", payload_inertia_);
            
            RCLCPP_INFO(get_logger(),"Current cmd interface is: '%s'", cmd_interface_.c_str());

            if (!(cmd_interface_ == "position" || cmd_interface_ == "velocity" || cmd_interface_ == "effort" ))
            {
                RCLCPP_ERROR(get_logger(),"Selected cmd interface is not valid! Use 'position', 'velocity' or 'effort' instead..."); return;
            }

            // declare traj_type parameter (linear, circular)
            declare_parameter("traj_type", "linear");
            get_parameter("traj_type", traj_type_);
            RCLCPP_INFO(get_logger(),"Current trajectory type is: '%s'", traj_type_.c_str());
            if (!(traj_type_ == "linear" || traj_type_ == "circular"))
            {
                RCLCPP_INFO(get_logger(),"Selected traj type is not valid!"); return;
            }

            // declare s_type parameter (trapezoidal, cubic)
            declare_parameter("s_type", "trapezoidal");
            get_parameter("s_type", s_type_);
            RCLCPP_INFO(get_logger(),"Current s type is: '%s'", s_type_.c_str());
            if (!(s_type_ == "trapezoidal" || s_type_ == "cubic"))
            {
                RCLCPP_INFO(get_logger(),"Selected s type is not valid!"); return;
            }

            declare_parameter("traj_duration", 1.5);
            get_parameter("traj_duration", traj_duration_);

            declare_parameter("acc_duration", 0.5);
            get_parameter("acc_duration", acc_duration_);

            declare_parameter("total_time", 1.5);
            get_parameter("total_time", total_time_);

            declare_parameter("trajectory_len", 150);
            get_parameter("trajectory_len", trajectory_len_);

            declare_parameter("Kp", 5.0);
            get_parameter("Kp", Kp_);

            declare_parameter("end_position_x", 0.0);
            get_parameter("end_position_x", end_position_x_);

            declare_parameter("end_position_y", 0.0);
            get_parameter("end_position_y", end_position_y_);

            declare_parameter("end_position_z", 0.0);
            get_parameter("end_position_z", end_position_z_);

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

            // first motion to end_position at start (course behaviour); false: hold the home pose until a goal arrives
            declare_parameter("initial_motion", true);
            get_parameter("initial_motion", initial_motion_);

            // Orientation parameters
            declare_parameter("Ko", 10.0);
            get_parameter("Ko", Ko_);
            declare_parameter("max_reach", 0.80);
            get_parameter("max_reach", max_reach_);



            iteration_ = 0; t_ = 0;
            joint_state_available_ = false; 

            // retrieve robot_description param
            auto parameters_client = std::make_shared<rclcpp::SyncParametersClient>(node_handle_, "robot_state_publisher");
            while (!parameters_client->wait_for_service(1s)) {
                if (!rclcpp::ok()) {
                    RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for the service. Exiting.");
                    rclcpp::shutdown();
                }
                RCLCPP_INFO(this->get_logger(), "service not available, waiting again...");
            }
            auto parameter = parameters_client->get_parameters({"robot_description"});

            // create KDLrobot structure
            KDL::Tree robot_tree;
            if (!kdl_parser::treeFromString(parameter[0].value_to_string(), robot_tree)){
                std::cout << "Failed to retrieve robot_description param!";
            }
            robot_ = std::make_shared<KDLRobot>(robot_tree, base_link_, tip_link_);  //Chain between named links
            
            // Create joint array
            unsigned int nj = robot_->getNrJnts();
            KDL::JntArray q_min(nj), q_max(nj);
            // UR5e joint limits (ur_description/config/ur5e/joint_limits.yaml)
            q_min.data << -2*M_PI,-2*M_PI,-M_PI,-2*M_PI,-2*M_PI,-2*M_PI;
            q_max.data <<  2*M_PI, 2*M_PI, M_PI, 2*M_PI, 2*M_PI, 2*M_PI;
            robot_->setJntLimits(q_min,q_max);            
            joint_positions_.resize(nj); 
            joint_velocities_.resize(nj); 
            joint_positions_cmd_.resize(nj); 
            joint_velocities_cmd_.resize(nj); 
            joint_efforts_cmd_.resize(nj); joint_efforts_cmd_.data.setZero();
            // joint velocity and acceleration references start from zero
            desired_commands_.resize(nj, 0.0);
            joint_velocities_cmd_.data.setZero();
            joint_accelerations_cmd_.resize(nj); joint_accelerations_cmd_.data.setZero();

            // Subscriber to jnt states
            jointSubscriber_ = this->create_subscription<sensor_msgs::msg::JointState>(
                "/platform/joint_states", 10, std::bind(&Iiwa_pub_sub::joint_state_subscriber, this, std::placeholders::_1));

            // Wait for the joint_state topic
            while(!joint_state_available_){
                RCLCPP_INFO_ONCE(this->get_logger(), "No data received yet! ...");  // THE simulation starts paused
                rclcpp::spin_some(node_handle_);
            }

            // Update KDLrobot object
            robot_->update(toStdVector(joint_positions_.data),toStdVector(joint_velocities_.data));
            KDL::Frame f_T_ee = KDL::Frame::Identity();
            robot_->addEE(f_T_ee);
            robot_->update(toStdVector(joint_positions_.data),toStdVector(joint_velocities_.data));

            // Compute EE frame
            init_cart_pose_ = robot_->getEEFrame();
            std::cout << "The initial EE pose is: " << std::endl;  
            std::cout << init_cart_pose_ <<std::endl;

            // first motion: the orientation is kept (rotation of zero angle)
            R_init_ = init_cart_pose_.M;
            rot_axis_ = KDL::Vector(0, 0, 1);
            rot_angle_ = 0.0;

            // Compute IK
            KDL::JntArray q(nj);
            robot_->getInverseKinematics(init_cart_pose_, q);
            std::cout << "The inverse kinematics returned: " <<std::endl; 
            std::cout << q.data <<std::endl;

            // Initialize controller
            controller_ = std::make_shared<KDLController>(*robot_);  // member, used at every step

           
            // the line starts from the current flange position (no offset)
            Eigen::Vector3d init_position(Eigen::Vector3d(init_cart_pose_.p.data));

            // new goals, position and orientation of the grasp point, while the node is running
            goalSubscriber_ = this->create_subscription<geometry_msgs::msg::Pose>(
                "/arm/goal_pose", 10, std::bind(&Iiwa_pub_sub::goal_subscriber, this, std::placeholders::_1));

            // the same goals as an action: feedback during the motion, result at the end, cancel
            moveArmServer_ = rclcpp_action::create_server<MoveArm>(this, "/arm/move_arm",
                std::bind(&Iiwa_pub_sub::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
                std::bind(&Iiwa_pub_sub::handle_cancel, this, std::placeholders::_1),
                std::bind(&Iiwa_pub_sub::handle_accepted, this, std::placeholders::_1));
                
            // state of the gripper, to add or remove the payload in the dynamic model
            gripperSubscriber_ = this->create_subscription<std_msgs::msg::String>(
                "/arm/gripper/state", 10, std::bind(&Iiwa_pub_sub::gripper_subscriber, this, std::placeholders::_1));
                
            
            // EE's trajectory end position (from parameters)
            Eigen::Vector3d end_position; 
            end_position << end_position_x_, end_position_y_, end_position_z_;
            RCLCPP_INFO(get_logger(), "Trajectory End Position set to: [%f, %f, %f]", end_position[0], end_position[1], end_position[2]);


            // Plan trajectory
            double traj_radius = 0.15; 

            // Retrieve the first trajectory point
            if(traj_type_ == "linear"){
                // currently using trapezoidal velocity profile
                planner_ = KDLPlanner(traj_duration_, acc_duration_, init_position, end_position); 
                if(s_type_ == "trapezoidal")
                {
                    p_ = planner_.linear_traj_trapezoidal(t_);
                }else if(s_type_ == "cubic")
                {
                    p_ = planner_.linear_traj_cubic(t_);
                }
            } 
            else if(traj_type_ == "circular")
            {
                planner_ = KDLPlanner(traj_duration_, init_position, traj_radius, acc_duration_);
                if(s_type_ == "trapezoidal")
                {
                    p_ = planner_.circular_traj_trapezoidal(t_);
                }else if(s_type_ == "cubic")
                {
                    p_ = planner_.circular_traj_cubic(t_);
                }
            }

            // no first motion: the trajectory is already over, so the arm holds the spawn pose until a goal arrives
            if (!initial_motion_){
                t_ = traj_duration_;
                RCLCPP_INFO(get_logger(), "No initial motion: holding the home pose, waiting for goals on /arm/goal_pose");
            }

            // // Retrieve the first trajectory point
            // trajectory_point p = planner_.compute_trajectory(t);

            // compute errors
            // Eigen::Vector3d error = computeLinearError(p_.pos, Eigen::Vector3d(init_cart_pose_.p.data));
            //std::cout << "The initial error is : " << error << std::endl;
            
            if(cmd_interface_ == "position"){
                // Create cmd publisher
                cmdPublisher_ = this->create_publisher<FloatArray>("/iiwa_arm_controller/commands", 10);
                timer_ = this->create_wall_timer(std::chrono::milliseconds(100), 
                                            std::bind(&Iiwa_pub_sub::cmd_publisher, this));
            
                // Send joint position commands
                for (long int i = 0; i < joint_positions_.data.size(); ++i) {
                    desired_commands_[i] = joint_positions_(i);
                }
            }
            else if(cmd_interface_ == "velocity"){
                // Create cmd publisher
                cmdPublisher_ = this->create_publisher<FloatArray>("/velocity_controller/commands", 10);
                timer_ = this->create_wall_timer(std::chrono::milliseconds(100), 
                                            std::bind(&Iiwa_pub_sub::cmd_publisher, this));
            
                // Set joint velocity commands
                for (long int i = 0; i < joint_velocities_.data.size(); ++i) {
                    desired_commands_[i] = joint_velocities_(i);
                }
            }
            else if(cmd_interface_ == "effort"){
                // Create cmd publisher
                //  arm controller topic; no timer, one step for every joint state message
                cmdPublisher_ = this->create_publisher<FloatArray>("/arm_effort_controller/commands", 10);

                // the joint reference starts from the measured configuration
                joint_positions_cmd_ = joint_positions_;

                // first command: hold the current configuration
                joint_efforts_cmd_.data = controller_->idCntr(joint_positions_cmd_, joint_velocities_cmd_,
                                                              joint_accelerations_cmd_, Kp_joint_, Kd_joint_);
                for (long int i = 0; i < joint_efforts_cmd_.data.size(); ++i) {
                    desired_commands_[i] = joint_efforts_cmd_(i);
                }
            } 

            // Create msg and publish
            std_msgs::msg::Float64MultiArray cmd_msg;
            cmd_msg.data = desired_commands_;
            cmdPublisher_->publish(cmd_msg);

            RCLCPP_INFO(this->get_logger(), "Starting trajectory execution ...");
        }

    private:

        void cmd_publisher(){

            iteration_ = iteration_ + 1;

            // define trajectory from parameters
            int loop_rate = trajectory_len_ / traj_duration_;
            double dt = 1.0 / loop_rate;

            // update the model with the latest measurement before computing the command
            robot_->update(toStdVector(joint_positions_.data),toStdVector(joint_velocities_.data));

            // hold the initial configuration while the robot settles on the ground
            if (iteration_*dt <= start_delay_){
                joint_efforts_cmd_.data = controller_->idCntr(joint_positions_cmd_, joint_velocities_cmd_,
                                                              joint_accelerations_cmd_, Kp_joint_, Kd_joint_);
                std_msgs::msg::Float64MultiArray cmd_msg;
                cmd_msg.data = toStdVector(joint_efforts_cmd_.data);
                cmdPublisher_->publish(cmd_msg);
                return;
            }
            t_+=dt;

            // motion canceled by the action client: end the trajectory here, the arm holds the last reference
            if (goal_handle_ && goal_handle_->is_canceling()){
                t_ = traj_duration_;
                moving_ = false;
                auto result = std::make_shared<MoveArm::Result>();
                result->success = false;
                result->message = "Motion canceled";
                result->final_error = err_last_;
                goal_handle_->canceled(result);
                goal_handle_.reset();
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
                // Set endpoint twist
                // double t = iteration_;
                // joint_velocities_.data[2] = 2 * 0.3 * cos(2 * M_PI * t / trajectory_len);
                // joint_velocities_.data[3] = -0.3 * sin(2 * M_PI * t / trajectory_len);

                // Integrate joint velocities
                // joint_positions_.data += joint_velocities_.data * dt;

                // Retrieve the trajectory point based on the trajectory type
                if(traj_type_ == "linear"){
                    if(s_type_ == "trapezoidal")
                    {
                        p_ = planner_.linear_traj_trapezoidal(t_);
                    }else if(s_type_ == "cubic")
                    {
                        p_ = planner_.linear_traj_cubic(t_);
                    }
                } 
                else if(traj_type_ == "circular")
                {
                    if(s_type_ == "trapezoidal")
                    {
                        p_ = planner_.circular_traj_trapezoidal(t_);
                    }else if(s_type_ == "cubic")
                    {
                        p_ = planner_.circular_traj_cubic(t_);
                    }
                }

                // Desired orientation: rotation about a fixed axis, with the same s(t) as the position
                double s, s_dot, s_ddot;
                if(s_type_ == "trapezoidal") planner_.trapezoidal_vel(t_, acc_duration_, s, s_dot, s_ddot);
                else planner_.cubic_polynomial(t_, s, s_dot, s_ddot);
                KDL::Rotation R_d = R_init_*KDL::Rotation::Rot(rot_axis_, s*rot_angle_);
                Eigen::Vector3d omega_d = s_dot*rot_angle_*toEigen(R_init_*rot_axis_);

                // Compute EE frame
                KDL::Frame cartpos = robot_->getEEFrame();           

                // Compute desired Frame
                KDL::Frame desFrame; desFrame.M = R_d; desFrame.p = toKDL(p_.pos); 

                // compute errors
                Eigen::Vector3d error = computeLinearError(p_.pos, Eigen::Vector3d(cartpos.p.data));
                Eigen::Vector3d o_error = computeOrientationError(toEigen(R_d), toEigen(cartpos.M));
                
                // error statistics of the motion, printed at the end
                err_sum_ += error.norm();      err_max_ = std::max(err_max_, error.norm());
                o_err_sum_ += o_error.norm();  o_err_max_ = std::max(o_err_max_, o_error.norm());
                err_last_ = error.norm();      o_err_last_ = o_error.norm();
                err_steps_++;

                // action feedback every 50 control steps (10 Hz with joint states at 500 Hz)
                if (goal_handle_ && err_steps_ % 50 == 0){
                    auto feedback = std::make_shared<MoveArm::Feedback>();
                    feedback->elapsed = t_;
                    feedback->position_error = err_last_;
                    goal_handle_->publish_feedback(feedback);
                }

                if(cmd_interface_ == "position"){
                    // Next Frame
                    KDL::Frame nextFrame; nextFrame.M = cartpos.M; nextFrame.p = cartpos.p + (toKDL(p_.vel) + toKDL(Kp_*error))*dt; 

                    // Compute IK
                    joint_positions_cmd_ = joint_positions_;
                    robot_->getInverseKinematics(nextFrame, joint_positions_cmd_);
                }
                else if(cmd_interface_ == "velocity"){
                    // Compute differential IK
                    Vector6d cartvel; cartvel << p_.vel + Kp_*error, o_error;

                    joint_velocities_cmd_.data = pseudoinverse(robot_->getEEJacobian().data)*cartvel;
                }
                else if(cmd_interface_ == "effort"){
                    //same differential IK as the velocity mode, then inverse dynamics
                    Vector6d cartvel; cartvel << p_.vel + Kp_*error, omega_d + Ko_*o_error;
                    Eigen::VectorXd dq_new = pseudoinverse(robot_->getEEJacobian().data)*cartvel;

                    // joint references: integrate the velocity, differentiate for the acceleration
                    joint_accelerations_cmd_.data = (dq_new - joint_velocities_cmd_.data)/dt;
                    joint_velocities_cmd_.data = dq_new;
                    joint_positions_cmd_.data += joint_velocities_cmd_.data*dt;

                    joint_efforts_cmd_.data = controller_->idCntr(joint_positions_cmd_, joint_velocities_cmd_,
                                                                  joint_accelerations_cmd_, Kp_joint_, Kd_joint_);
                }

                // Update KDLrobot structure
                robot_->update(toStdVector(joint_positions_.data),toStdVector(joint_velocities_.data));

                if(cmd_interface_ == "position"){
                    // Set joint position commands
                    for (long int i = 0; i < joint_positions_.data.size(); ++i) {
                        desired_commands_[i] = joint_positions_cmd_(i);
                    }
                }
                else if(cmd_interface_ == "velocity"){
                    // Set joint velocity commands
                    for (long int i = 0; i < joint_velocities_.data.size(); ++i) {
                        desired_commands_[i] = joint_velocities_cmd_(i);
                    }
                }
                else if(cmd_interface_ == "effort"){
                    // Set joint effort commands
                    for (long int i = 0; i < joint_efforts_cmd_.data.size(); ++i) {
                        desired_commands_[i] = joint_efforts_cmd_(i);
                    }
                } 

                // Create msg and publish
                std_msgs::msg::Float64MultiArray cmd_msg;
                cmd_msg.data = desired_commands_;
                cmdPublisher_->publish(cmd_msg);

                // std::cout << "/////////////////////////////////////////////////" <<std::endl <<std::endl;
                // std::cout << "EE pose is: " << robot_->getEEFrame() <<std::endl;  
                // std::cout << "Jacobian: " << robot_->getEEJacobian().data <<std::endl;
                // std::cout << "joint_positions_: " << joint_positions_.data <<std::endl;
                // std::cout << "joint_velocities_: " << joint_velocities_.data <<std::endl;
                // std::cout << "iteration_: " << iteration_ <<std::endl <<std::endl;
                // std::cout << "/////////////////////////////////////////////////" <<std::endl <<std::endl;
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
                    if (goal_handle_){
                        auto result = std::make_shared<MoveArm::Result>();
                        result->success = true;
                        result->message = "Motion completed";
                        result->final_error = err_last_;
                        goal_handle_->succeed(result);
                        goal_handle_.reset();
                    }
                }
                
                // Send joint velocity commands
                if(cmd_interface_ == "position"){
                    // Set joint position commands
                    for (long int i = 0; i < joint_positions_.data.size(); ++i) {
                        desired_commands_[i] = joint_positions_cmd_(i);
                    }
                }
                else if(cmd_interface_ == "velocity"){
                    // Set joint velocity commands
                    for (long int i = 0; i < joint_velocities_.data.size(); ++i) {
                        desired_commands_[i] = 0.0;
                    }
                }
                else if(cmd_interface_ == "effort"){
                    //hold the last reference, at rest, torques recomputed at every step
                    joint_velocities_cmd_.data.setZero();
                    joint_accelerations_cmd_.data.setZero();
                    joint_efforts_cmd_.data = controller_->idCntr(joint_positions_cmd_, joint_velocities_cmd_,
                                                                  joint_accelerations_cmd_, Kp_joint_, Kd_joint_);
                    for (long int i = 0; i < joint_efforts_cmd_.data.size(); ++i) {
                        desired_commands_[i] = joint_efforts_cmd_(i);
                    }
                }
                
                // Create msg and publish
                std_msgs::msg::Float64MultiArray cmd_msg;
                cmd_msg.data = desired_commands_;
                cmdPublisher_->publish(cmd_msg);
            }
        }


        // reason why a goal cannot be executed now, empty if it can (goals from the topic and from the action)
        std::string check_goal(const geometry_msgs::msg::Pose& pose){
            if (traj_type_ != "linear") return "only with traj_type linear";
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

            // for (size_t i = 0; i < sensor_msg.effort.size(); ++i) {
            //     RCLCPP_INFO(this->get_logger(), "Positions %zu: %f", i, sensor_msg.position[i]);                
            // }
            // std::cout<<"\n";
            // for (size_t i = 0; i < sensor_msg.effort.size(); ++i) {
            //     RCLCPP_INFO(this->get_logger(), "Velocities %zu: %f", i, sensor_msg.velocity[i]);
            // }
            // std::cout<<"\n";
            // for (size_t i = 0; i < sensor_msg.effort.size(); ++i) {
            //     RCLCPP_INFO(this->get_logger(), "Efforts %zu: %f", i, sensor_msg.effort[i]);
            // }

            //pick the arm joints by name
            for (unsigned int i = 0; i < joint_names_.size(); i++){
                auto it = std::find(sensor_msg.name.begin(), sensor_msg.name.end(), joint_names_[i]);
                if (it == sensor_msg.name.end()) return;
                size_t k = std::distance(sensor_msg.name.begin(), it);
                joint_positions_.data[i] = sensor_msg.position[k];
                joint_velocities_.data[i] = sensor_msg.velocity[k];
            }
            joint_state_available_ = true;

            // one control step for every new measurement, once the publisher exists
            if (cmdPublisher_) cmd_publisher();
        }

        rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr jointSubscriber_;
        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr goalSubscriber_;
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr gripperSubscriber_;
        rclcpp::Publisher<FloatArray>::SharedPtr cmdPublisher_;
        rclcpp::TimerBase::SharedPtr timer_; 
        rclcpp::TimerBase::SharedPtr subTimer_;
        rclcpp::Node::SharedPtr node_handle_;
        rclcpp_action::Server<MoveArm>::SharedPtr moveArmServer_;
        std::shared_ptr<GoalHandleMoveArm> goal_handle_;   // action goal being executed, null if none

        std::vector<double> desired_commands_ = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        KDL::JntArray joint_positions_;
        KDL::JntArray joint_velocities_;

        KDL::JntArray joint_positions_cmd_;
        KDL::JntArray joint_velocities_cmd_;
        KDL::JntArray joint_efforts_cmd_;
        KDL::JntArray joint_accelerations_cmd_;                  

        std::shared_ptr<KDLRobot> robot_;
        KDLPlanner planner_;

        trajectory_point p_;

        int iteration_;
        bool joint_state_available_;
        double t_;
        std::string cmd_interface_;
        std::string traj_type_;
        std::string s_type_;

        KDL::Frame init_cart_pose_;

        double traj_duration_;
        double acc_duration_;
        double total_time_;
        int    trajectory_len_;
        double Kp_;
        double end_position_x_;
        double end_position_y_;
        double end_position_z_;
        
        bool initial_motion_;
        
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
    rclcpp::spin(std::make_shared<Iiwa_pub_sub>());
    rclcpp::shutdown();
    return 1;
}