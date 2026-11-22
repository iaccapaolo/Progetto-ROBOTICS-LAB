// Arm control node: moves the UR5e flange along a straight Cartesian line
// (planner of the course KDL package), converts it into joint references with CLIK,
// and tracks them with the inverse dynamics controller (idCntr).
// Without a goal it holds the home configuration.

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "kdl_parser/kdl_parser.hpp"

#include "kdl_robot.h"
#include "kdl_control.h"
#include "kdl_planner.h"
#include "utils.h"



class ArmControlNode : public rclcpp::Node
{
public:
  ArmControlNode()
  : Node("arm_control_node")
  {
    // Parameters, from config/arm_control.yaml and from the launch file
    std::string robot_description = declare_parameter<std::string>("robot_description", "");
    std::string base_link = declare_parameter<std::string>("base_link", "arm_base_link");
    std::string tip_link = declare_parameter<std::string>("tip_link", "arm_tool0");
    joint_names_ = declare_parameter<std::vector<std::string>>("joint_names", std::vector<std::string>{});
    std::vector<double> q_home = declare_parameter<std::vector<double>>("q_home", std::vector<double>{});
    Kp_ = declare_parameter<double>("Kp", 100.0);
    Kd_ = declare_parameter<double>("Kd", 20.0);

    traj_duration_ = declare_parameter<double>("traj_duration", 4.0);
    acc_duration_ = declare_parameter<double>("acc_duration", 1.0);
    Kclik_ = declare_parameter<double>("Kclik", 10.0);
    max_reach_ = declare_parameter<double>("max_reach", 0.80);


    // KDL model of the arm: chain from the arm base to the flange.
    // robot_ follows the measured joints (dynamics for idCntr),
    // ref_robot_ follows the joint references (kinematics for the CLIK).
    KDL::Tree robot_tree;
    if (!kdl_parser::treeFromString(robot_description, robot_tree)) {
      throw std::runtime_error("Failed to parse robot_description");
    }
    robot_ = std::make_unique<KDLRobot>(robot_tree, base_link, tip_link);
    ref_robot_ = std::make_unique<KDLRobot>(robot_tree, base_link, tip_link);
    nj_ = robot_->getNrJnts();
    if (joint_names_.size() != nj_ || q_home.size() != nj_) {
      throw std::runtime_error("joint_names and q_home must have one value per arm joint");
    }
    robot_->addEE(KDL::Frame::Identity());
    ref_robot_->addEE(KDL::Frame::Identity());
    controller_ = std::make_unique<KDLController>(*robot_);



    // Desired joint state: home configuration, at rest
    qd_ = KDL::JntArray(nj_);
    dqd_ = KDL::JntArray(nj_);
    ddqd_ = KDL::JntArray(nj_);
    for (unsigned int i = 0; i < nj_; i++) {
      qd_(i) = q_home[i];
    }
    q_.resize(nj_);
    dq_.resize(nj_);

    cmd_publisher_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "/arm_effort_controller/commands", 10);
    joint_subscriber_ = create_subscription<sensor_msgs::msg::JointState>(
      "/platform/joint_states", 10,
      std::bind(&ArmControlNode::jointStateCallback, this, std::placeholders::_1));
    goal_subscriber_ = create_subscription<geometry_msgs::msg::Point>(
      "/arm/goal_position", 10,
      std::bind(&ArmControlNode::goalCallback, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "Arm control ready: %u joints, Kp %.1f, Kd %.1f", nj_, Kp_, Kd_);
  }

private:
  // New goal for the flange position, in the arm base frame:
  // plan a straight line from the current reference pose, keeping its orientation
  void goalCallback(const geometry_msgs::msg::Point & msg)
  {
    ref_robot_->update(toStdVector(qd_.data), toStdVector(dqd_.data));
    KDL::Frame start = ref_robot_->getEEFrame();
    Eigen::Vector3d init_position = toEigen(start.p);
    Eigen::Vector3d end_position(msg.x, msg.y, msg.z);

    // A goal out of reach would stretch the arm into a singularity: reject it
    if (end_position.norm() > max_reach_) {
      RCLCPP_WARN(get_logger(), "Goal rejected: %.3f m from the arm base, max %.3f m",
        end_position.norm(), max_reach_);
      return;
    }
    R_goal_ = toEigen(start.M);

    planner_ = KDLPlanner(traj_duration_, acc_duration_, init_position, end_position);
    t_traj_ = 0.0;
    max_error_ = 0.0;
    moving_ = true;
    RCLCPP_INFO(get_logger(), "New goal [%.3f, %.3f, %.3f], from [%.3f, %.3f, %.3f], in %.1f s",
      msg.x, msg.y, msg.z, init_position(0), init_position(1), init_position(2), traj_duration_);
  }

  // One control step for every joint state message (published at the controller manager rate)
  void jointStateCallback(const sensor_msgs::msg::JointState & msg)
  {
    // The message contains wheels and arm joints in any order: pick the arm joints by name
    for (unsigned int i = 0; i < nj_; i++) {
      auto it = std::find(msg.name.begin(), msg.name.end(), joint_names_[i]);
      if (it == msg.name.end()) {
        return;
      }
      size_t k = std::distance(msg.name.begin(), it);
      q_[i] = msg.position[k];
      dq_[i] = msg.velocity[k];
    }
    

    // Time step from the message stamps (simulation time)
    rclcpp::Time stamp(msg.header.stamp);
    double dt = (last_stamp_.nanoseconds() > 0) ? (stamp - last_stamp_).seconds() : 0.0;
    last_stamp_ = stamp;

    robot_->update(q_, dq_);

    if (moving_ && dt > 0.0) {
      // Desired flange position, velocity and acceleration on the line (trapezoidal profile)
      t_traj_ = std::min(t_traj_ + dt, traj_duration_);
      trajectory_point p = planner_.linear_traj_trapezoidal(t_traj_);

      // CLIK on the reference configuration: dqd = pinv(J) (v_d + K e)
      ref_robot_->update(toStdVector(qd_.data), toStdVector(dqd_.data));
      KDL::Frame ref_frame = ref_robot_->getEEFrame();
      Eigen::Vector3d e_p = computeLinearError(p.pos, toEigen(ref_frame.p));
      Eigen::Vector3d e_o = computeOrientationError(R_goal_, toEigen(ref_frame.M));
      Vector6d v;
      v << p.vel + Kclik_ * e_p, Kclik_ * e_o;
      Eigen::VectorXd dqd_new = pseudoinverse(ref_robot_->getEEJacobian().data) * v;

      // Integrate the reference and differentiate it for the acceleration
      ddqd_.data = (dqd_new - dqd_.data) / dt;
      dqd_.data = dqd_new;
      qd_.data += dqd_.data * dt;

      // Tracking error of the real flange with respect to the line
      double error = (p.pos - toEigen(robot_->getEEFrame().p)).norm();
      max_error_ = std::max(max_error_, error);

      // Done: hold the last reference, at rest
      if (t_traj_ >= traj_duration_) {
        dqd_.data.setZero();
        ddqd_.data.setZero();
        moving_ = false;
        RCLCPP_INFO(get_logger(), "Goal reached: final error %.2f mm, max error %.2f mm",
          1000.0 * error, 1000.0 * max_error_);
      }
    }

    // Torques: M (ddqd + Kd de + Kp e) + C + g
    Eigen::VectorXd tau = controller_->idCntr(qd_, dqd_, ddqd_, Kp_, Kd_);

    std_msgs::msg::Float64MultiArray cmd;
    cmd.data.assign(tau.data(), tau.data() + tau.size());
    cmd_publisher_->publish(cmd);
  }

  std::unique_ptr<KDLRobot> robot_;
  std::unique_ptr<KDLRobot> ref_robot_;
  std::unique_ptr<KDLController> controller_;
  KDLPlanner planner_;
  unsigned int nj_;
  std::vector<std::string> joint_names_;
  double Kp_, Kd_, Kclik_;
  double traj_duration_, acc_duration_, max_reach_;

  KDL::JntArray qd_, dqd_, ddqd_;
  std::vector<double> q_, dq_;
  Eigen::Matrix3d R_goal_;
  bool moving_ = false;
  double t_traj_ = 0.0;
  double max_error_ = 0.0;
  
  rclcpp::Time last_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr cmd_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_subscriber_;
  rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr goal_subscriber_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ArmControlNode>());
  rclcpp::shutdown();
  return 0;
}