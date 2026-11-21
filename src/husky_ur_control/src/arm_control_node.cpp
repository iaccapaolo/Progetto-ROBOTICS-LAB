// Arm control node: holds the UR5e in a joint configuration with the
// inverse dynamics controller (idCntr) of the course KDL package.

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "kdl_parser/kdl_parser.hpp"

#include "kdl_robot.h"
#include "kdl_control.h"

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

    // KDL model of the arm: chain from the arm base to the flange
    KDL::Tree robot_tree;
    if (!kdl_parser::treeFromString(robot_description, robot_tree)) {
      throw std::runtime_error("Failed to parse robot_description");
    }
    robot_ = std::make_unique<KDLRobot>(robot_tree, base_link, tip_link);
    nj_ = robot_->getNrJnts();
    if (joint_names_.size() != nj_ || q_home.size() != nj_) {
      throw std::runtime_error("joint_names and q_home must have one value per arm joint");
    }
    robot_->addEE(KDL::Frame::Identity());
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

    RCLCPP_INFO(get_logger(), "Arm control ready: %u joints, Kp %.1f, Kd %.1f", nj_, Kp_, Kd_);
  }

private:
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

    // Update the model and compute the torques: M (ddqd + Kd de + Kp e) + C + g
    robot_->update(q_, dq_);
    Eigen::VectorXd tau = controller_->idCntr(qd_, dqd_, ddqd_, Kp_, Kd_);

    std_msgs::msg::Float64MultiArray cmd;
    cmd.data.assign(tau.data(), tau.data() + tau.size());
    cmd_publisher_->publish(cmd);
  }

  std::unique_ptr<KDLRobot> robot_;
  std::unique_ptr<KDLController> controller_;
  unsigned int nj_;
  std::vector<std::string> joint_names_;
  double Kp_, Kd_;

  KDL::JntArray qd_, dqd_, ddqd_;
  std::vector<double> q_, dq_;

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr cmd_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_subscriber_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ArmControlNode>());
  rclcpp::shutdown();
  return 0;
}