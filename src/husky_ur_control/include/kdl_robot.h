#ifndef KDLROBOT
#define KDLROBOT

#include <iostream>
#include <memory>
#include <string>

#include <kdl/chain.hpp>
#include <kdl/chaindynparam.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/tree.hpp>
#include <kdl/frames.hpp>
#include <kdl/frames_io.hpp>
#include <kdl/solveri.hpp>

#include "utils.h"

// KDL model of a serial chain: kinematics and dynamics at the configuration given to update().
// Only what the controller reads is computed: M, C, g, pose and Jacobian of the end-effector
class KDLRobot
{
public:
    KDLRobot(KDL::Tree &robot_tree, const std::string &base_link, const std::string &tip_link);

    void update(const Eigen::VectorXd &_jnt_values, const Eigen::VectorXd &_jnt_vel);
    unsigned int getNrJnts();
    void addEE(const KDL::Frame &_f_tip);
    void setPayload(const KDL::RigidBodyInertia &_payload);

    // joints
    Eigen::MatrixXd getJsim();
    Eigen::VectorXd getCoriolis();
    Eigen::VectorXd getGravity();
    Eigen::VectorXd getJntValues();
    Eigen::VectorXd getJntVelocities();

    // end-effector
    KDL::Frame getEEFrame();
    KDL::Jacobian getEEJacobian();

private:
    void createChain(KDL::Tree &robot_tree, const std::string &base_link, const std::string &tip_link);
    std::string strError(const int error);

    // chain and solvers (they keep a reference to chain_)
    unsigned int n_;
    KDL::Chain chain_;
    KDL::RigidBodyInertia tip_inertia_;   // inertia of the last segment without payload
    std::unique_ptr<KDL::ChainDynParam> dynParam_;
    std::unique_ptr<KDL::ChainJntToJacSolver> jacSol_;
    std::unique_ptr<KDL::ChainFkSolverPos_recursive> fkPosSol_;

    // joints
    KDL::JntSpaceInertiaMatrix jsim_;
    KDL::JntArray jntArray_;
    KDL::JntArray jntVel_;
    KDL::JntArray coriol_;
    KDL::JntArray grav_;

    // end-effector
    KDL::Frame f_F_ee_;             // end-effector frame in flange frame
    KDL::Frame s_F_ee_;             // end-effector frame in spatial frame
    KDL::Jacobian s_J_f_;           // flange Jacobian in spatial frame (allocated once, used by update)
    KDL::Jacobian s_J_ee_;          // end-effector Jacobian in spatial frame
};

#endif
