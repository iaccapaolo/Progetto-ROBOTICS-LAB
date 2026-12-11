#ifndef KDLPlanner_H
#define KDLPlanner_H

#include <cmath>
#include "Eigen/Dense"

struct trajectory_point{
  Eigen::Vector3d pos = Eigen::Vector3d::Zero();
  Eigen::Vector3d vel = Eigen::Vector3d::Zero();
  Eigen::Vector3d acc = Eigen::Vector3d::Zero();
};

// Straight line from trajInit to trajEnd, travelled with a time law s(t) in [0, 1] (trapezoidal or cubic)
class KDLPlanner
{
public:
    KDLPlanner() = default;
    KDLPlanner(double _trajDuration, double _accDuration, Eigen::Vector3d _trajInit, Eigen::Vector3d _trajEnd);

    // time laws: s, s_dot, s_ddot at time t
    void trapezoidal_vel(double t, double t_c, double &s, double &s_dot, double &s_ddot);
    void cubic_polynomial(double t, double &s, double &s_dot, double &s_ddot);

    // point of the line at the curvilinear abscissa s
    trajectory_point compute_linear_trajectory(double s, double s_dot, double s_ddot);

private:
    double trajDuration_ = 0.0;
    double accDuration_ = 0.0;
    Eigen::Vector3d trajInit_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d trajEnd_ = Eigen::Vector3d::Zero();
};

#endif