#include "kdl_planner.h"

/**
 * @brief [Planner of a straight line].
 *
 * @param [_trajDuration] [duration of the motion].
 * @param [_accDuration] [acceleration time of the trapezoidal profile].
 * @param [_trajInit] [start point].
 * @param [_trajEnd] [end point].
 */
KDLPlanner::KDLPlanner(double _trajDuration, double _accDuration, Eigen::Vector3d _trajInit, Eigen::Vector3d _trajEnd)
{
    trajDuration_ = _trajDuration;
    accDuration_ = _accDuration;
    trajInit_ = _trajInit;
    trajEnd_ = _trajEnd;
}

/**
 * @brief [trapezoidal velocity profile function].
 *
 * @param [t] [current time at which the curvilinear abscissa is computed].
 * @param [t_c] [cruise time].
 * @param [s] [curvilinear abscissa]
 * @param [s_dot] [Velocity at the current time]
 * @param [s_ddot] [acceleration at the current time]
 */
void KDLPlanner::trapezoidal_vel(double t, double t_c, double &s, double &s_dot, double &s_ddot)
{
  // Compute s_ddot_c
  double s_ddot_c = -1.0 / (std::pow(t_c,2) - trajDuration_*t_c);

  // Compute s, s_dot, s_ddot at current time t
  if (t <= t_c)
  {
    s = 0.5*s_ddot_c*std::pow(t,2);
    s_dot = s_ddot_c*t;
    s_ddot = s_ddot_c;
  }
  else if (t <= (trajDuration_ - t_c))
  {
    s = s_ddot_c*t_c*(t - t_c/2);
    s_dot = s_ddot_c*t_c;
    s_ddot = 0;
  }
  else
  {
    s = 1 - 0.5*s_ddot_c*std::pow(trajDuration_ - t, 2);
    s_dot = s_ddot_c*(trajDuration_ - t);
    s_ddot = -s_ddot_c;
  }
}

/**
 * @brief [cubic polynomial function]
 *
 * @param [t] [current time at which the curvilinear abscissa is computed].
 * @param [s] [curvilinear abscissa]
 * @param [s_dot] [velocity at the current time]
 * @param [s_ddot] [acceleration at the current time]
 */
void KDLPlanner::cubic_polynomial(double t, double &s, double &s_dot, double &s_ddot)
{
  // Polynomial coefficient
  double a_0 = 0;
  double a_1 = 0;
  double a_2 = 3 / std::pow(trajDuration_, 2);
  double a_3 = -2 / std::pow(trajDuration_,3);

  // Cubic profile
  s = a_3*std::pow(t,3) + a_2*std::pow(t,2) + a_1*t+ a_0;
  s_dot = 3*a_3*std::pow(t,2) + 2*a_2*t + a_1;
  s_ddot = 6*a_3*t + 2*a_2;
}

/**
 * @brief [linear trajectory function]
 * 
 * @param [s] [curvilinear abscissa]
 * @param [s_dot] [velocity at the current time]
 * @param [s_ddot] [acceleration at the current time]
 */
trajectory_point KDLPlanner::compute_linear_trajectory(double s, double s_dot, double s_ddot)
{
  trajectory_point traj;

  Eigen::Vector3d delta_p = trajEnd_ - trajInit_;

  // Point to poin interpolation
  traj.pos = trajInit_ + s*delta_p;
  traj.vel = s_dot*delta_p;
  traj.acc = s_ddot*delta_p;

  return traj;
}
