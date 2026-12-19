#ifndef BPHTO_TRAJECTORY_OPTIMIZER_H_
#define BPHTO_TRAJECTORY_OPTIMIZER_H_

#include <Eigen/Core>

namespace bphto {

using Eigen::ArrayXXf;

// Each column is a degree-ten Bernstein polynomial evaluated at all time
// samples.
struct BernsteinBasis {
  ArrayXXf position;
  ArrayXXf velocity;
  ArrayXXf acceleration;
  ArrayXXf jerk;
};

// A trajectory occupies one row per goal, with time increasing across columns.
// Constraint bounds and slacks instead store one column per goal.
struct TrajectoryProblem {
  int candidate_count = 0;
  int max_iterations = 0;
  int horizon_steps = 0;
  int control_point_count = 0;
  int obstacle_count = 0;
  float initial_barrier_coefficient = 0;  // Initial barrier coefficient (α₀).

  // ADMM over-relaxation and penalty parameters.
  float admm_relaxation = 0;
  float heading_penalty = 5.0f;
  float obstacle_penalty = 5.0f;
  float position_penalty = 5.0f;
  float acceleration_penalty = 5.0f;
  float jerk_penalty = 5.0f;

  float position_smoothness_weight = 0;
  float heading_smoothness_weight = 0;
  float horizon_duration = 0;
  float time_step = 0;

  // Obstacle ellipse semiaxes and vehicle limits.
  float obstacle_radius_x = 0;
  float obstacle_radius_y = 0;
  float longitudinal_min = 0;
  float longitudinal_max = 0;
  float lateral_min = 0;
  float lateral_max = 0;
  float max_speed = 0;
  float max_acceleration_y = 0;
  float min_acceleration_y = 0;
  float max_acceleration_x = 0;
  float min_acceleration_x = 0;
  float max_jerk_x = 0;
  float max_jerk_y = 0;
  ArrayXXf obstacle_x, obstacle_y;

  // Quadratic costs, equality constraints and two-sided inequality bounds.
  ArrayXXf position_smoothness_cost, heading_smoothness_cost;
  ArrayXXf position_boundary_matrix, heading_boundary_matrix, velocity_matrix,
      heading_matrix, obstacle_matrix;
  ArrayXXf position_matrix, acceleration_matrix, jerk_matrix;
  ArrayXXf position_bounds_x, position_bounds_y;
  ArrayXXf acceleration_bounds_x, acceleration_bounds_y, jerk_bounds_x,
      jerk_bounds_y;

  // Keep the slack variables across planning cycles.
  ArrayXXf position_slack_x, position_slack_y, acceleration_slack_x,
      acceleration_slack_y, jerk_slack_x, jerk_slack_y;
  ArrayXXf previous_position_slack_x, previous_position_slack_y,
      previous_acceleration_slack_x, previous_acceleration_slack_y;
  ArrayXXf previous_jerk_slack_x, previous_jerk_slack_y;

  // Candidate trajectories and obstacle residuals used to rank the goals.
  ArrayXXf x, y, velocity_x, velocity_y, acceleration_x, acceleration_y, jerk_x,
      jerk_y;
  ArrayXXf speed, heading, yaw_rate, obstacle_residuals;
};

// Use 'v' to append rows or 'h' to append columns.
ArrayXXf Stack(const ArrayXXf& first, const ArrayXXf& second, char direction);

// Screen a candidate goal against a predicted obstacle (Algorithm 1).
// A negative value puts the goal inside the screening ellipse.
float EvaluateGoalClearance(float goal_x, float goal_y, float obstacle_x,
                            float obstacle_y);

// Set include_jerk to false when only position, velocity and acceleration are
// required. The full planner needs all four matrices.
BernsteinBasis ComputeBernsteinBasis(const ArrayXXf& times, float end_time,
                                     int horizon_steps,
                                     bool include_jerk = true);

// Run over-relaxed ADMM for all candidate goals (Algorithm 2). The result
// contains the last iterate, even when the iteration limit is reached.
TrajectoryProblem OptimizeTrajectoryBatch(
    TrajectoryProblem problem, const BernsteinBasis& basis,
    const ArrayXXf& goal_x, const ArrayXXf& goal_y, float initial_x,
    float initial_y, float initial_speed_mps, float initial_heading_rad,
    float initial_yaw_rate);

}  // namespace bphto

#endif  // BPHTO_TRAJECTORY_OPTIMIZER_H_
