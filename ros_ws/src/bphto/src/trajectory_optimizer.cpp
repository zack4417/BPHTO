#include "bphto/trajectory_optimizer.h"

#include <Eigen/QR>
#include <cmath>
#include <utility>

namespace bphto {
namespace {

using Eigen::ArrayXf;
using Eigen::MatrixXf;
using std::cos;
using std::pow;
using std::sin;
using std::sqrt;

constexpr double kPrimalTolerance = 0.1;

}  // namespace

ArrayXXf Stack(const ArrayXXf& first, const ArrayXXf& second, char direction) {
  const bool vertical = direction == 'v';
  ArrayXXf result(vertical ? first.rows() + second.rows() : first.rows(),
                  vertical ? first.cols() : first.cols() + second.cols());
  result << first, second;
  return result;
}

float EvaluateGoalClearance(float goal_x, float goal_y, float obstacle_x,
                            float obstacle_y) {
  return std::pow((goal_x - obstacle_x) / 5.6, 2) +
         std::pow((goal_y - obstacle_y) / 3.0, 2) - 1;
}

namespace {

// Keep the two original derivative orders separate at compile time. This
// preserves the single-precision evaluation order of each polynomial.
template <bool kIncludeJerk>
BernsteinBasis EvaluateBernsteinPolynomials(const ArrayXXf& times,
                                            float end_time, int horizon_steps) {
  constexpr int kDegree = 10;
  constexpr float kBinomialCoefficients[] = {1,   10,  45, 120, 210, 252,
                                             210, 120, 45, 10,  1};
  const float duration = end_time - times(0);
  const ArrayXXf t = (times - times(0)) / duration;
  ArrayXXf position(horizon_steps, kDegree + 1);
  ArrayXXf velocity(horizon_steps, kDegree + 1);
  ArrayXXf acceleration(horizon_steps, kDegree + 1);

  for (int i = 0; i <= kDegree; ++i) {
    position.col(i) = kBinomialCoefficients[i] *
                      pow(1 - t, static_cast<float>(kDegree - i)) * pow(t, i);
  }

  // Evaluate the analytic derivatives on the normalized interval [0, 1].
  velocity.col(0) = -10.0 * pow(-t + 1, 9);
  velocity.col(1) = -90.0 * t * pow(-t + 1, 8) + 10.0 * pow(-t + 1, 9);
  velocity.col(2) =
      -360.0 * pow(t, 2) * pow(-t + 1, 7) + 90.0 * t * pow(-t + 1, 8);
  velocity.col(3) =
      -840.0 * pow(t, 3) * pow(-t + 1, 6) + 360.0 * pow(t, 2) * pow(-t + 1, 7);
  velocity.col(4) =
      -1260.0 * pow(t, 4) * pow(-t + 1, 5) + 840.0 * pow(t, 3) * pow(-t + 1, 6);
  velocity.col(5) = -1260.0 * pow(t, 5) * pow(-t + 1, 4) +
                    1260.0 * pow(t, 4) * pow(-t + 1, 5);
  velocity.col(6) =
      -840.0 * pow(t, 6) * pow(-t + 1, 3) + 1260.0 * pow(t, 5) * pow(-t + 1, 4);
  velocity.col(7) =
      -360.0 * pow(t, 7) * pow(-t + 1, 2) + 840.0 * pow(t, 6) * pow(-t + 1, 3);
  velocity.col(8) =
      45.0 * pow(t, 8) * (2 * t - 2) + 360.0 * pow(t, 7) * pow(-t + 1, 2);
  velocity.col(9) = -10.0 * pow(t, 9) + 9 * pow(t, 8) * (-10.0 * t + 10.0);
  velocity.col(10) = 10.0 * pow(t, 9);

  acceleration.col(0) = 90.0 * pow(-t + 1, 8.0);
  acceleration.col(1) = 720.0 * t * pow(-t + 1, 7) - 180.0 * pow(-t + 1, 8);
  acceleration.col(2) = 2520.0 * pow(t, 2) * pow(-t + 1, 6) -
                        1440.0 * t * pow(-t + 1, 7) + 90.0 * pow(-t + 1, 8);
  acceleration.col(3) = 5040.0 * pow(t, 3) * pow(-t + 1, 5) -
                        5040.0 * pow(t, 2) * pow(-t + 1, 6) +
                        720.0 * t * pow(-t + 1, 7);
  acceleration.col(4) = 6300.0 * pow(t, 4) * pow(-t + 1, 4) -
                        10080.0 * pow(t, 3) * pow(-t + 1, 5) +
                        2520.0 * pow(t, 2) * pow(-t + 1, 6);
  acceleration.col(5) = 5040.0 * pow(t, 5) * pow(-t + 1, 3) -
                        12600.0 * pow(t, 4) * pow(-t + 1, 4) +
                        5040.0 * pow(t, 3) * pow(-t + 1, 5);
  acceleration.col(6) = 2520.0 * pow(t, 6) * pow(-t + 1, 2) -
                        10080.0 * pow(t, 5) * pow(-t + 1, 3) +
                        6300.0 * pow(t, 4) * pow(-t + 1, 4);
  acceleration.col(7) = -360.0 * pow(t, 7) * (2 * t - 2) -
                        5040.0 * pow(t, 6) * pow(-t + 1, 2) +
                        5040.0 * pow(t, 5) * pow(-t + 1, 3);
  acceleration.col(8) = 90.0 * pow(t, 8) + 720.0 * pow(t, 7) * (2 * t - 2) +
                        2520.0 * pow(t, 6) * pow(-t + 1, 2);
  acceleration.col(9) =
      -180.0 * pow(t, 8) + 72 * pow(t, 7) * (-10.0 * t + 10.0);
  acceleration.col(10) = 90.0 * pow(t, 8);

  BernsteinBasis basis;
  if constexpr (kIncludeJerk) {
    ArrayXXf jerk(horizon_steps, kDegree + 1);
    jerk.col(0) = -720.0 * pow(-t + 1, 7);
    jerk.col(1) = 2160 * pow(1 - t, 7) - 5040 * pow(1 - t, 6) * t;
    jerk.col(2) = -15120 * pow(1 - t, 5) * pow(t, 2) +
                  15120 * pow(1 - t, 6) * t - 2160 * pow(1 - t, 7);
    jerk.col(3) =
        -720 * pow(t - 1, 4) * (120 * pow(t, 3) - 108 * pow(t, 2) + 24 * t - 1);
    jerk.col(4) = 5040 * pow(t - 1, 3) * t *
                  (30 * pow(t, 3) - 36 * pow(t, 2) + 12 * t - 1);
    jerk.col(5) = -15120 * pow(t - 1, 2) * pow(t, 2) *
                  (12 * pow(t, 3) - 18 * pow(t, 2) + 8 * t - 1);
    jerk.col(6) = 5040 * (t - 1) * pow(t, 3) *
                  (30 * pow(t, 3) - 54 * pow(t, 2) + 30 * t - 5);
    jerk.col(7) = -720 * pow(t, 7) + 10080 * (1 - t) * pow(t, 6) -
                  45360 * pow(1 - t, 2) * pow(t, 5) +
                  25200 * pow(1 - t, 3) * pow(t, 4) -
                  2520 * pow(t, 6) * (2 * t - 2);
    jerk.col(8) = 2160 * pow(t, 7) - 5040 * (1 - t) * pow(t, 6) +
                  15120 * pow(1 - t, 2) * pow(t, 5) +
                  5040 * pow(t, 6) * (2 * t - 2);
    jerk.col(9) = 504 * (10 - 10 * t) * pow(t, 6) - 2160 * pow(t, 7);
    jerk.col(10) = 720.0 * pow(t, 7);

    basis.jerk = jerk / (duration * duration * duration);
  }
  // Convert derivatives back to seconds.
  basis.position = position;
  basis.velocity = velocity / duration;
  basis.acceleration = acceleration / (duration * duration);

  return basis;
}

}  // namespace

BernsteinBasis ComputeBernsteinBasis(const ArrayXXf& times, float end_time,
                                     int horizon_steps, bool include_jerk) {
  return include_jerk ? EvaluateBernsteinPolynomials<true>(times, end_time,
                                                           horizon_steps)
                      : EvaluateBernsteinPolynomials<false>(times, end_time,
                                                            horizon_steps);
}

namespace {

// Flatten obstacle predictions in obstacle-major order, then in time order.
ArrayXf FlattenObstaclePredictions(const ArrayXXf& values) {
  const ArrayXXf transposed = values.transpose();
  return Eigen::Map<const ArrayXf>(transposed.data(), transposed.size());
}

ArrayXXf ComputePolarAngles(const ArrayXXf& y, const ArrayXXf& x) {
  ArrayXXf angles(y.rows(), y.cols());
  for (Eigen::Index i = 0; i < y.size(); ++i) {
    angles(i) = std::atan2(y(i), x(i));
  }
  return angles;
}

// Polar coordinates are scaled by the ellipse semiaxes. Each row contains all
// obstacle/time pairs for one goal.
struct ObstacleProjection {
  ArrayXXf dx;
  ArrayXXf dy;
  ArrayXXf angle;
  ArrayXXf distance;
};

ObstacleProjection ComputeObstacleProjection(const TrajectoryProblem& problem,
                                             const ArrayXXf& x,
                                             const ArrayXXf& y) {
  ObstacleProjection result;
  result.dx.resize(problem.candidate_count,
                   problem.obstacle_count * problem.horizon_steps);
  result.dy.resize(problem.candidate_count,
                   problem.obstacle_count * problem.horizon_steps);
  for (int goal = 0; goal < problem.candidate_count; ++goal) {
    result.dx.row(goal) = FlattenObstaclePredictions(
                              (-problem.obstacle_x).rowwise() + x.row(goal))
                              .transpose();
    result.dy.row(goal) = FlattenObstaclePredictions(
                              (-problem.obstacle_y).rowwise() + y.row(goal))
                              .transpose();
  }
  result.angle = ComputePolarAngles(result.dy * problem.obstacle_radius_x,
                                    result.dx * problem.obstacle_radius_y);
  const ArrayXXf denominator =
      pow(problem.obstacle_radius_x, 2) * pow(cos(result.angle), 2) +
      pow(problem.obstacle_radius_y, 2) * pow(sin(result.angle), 2);
  const ArrayXXf numerator =
      problem.obstacle_radius_x * result.dx * cos(result.angle) +
      problem.obstacle_radius_y * result.dy * sin(result.angle);
  result.distance = numerator / denominator;
  return result;
}

// Reset the ADMM multipliers at the start of each planning cycle.
struct AdmmMultipliers {
  ArrayXXf x;
  ArrayXXf y;
  ArrayXXf obstacle_x;
  ArrayXXf obstacle_y;
  ArrayXXf heading;
};

// Assemble the equality-constrained KKT matrix once per quadratic subproblem.
// Both position coordinates and all goals share the same factorization.
ArrayXXf ComputeKktInverse(const ArrayXXf& cost, const ArrayXXf& equality) {
  const MatrixXf kkt = Stack(
      Stack(cost, equality.transpose(), 'h'),
      Stack(equality, ArrayXXf::Zero(equality.rows(), equality.rows()), 'h'),
      'v');
  const MatrixXf identity = MatrixXf::Identity(kkt.rows(), kkt.cols());
  return kkt.householderQr().solve(identity);
}

ArrayXXf SolveForControlPoints(const ArrayXXf& inverse,
                               const ArrayXXf& linear_cost,
                               const ArrayXXf& boundary,
                               int control_point_count) {
  const ArrayXXf solution =
      (inverse.matrix() *
       Stack(linear_cost, boundary, 'h').matrix().transpose())
          .transpose();
  return solution.leftCols(control_point_count);
}

ArrayXXf SolveHeadingSubproblem(const BernsteinBasis& basis,
                                const AdmmMultipliers& multipliers,
                                const ArrayXXf& boundary,
                                const ArrayXXf& inverse,
                                TrajectoryProblem& problem) {
  const ArrayXXf heading =
      ComputePolarAngles(problem.velocity_y, problem.velocity_x);
  const ArrayXXf linear_cost =
      (problem.heading_matrix.transpose().matrix() *
       multipliers.heading.matrix())
          .transpose()
          .array() +
      problem.heading_penalty *
          (heading.matrix() * problem.heading_matrix.matrix()).array();
  const ArrayXXf coefficients = SolveForControlPoints(
      inverse, linear_cost, boundary, problem.control_point_count);
  problem.heading =
      (basis.position.matrix() * coefficients.transpose().matrix()).transpose();
  problem.yaw_rate =
      (basis.velocity.matrix() * coefficients.transpose().matrix()).transpose();
  return coefficients;
}

struct PositionControlPoints {
  ArrayXXf x;
  ArrayXXf y;
};

PositionControlPoints SolvePositionSubproblem(
    const BernsteinBasis& basis, const AdmmMultipliers& multipliers,
    const ObstacleProjection& obstacles, const ArrayXXf& boundary_x,
    const ArrayXXf& boundary_y, const ArrayXXf& inverse,
    TrajectoryProblem& problem) {
  const ArrayXXf offset_x =
      obstacles.distance * cos(obstacles.angle) * problem.obstacle_radius_x;
  const ArrayXXf offset_y =
      obstacles.distance * sin(obstacles.angle) * problem.obstacle_radius_y;
  const ArrayXXf target_x =
      offset_x.rowwise() +
      FlattenObstaclePredictions(problem.obstacle_x).transpose();
  const ArrayXXf target_y =
      offset_y.rowwise() +
      FlattenObstaclePredictions(problem.obstacle_y).transpose();

  const auto linear_cost =
      [&](const ArrayXXf& dual, const ArrayXXf& obstacle_dual,
          const ArrayXXf& velocity, const ArrayXXf& position,
          const ArrayXXf& acceleration, const ArrayXXf& jerk,
          const ArrayXXf& obstacle_target) -> ArrayXXf {
    return dual +
           (problem.velocity_matrix.transpose().matrix() *
            multipliers.heading.matrix())
               .transpose()
               .array() +
           (problem.obstacle_matrix.transpose().matrix() *
            obstacle_dual.matrix())
               .transpose()
               .array() +
           problem.heading_penalty *
               (problem.velocity_matrix.transpose().matrix() *
                velocity.transpose().matrix())
                   .transpose()
                   .array() +
           problem.position_penalty *
               (problem.position_matrix.transpose().matrix() *
                position.matrix())
                   .transpose()
                   .array() +
           problem.acceleration_penalty *
               (problem.acceleration_matrix.transpose().matrix() *
                acceleration.matrix())
                   .transpose()
                   .array() +
           problem.jerk_penalty *
               (problem.jerk_matrix.transpose().matrix() * jerk.matrix())
                   .transpose()
                   .array() +
           problem.obstacle_penalty *
               (problem.obstacle_matrix.transpose().matrix() *
                obstacle_target.transpose().matrix())
                   .transpose()
                   .array();
  };
  const ArrayXXf cost_x =
      linear_cost(multipliers.x, multipliers.obstacle_x,
                  problem.speed * cos(problem.heading),
                  problem.position_bounds_x - problem.position_slack_x,
                  problem.acceleration_bounds_x - problem.acceleration_slack_x,
                  problem.jerk_bounds_x - problem.jerk_slack_x, target_x);
  const ArrayXXf cost_y =
      linear_cost(multipliers.y, multipliers.obstacle_y,
                  problem.speed * sin(problem.heading),
                  problem.position_bounds_y - problem.position_slack_y,
                  problem.acceleration_bounds_y - problem.acceleration_slack_y,
                  problem.jerk_bounds_y - problem.jerk_slack_y, target_y);

  PositionControlPoints control_points;
  control_points.x = SolveForControlPoints(inverse, cost_x, boundary_x,
                                           problem.control_point_count);
  problem.x = (basis.position.matrix() * control_points.x.matrix().transpose())
                  .transpose();
  problem.velocity_x =
      (basis.velocity.matrix() * control_points.x.matrix().transpose())
          .transpose();
  problem.acceleration_x =
      (basis.acceleration.matrix() * control_points.x.matrix().transpose())
          .transpose();
  problem.jerk_x =
      (basis.jerk.matrix() * control_points.x.matrix().transpose()).transpose();

  control_points.y = SolveForControlPoints(inverse, cost_y, boundary_y,
                                           problem.control_point_count);
  problem.y = (basis.position.matrix() * control_points.y.matrix().transpose())
                  .transpose();
  problem.velocity_y =
      (basis.velocity.matrix() * control_points.y.matrix().transpose())
          .transpose();
  problem.acceleration_y =
      (basis.acceleration.matrix() * control_points.y.matrix().transpose())
          .transpose();
  problem.jerk_y =
      (basis.jerk.matrix() * control_points.y.matrix().transpose()).transpose();
  return control_points;
}

// On the road construction segment, exclude the lower half of the roadway.
ArrayXXf ComputeLateralBounds(const TrajectoryProblem& problem,
                              const ArrayXXf& longitudinal) {
  constexpr float kConstructionStart = 148.0f;
  constexpr float kConstructionEnd = 500.0f;
  ArrayXXf lower(problem.horizon_steps, problem.candidate_count);
  for (int step = 0; step < problem.horizon_steps; ++step) {
    for (int goal = 0; goal < problem.candidate_count; ++goal) {
      const float x = longitudinal(step, goal);
      lower(step, goal) =
          (x >= kConstructionStart && x <= kConstructionEnd) ? 0.0f : -8.0f;
    }
  }
  return Stack(ArrayXXf::Constant(problem.horizon_steps,
                                  problem.candidate_count, problem.lateral_max),
               -lower, 'v');
}

// Project the over-relaxed slack onto the nonnegative orthant and return the
// residual of the corresponding two-sided inequality.
ArrayXXf ProjectInequalitySlack(const ArrayXXf& values, const ArrayXXf& bounds,
                                float relaxation, const ArrayXXf& previous,
                                ArrayXXf& slack) {
  slack =
      (-relaxation * (values - bounds) + (1 - relaxation) * previous).max(0.0);
  return values - bounds + slack;
}

ArrayXXf ComputeDualCorrection(const ArrayXXf& constraint, float relaxation,
                               const ArrayXXf& residual, const ArrayXXf& slack,
                               const ArrayXXf& previous) {
  return (constraint.transpose().matrix() *
          (relaxation * residual.matrix() +
           (1 - relaxation) * (slack - previous).matrix()))
      .transpose()
      .array();
}

// Update position, acceleration and jerk bounds along both axes.
bool UpdateBoxConstraints(const PositionControlPoints& control_points,
                          TrajectoryProblem& problem,
                          AdmmMultipliers& multipliers) {
  const float relaxation = problem.admm_relaxation;
  const ArrayXXf longitudinal =
      problem.position_matrix.matrix() * control_points.x.transpose().matrix();
  const ArrayXXf x_residual = ProjectInequalitySlack(
      longitudinal, problem.position_bounds_x, relaxation,
      problem.previous_position_slack_x, problem.position_slack_x);
  problem.position_bounds_y = ComputeLateralBounds(problem, longitudinal);
  const ArrayXXf y_residual = ProjectInequalitySlack(
      problem.position_matrix.matrix() * control_points.y.transpose().matrix(),
      problem.position_bounds_y, relaxation, problem.previous_position_slack_y,
      problem.position_slack_y);
  const ArrayXXf ay_residual = ProjectInequalitySlack(
      problem.acceleration_matrix.matrix() *
          control_points.y.transpose().matrix(),
      problem.acceleration_bounds_y, relaxation,
      problem.previous_acceleration_slack_y, problem.acceleration_slack_y);
  const ArrayXXf ax_residual = ProjectInequalitySlack(
      problem.acceleration_matrix.matrix() *
          control_points.x.transpose().matrix(),
      problem.acceleration_bounds_x, relaxation,
      problem.previous_acceleration_slack_x, problem.acceleration_slack_x);
  const ArrayXXf jy_residual = ProjectInequalitySlack(
      problem.jerk_matrix.matrix() * control_points.y.transpose().matrix(),
      problem.jerk_bounds_y, relaxation, problem.previous_jerk_slack_y,
      problem.jerk_slack_y);
  const ArrayXXf jx_residual = ProjectInequalitySlack(
      problem.jerk_matrix.matrix() * control_points.x.transpose().matrix(),
      problem.jerk_bounds_x, relaxation, problem.previous_jerk_slack_x,
      problem.jerk_slack_x);

  multipliers.x =
      multipliers.x -
      problem.position_penalty *
          ComputeDualCorrection(problem.position_matrix, relaxation, x_residual,
                                problem.position_slack_x,
                                problem.previous_position_slack_x) -
      problem.acceleration_penalty *
          ComputeDualCorrection(problem.acceleration_matrix, relaxation,
                                ax_residual, problem.acceleration_slack_x,
                                problem.previous_acceleration_slack_x) -
      problem.jerk_penalty *
          ComputeDualCorrection(problem.jerk_matrix, relaxation, jx_residual,
                                problem.jerk_slack_x,
                                problem.previous_jerk_slack_x);
  multipliers.y =
      multipliers.y -
      problem.position_penalty *
          ComputeDualCorrection(problem.position_matrix, relaxation, y_residual,
                                problem.position_slack_y,
                                problem.previous_position_slack_y) -
      problem.acceleration_penalty *
          ComputeDualCorrection(problem.acceleration_matrix, relaxation,
                                ay_residual, problem.acceleration_slack_y,
                                problem.previous_acceleration_slack_y) -
      problem.jerk_penalty *
          ComputeDualCorrection(problem.jerk_matrix, relaxation, jy_residual,
                                problem.jerk_slack_y,
                                problem.previous_jerk_slack_y);

  problem.previous_position_slack_x = problem.position_slack_x;
  problem.previous_position_slack_y = problem.position_slack_y;
  problem.previous_acceleration_slack_x = problem.acceleration_slack_x;
  problem.previous_acceleration_slack_y = problem.acceleration_slack_y;
  problem.previous_jerk_slack_x = problem.jerk_slack_x;
  problem.previous_jerk_slack_y = problem.jerk_slack_y;

  return Stack(ax_residual, ay_residual, 'v').matrix().lpNorm<2>() <=
             kPrimalTolerance &&
         y_residual.matrix().lpNorm<2>() <= kPrimalTolerance &&
         x_residual.matrix().lpNorm<2>() <= kPrimalTolerance &&
         jy_residual.matrix().lpNorm<2>() <= kPrimalTolerance &&
         jx_residual.matrix().lpNorm<2>() <= kPrimalTolerance;
}

// Project the obstacle distances onto the barrier bounds and update the
// obstacle multipliers. The residual norm tests convergence across all goals.
bool UpdateBarrierConstraints(const ArrayXXf& barrier_coefficients,
                              TrajectoryProblem& problem,
                              AdmmMultipliers& multipliers,
                              ObstacleProjection& obstacles) {
  ObstacleProjection next =
      ComputeObstacleProjection(problem, problem.x, problem.y);
  // The barrier bound depends on the distance from the previous iteration.
  next.distance = next.distance.max(1.0 + (1.0 - barrier_coefficients) *
                                              (obstacles.distance - 1.0));
  obstacles = std::move(next);
  const ArrayXXf x_residual = obstacles.dx - problem.obstacle_radius_x *
                                                 obstacles.distance *
                                                 cos(obstacles.angle);
  const ArrayXXf y_residual = obstacles.dy - problem.obstacle_radius_y *
                                                 obstacles.distance *
                                                 sin(obstacles.angle);
  multipliers.obstacle_x = multipliers.obstacle_x -
                           problem.obstacle_penalty * x_residual.transpose();
  multipliers.obstacle_y = multipliers.obstacle_y -
                           problem.obstacle_penalty * y_residual.transpose();
  problem.obstacle_residuals = Stack(x_residual, y_residual, 'h');
  return Stack(x_residual, y_residual, 'v').matrix().lpNorm<2>() <=
         kPrimalTolerance;
}

// Match the velocity components to the current speed and heading.
bool UpdateNonholonomicConstraints(const ArrayXXf& coefficients,
                                   const ArrayXXf& initial_speed,
                                   TrajectoryProblem& problem,
                                   AdmmMultipliers& multipliers) {
  // Keep libm's single-precision powf rounding used in the reference runs.
  // With -Ofast, GCC can otherwise replace powf(x, 2) with x * x.
  static const volatile float kSquared = 2.0f;
  const float exponent = kSquared;
  problem.speed = sqrt(pow(problem.velocity_x, exponent) +
                       pow(problem.velocity_y, exponent));
  problem.speed = problem.speed.min(problem.max_speed).max(0.0f);
  problem.speed.col(0) = initial_speed.col(0);

  const ArrayXXf x_residual =
      problem.velocity_x - problem.speed * cos(problem.heading);
  const ArrayXXf y_residual =
      problem.velocity_y - problem.speed * sin(problem.heading);
  const ArrayXXf heading_residual =
      (problem.heading_matrix.matrix() * coefficients.matrix().transpose())
          .transpose()
          .array() -
      ComputePolarAngles(problem.velocity_y, problem.velocity_x);
  multipliers.heading = multipliers.heading -
                        problem.heading_penalty * heading_residual.transpose();
  return Stack(x_residual, y_residual, 'v').matrix().lpNorm<2>() <=
         kPrimalTolerance;
}

}  // namespace

TrajectoryProblem OptimizeTrajectoryBatch(
    TrajectoryProblem problem, const BernsteinBasis& basis,
    const ArrayXXf& goal_x, const ArrayXXf& goal_y, float initial_x,
    float initial_y, float initial_speed_mps, float initial_heading_rad,
    float initial_yaw_rate) {
  const int goals = problem.candidate_count;
  const int samples = problem.horizon_steps;
  AdmmMultipliers multipliers{
      ArrayXXf::Zero(goals, problem.control_point_count),
      ArrayXXf::Zero(goals, problem.control_point_count),
      ArrayXXf::Zero(problem.obstacle_count * samples, goals),
      ArrayXXf::Zero(problem.obstacle_count * samples, goals),
      ArrayXXf::Zero(samples, goals)};

  // Start each homotopy candidate on a line from the vehicle to its goal.
  ArrayXXf x_guess(goals, samples);
  ArrayXXf y_guess(goals, samples);
  for (int goal = 0; goal < x_guess.rows(); ++goal) {
    x_guess.row(goal).setLinSpaced(problem.horizon_steps, initial_x,
                                   goal_x(goal));
    y_guess.row(goal).setLinSpaced(problem.horizon_steps, initial_y,
                                   goal_y(goal));
  }
  const ArrayXXf barrier_coefficients =
      ArrayXf::LinSpaced(samples, problem.initial_barrier_coefficient, 1.0f)
          .replicate(problem.obstacle_count, goals)
          .transpose();
  ObstacleProjection obstacles =
      ComputeObstacleProjection(problem, x_guess, y_guess);
  obstacles.distance =
      (obstacles.distance > 1.0f).select(obstacles.distance, 1.0f);

  const ArrayXXf initial_speed =
      ArrayXXf::Constant(goals, 1, initial_speed_mps);
  const ArrayXXf initial_heading =
      ArrayXXf::Constant(goals, 1, initial_heading_rad);
  // Evaluate the velocity vectors before inserting them in the boundary
  // matrices to retain the reference Eigen rounding for the first sample.
  const ArrayXXf initial_vx = initial_speed * cos(initial_heading);
  const ArrayXXf initial_vy = initial_speed * sin(initial_heading);
  ArrayXXf boundary_x(goals, 3);
  ArrayXXf boundary_y(goals, 3);
  ArrayXXf heading_boundary(goals, 4);
  boundary_x << ArrayXXf::Constant(goals, 1, initial_x), initial_vx, goal_x;
  boundary_y << ArrayXXf::Constant(goals, 1, initial_y), initial_vy, goal_y;
  heading_boundary << initial_heading,
      ArrayXXf::Constant(goals, 1, initial_yaw_rate), ArrayXXf::Zero(goals, 2);

  problem.speed = ArrayXXf::Constant(goals, samples, initial_speed_mps);
  problem.heading = ArrayXXf::Constant(goals, samples, initial_heading_rad);
  problem.velocity_x = problem.speed * cos(problem.heading);
  problem.velocity_y = problem.speed * sin(problem.heading);

  // The right-hand sides change at every iteration, but the quadratic costs
  // and equality constraints are fixed for this entire planning cycle.
  const ArrayXXf heading_cost =
      problem.heading_smoothness_cost +
      problem.heading_penalty * (problem.heading_matrix.transpose().matrix() *
                                 problem.heading_matrix.matrix())
                                    .array();
  const ArrayXXf position_cost =
      problem.position_smoothness_cost +
      problem.heading_penalty * (problem.velocity_matrix.transpose().matrix() *
                                 problem.velocity_matrix.matrix())
                                    .array() +
      problem.position_penalty * (problem.position_matrix.transpose().matrix() *
                                  problem.position_matrix.matrix())
                                     .array() +
      problem.acceleration_penalty *
          (problem.acceleration_matrix.transpose().matrix() *
           problem.acceleration_matrix.matrix())
              .array() +
      problem.jerk_penalty * (problem.jerk_matrix.transpose().matrix() *
                              problem.jerk_matrix.matrix())
                                 .array() +
      problem.obstacle_penalty * (problem.obstacle_matrix.transpose().matrix() *
                                  problem.obstacle_matrix.matrix())
                                     .array();
  const ArrayXXf heading_inverse =
      ComputeKktInverse(heading_cost, problem.heading_boundary_matrix);
  const ArrayXXf position_inverse =
      ComputeKktInverse(position_cost, problem.position_boundary_matrix);

  for (int iteration = 0; iteration < problem.max_iterations; ++iteration) {
    const ArrayXXf heading = SolveHeadingSubproblem(
        basis, multipliers, heading_boundary, heading_inverse, problem);
    const PositionControlPoints position =
        SolvePositionSubproblem(basis, multipliers, obstacles, boundary_x,
                                boundary_y, position_inverse, problem);
    // Each update changes the next iteration, so run all three before testing
    // convergence.
    const bool kinematics_ok = UpdateNonholonomicConstraints(
        heading, initial_speed, problem, multipliers);
    const bool obstacles_ok = UpdateBarrierConstraints(
        barrier_coefficients, problem, multipliers, obstacles);
    const bool bounds_ok = UpdateBoxConstraints(position, problem, multipliers);
    if (kinematics_ok && obstacles_ok && bounds_ok) {
      break;
    }
  }
  return problem;
}

}  // namespace bphto
