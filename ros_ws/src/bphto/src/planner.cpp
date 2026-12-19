// ROS 2 interface for the BPHTO receding-horizon planner.
#include <yaml-cpp/yaml.h>

#include <Eigen/Core>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include "bphto/trajectory_optimizer.h"
#include "geometry_msgs/msg/pose.hpp"
#include "msgs_car/msg/controls.hpp"
#include "msgs_car/msg/states.hpp"
#include "rclcpp/rclcpp.hpp"

namespace {

using bphto::TrajectoryProblem;
using Eigen::ArrayXXf;
using msgs_car::msg::Controls;
using msgs_car::msg::States;

constexpr int kObstacleCount = 5;
constexpr int kControlSample = 1;  // Sample zero is the measured state.
constexpr double kLaneHoldHeadingThreshold = 0.5235987755982988;  // 30 degrees.

enum TrajectoryCost {
  kSpeedTracking,
  kLongitudinalJerk,
  kLateralError,
  kObstacleResidual,
  kCostCount
};

struct EgoVehicleState {
  float x = 0;
  float y = 0;
  float speed = 0;
  float acceleration = 0;
  float heading = 0;
  float yaw_rate = 0;
};

std::ofstream OpenRunLog(const std::filesystem::path& path) {
  if (path.has_parent_path()) {
    std::filesystem::create_directories(path.parent_path());
  }
  std::ofstream stream(path);
  if (!stream) {
    throw std::runtime_error("Cannot open experiment log: " + path.string());
  }
  return stream;
}

TrajectoryProblem LoadPlanningProblem(const YAML::Node& scenario) {
  TrajectoryProblem problem;
  problem.candidate_count = scenario["candidate_count"].as<int>();
  problem.horizon_steps = scenario["horizon_steps"].as<int>(50);
  problem.time_step = scenario["time_step"].as<float>(0.1f);
  if (problem.candidate_count < 1 || problem.horizon_steps <= kControlSample ||
      problem.time_step <= 0) {
    throw std::invalid_argument(
        "Invalid candidate count, horizon or time step");
  }

  problem.horizon_duration = problem.time_step * problem.horizon_steps;
  problem.obstacle_count = kObstacleCount;
  problem.initial_barrier_coefficient =
      scenario["barrier_coefficient"].as<float>();
  problem.admm_relaxation = 1.5f;
  problem.max_iterations = 150;
  problem.position_smoothness_weight = 100;
  problem.heading_smoothness_weight = 200;

  const auto limits = scenario["position_limits"];
  problem.longitudinal_min = limits[0].as<float>();
  problem.longitudinal_max = limits[1].as<float>();
  problem.lateral_min = limits[2].as<float>();
  problem.lateral_max = limits[3].as<float>();
  problem.max_speed = 25;
  problem.min_acceleration_x = -4;
  problem.max_acceleration_x = 3;
  problem.min_acceleration_y = -2;
  problem.max_acceleration_y = 2;
  problem.max_jerk_x = 0.9f;
  problem.max_jerk_y = 0.6f;
  problem.obstacle_radius_x = 6;
  problem.obstacle_radius_y = 5.5f;
  return problem;
}

// Stack upper and negated lower bounds along the time axis for each candidate.
void InitializeTrajectoryConstraints(const bphto::BernsteinBasis& basis,
                                     TrajectoryProblem& problem) {
  const auto& position = basis.position;
  const auto& velocity = basis.velocity;
  const auto& acceleration = basis.acceleration;
  problem.control_point_count = position.cols();
  problem.position_smoothness_cost = problem.position_smoothness_weight *
                                     acceleration.transpose().matrix() *
                                     acceleration.matrix();
  problem.heading_smoothness_cost = problem.heading_smoothness_weight *
                                    acceleration.transpose().matrix() *
                                    acceleration.matrix();

  problem.position_boundary_matrix.resize(3, problem.control_point_count);
  problem.position_boundary_matrix << position.row(0), velocity.row(0),
      position.bottomRows(1);
  problem.heading_boundary_matrix.resize(4, problem.control_point_count);
  problem.heading_boundary_matrix << problem.position_boundary_matrix,
      velocity.bottomRows(1);
  problem.velocity_matrix = velocity;
  problem.heading_matrix = position;
  problem.obstacle_matrix = position.replicate(problem.obstacle_count, 1);
  problem.position_matrix = bphto::Stack(position, -position, 'v');
  problem.acceleration_matrix = bphto::Stack(acceleration, -acceleration, 'v');
  problem.jerk_matrix = bphto::Stack(basis.jerk, -basis.jerk, 'v');

  const auto bounds = [&problem](float lower, float upper) {
    return bphto::Stack(ArrayXXf::Constant(problem.horizon_steps,
                                           problem.candidate_count, upper),
                        ArrayXXf::Constant(problem.horizon_steps,
                                           problem.candidate_count, -lower),
                        'v');
  };
  problem.position_bounds_y = bounds(problem.lateral_min, problem.lateral_max);
  problem.position_bounds_x =
      bounds(problem.longitudinal_min, problem.longitudinal_max);
  problem.acceleration_bounds_x =
      bounds(problem.min_acceleration_x, problem.max_acceleration_x);
  problem.acceleration_bounds_y =
      bounds(problem.min_acceleration_y, problem.max_acceleration_y);
  problem.jerk_bounds_x = bounds(-problem.max_jerk_x, problem.max_jerk_x);
  problem.jerk_bounds_y = bounds(-problem.max_jerk_y, problem.max_jerk_y);

  const auto zeros =
      ArrayXXf::Zero(2 * problem.horizon_steps, problem.candidate_count);
  problem.previous_position_slack_x = problem.position_slack_x = zeros;
  problem.previous_position_slack_y = problem.position_slack_y = zeros;
  problem.previous_acceleration_slack_x = problem.acceleration_slack_x = zeros;
  problem.previous_acceleration_slack_y = problem.acceleration_slack_y = zeros;
  problem.previous_jerk_slack_x = problem.jerk_slack_x = zeros;
  problem.previous_jerk_slack_y = problem.jerk_slack_y = zeros;
}

// Estimate progress along the road with a jerk-limited acceleration profile.
float EstimateLongitudinalReach(const TrajectoryProblem& problem,
                                const EgoVehicleState& ego,
                                float target_speed) {
  const float speed_error = target_speed - ego.speed;
  const float ramp_up_duration =
      (problem.max_acceleration_x - ego.acceleration) / problem.max_jerk_x;
  const float ramp_speed =
      ego.speed +
      ramp_up_duration * (problem.max_acceleration_x + ego.acceleration) / 2;
  if (ramp_speed > ego.speed + speed_error / 2) {
    // The target speed is reached without holding peak acceleration.
    const float peak_acceleration = std::sqrt(
        (problem.max_jerk_x * speed_error * 2 + std::pow(ego.acceleration, 2)) /
        2);
    const float rise_duration =
        (peak_acceleration - ego.acceleration) / problem.max_jerk_x;
    const float fall_duration = peak_acceleration / problem.max_jerk_x;
    return ego.speed * rise_duration +
           0.25 * (ego.acceleration + peak_acceleration) * rise_duration *
               rise_duration +
           ramp_speed * fall_duration +
           0.25 * peak_acceleration * fall_duration * fall_duration +
           target_speed *
               (problem.horizon_duration - rise_duration - fall_duration);
  }

  const float ramp_down_duration =
      problem.max_acceleration_x / problem.max_jerk_x;
  const float hold_duration =
      (speed_error -
       0.5 * (problem.max_acceleration_x + ego.acceleration) *
           ramp_up_duration -
       0.5 * problem.max_acceleration_x * ramp_down_duration) /
      problem.max_acceleration_x;
  return ego.speed * ramp_up_duration +
         0.25 * (ego.acceleration + problem.max_acceleration_x) *
             ramp_up_duration * ramp_up_duration +
         ramp_speed * hold_duration +
         0.5 * problem.max_acceleration_x * hold_duration * hold_duration +
         (ramp_speed + problem.max_acceleration_x * hold_duration) *
             ramp_down_duration +
         0.25 * problem.max_acceleration_x * ramp_down_duration *
             ramp_down_duration +
         target_speed * (problem.horizon_duration - ramp_up_duration -
                         hold_duration - ramp_down_duration);
}

// Extrapolate obstacle positions using the measured velocity along one axis.
ArrayXXf PredictObstaclePositions(const ArrayXXf& steps,
                                  const Eigen::ArrayXf& position,
                                  const Eigen::ArrayXf& velocity, float dt) {
  return (steps.colwise() * velocity * dt).colwise() + position;
}

class BphtoPlanner : public rclcpp::Node {
 public:
  BphtoPlanner();

 private:
  void UpdateEgoStateAndPredictions(const States& state);
  void GenerateManeuverGoals();
  void AccumulateTrajectoryCosts();
  float NormalizeTrajectoryCost(int goal, TrajectoryCost cost) const;
  int SelectTrajectory();
  Controls BuildControlCommand(int goal) const;
  void LogPlanningCycle(const Controls& command, double solve_seconds);
  void RunPlanningCycle();

  TrajectoryProblem problem_;
  bphto::BernsteinBasis basis_;
  EgoVehicleState ego_;
  ArrayXXf longitudinal_offsets_, lateral_offsets_, goal_x_, goal_y_;
  ArrayXXf prediction_steps_;
  ArrayXXf candidate_costs_;
  std::array<float, kCostCount> cost_weights_;
  std::array<float, kObstacleCount> safety_margins_;
  float target_speed_ = 0;
  int previous_lateral_target_ = 0;
  float previous_speed_ = 0;
  float previous_yaw_rate_ = 0;
  bool has_new_state_ = false;
  int cycle_ = 0;
  double total_solve_seconds_ = 0;
  double total_speed_ = 0;

  std::ofstream state_log_, trajectory_log_, safety_log_;
  rclcpp::TimerBase::SharedPtr planning_timer_;
  rclcpp::Subscription<States>::SharedPtr state_subscription_;
  rclcpp::Publisher<Controls>::SharedPtr command_publisher_;
};

BphtoPlanner::BphtoPlanner() : Node("bphto_planner") {
  const auto config = YAML::LoadFile("src/bphto/config.yaml");
  const auto scenario_name = config["setting"].as<std::string>();
  const auto scenario = config["configuration"][scenario_name];
  problem_ = LoadPlanningProblem(scenario);
  target_speed_ = scenario["target_speed"].as<float>();
  for (int i = 0; i < kCostCount; ++i) {
    cost_weights_[i] = scenario["weights"][i].as<float>();
  }
  longitudinal_offsets_.resize(problem_.candidate_count, 1);
  lateral_offsets_.resize(problem_.candidate_count, 1);
  for (int i = 0; i < problem_.candidate_count; ++i) {
    longitudinal_offsets_(i) = scenario["longitudinal_offsets"][i].as<float>();
    lateral_offsets_(i) = scenario["lateral_offsets"][i].as<float>();
  }
  candidate_costs_ =
      ArrayXXf::Constant(problem_.candidate_count, kCostCount, -1);

  ArrayXXf times(problem_.horizon_steps, 1);
  times.col(0).setLinSpaced(problem_.horizon_steps, 0,
                            problem_.horizon_duration);
  basis_ = bphto::ComputeBernsteinBasis(times, problem_.horizon_duration,
                                        problem_.horizon_steps);
  InitializeTrajectoryConstraints(basis_, problem_);
  prediction_steps_.resize(kObstacleCount, problem_.horizon_steps);
  for (int i = 0; i < kObstacleCount; ++i) {
    prediction_steps_.row(i).setLinSpaced(problem_.horizon_steps, 0,
                                          problem_.horizon_steps);
  }
  problem_.obstacle_x.resize(kObstacleCount, problem_.horizon_steps);
  problem_.obstacle_y.resize(kObstacleCount, problem_.horizon_steps);

  state_log_ = OpenRunLog(scenario["state_log"].as<std::string>());
  trajectory_log_ = OpenRunLog(scenario["trajectory_log"].as<std::string>());
  safety_log_ = OpenRunLog(scenario["safety_log"].as<std::string>());
  state_subscription_ = create_subscription<States>(
      "ego_vehicle_obs", 10,
      [this](const States& state) { UpdateEgoStateAndPredictions(state); });
  command_publisher_ = create_publisher<Controls>("ego_vehicle_cmds", 10);
  planning_timer_ = create_wall_timer(std::chrono::milliseconds(10),
                                      [this] { RunPlanningCycle(); });
  RCLCPP_INFO(get_logger(), "BPHTO planner ready for scenario %s",
              scenario_name.c_str());
}

void BphtoPlanner::UpdateEgoStateAndPredictions(const States& state) {
  constexpr std::size_t kVehicles = kObstacleCount + 1;
  if (state.x.size() < kVehicles || state.y.size() < kVehicles ||
      state.vx.size() < kVehicles || state.vy.size() < kVehicles ||
      state.psi.empty()) {
    RCLCPP_WARN(get_logger(), "Expected ego state and %d obstacles",
                kObstacleCount);
    return;
  }
  ego_.x = state.x[0];
  ego_.y = state.y[0];
  ego_.speed = std::sqrt(state.vx[0] * state.vx[0] + state.vy[0] * state.vy[0]);
  ego_.heading = state.psi[0];
  ego_.yaw_rate = state.psidot;
  if (cycle_ == 0) {
    previous_speed_ = ego_.speed;
  }

  // Propagate all five obstacles as a batch. Retain the original order of
  // the single-precision products for consistent obstacle predictions.
  Eigen::ArrayXf x(kObstacleCount), y(kObstacleCount);
  Eigen::ArrayXf vx(kObstacleCount), vy(kObstacleCount);
  for (int i = 0; i < kObstacleCount; ++i) {
    x(i) = state.x[i + 1];
    y(i) = state.y[i + 1];
    vx(i) = state.vx[i + 1];
    vy(i) = state.vy[i + 1];
    safety_margins_[i] = std::pow(ego_.x - x(i), 2) / (2.91 * 2.91) +
                         std::pow(ego_.y - y(i), 2) / (2.0 * 2.0) - 1;
  }
  problem_.obstacle_x =
      PredictObstaclePositions(prediction_steps_, x, vx, problem_.time_step);
  problem_.obstacle_y =
      PredictObstaclePositions(prediction_steps_, y, vy, problem_.time_step);
  has_new_state_ = true;
}

void BphtoPlanner::GenerateManeuverGoals() {
  if (target_speed_ - ego_.speed > 0.5f) {
    longitudinal_offsets_.setConstant(
        EstimateLongitudinalReach(problem_, ego_, target_speed_));
  }
  goal_x_ = longitudinal_offsets_ + ego_.x;
  // The lower lanes are closed along the roadwork section.
  problem_.lateral_min = goal_x_(0) >= 148 && goal_x_(0) <= 500 ? 0 : -8;
  goal_y_ = (previous_lateral_target_ + lateral_offsets_)
                .max(problem_.lateral_min)
                .min(problem_.lateral_max);

  const int terminal_step = problem_.horizon_steps - 1;
  for (int i = 0; i < problem_.candidate_count; ++i) {
    for (int j = 0; j < kObstacleCount; ++j) {
      const float x = problem_.obstacle_x(j, terminal_step);
      const float y = problem_.obstacle_y(j, terminal_step);
      const float clearance =
          bphto::EvaluateGoalClearance(goal_x_(i), goal_y_(i), x, y);
      if (clearance < 0) {
        const float shifted_clearance =
            bphto::EvaluateGoalClearance(goal_x_(i) - 5, goal_y_(i), x, y);
        goal_x_(i) -= shifted_clearance > clearance ? 5 : 10;
        break;
      }
    }
  }
}

// Discount future tracking errors in four-sample intervals. The first five
// samples use unit weight. Costs carry over between planning cycles.
void BphtoPlanner::AccumulateTrajectoryCosts() {
  for (int i = 0; i < problem_.candidate_count; ++i) {
    for (int j = 1; j < problem_.horizon_steps; ++j) {
      const double weight = j <= 5 ? 1.0 : std::exp(-(j - 5) / 4);
      candidate_costs_(i, kSpeedTracking) +=
          weight * std::abs(problem_.speed(i, j) - target_speed_);
      candidate_costs_(i, kLongitudinalJerk) +=
          weight * std::abs(problem_.jerk_x(i, j));
      candidate_costs_(i, kLateralError) +=
          weight * std::abs(problem_.y(i, j) - goal_y_(i));
    }
    candidate_costs_(i, kObstacleResidual) =
        problem_.obstacle_residuals.row(i).matrix().norm();
  }
}

float BphtoPlanner::NormalizeTrajectoryCost(int goal,
                                            TrajectoryCost cost) const {
  const auto values = candidate_costs_.col(cost);
  const float minimum = values.minCoeff();
  const float range = values.maxCoeff() - minimum;
  // A tied criterion has no influence on which goal wins.
  return range == 0 ? 0 : (values(goal) - minimum) / range;
}

int BphtoPlanner::SelectTrajectory() {
  AccumulateTrajectoryCosts();
  const bool maintain_lateral_target =
      std::abs(ego_.heading) > kLaneHoldHeadingThreshold && cycle_ > 1;
  float best_cost = std::numeric_limits<float>::infinity();
  int best_candidate = 0;
  for (int i = 0; i < problem_.candidate_count; ++i) {
    const float lateral_change =
        std::abs(goal_y_(i) - previous_lateral_target_);
    float cost;
    if (maintain_lateral_target) {
      candidate_costs_(i, kLateralError) = lateral_change;
      cost = lateral_change;
    } else {
      const float speed = NormalizeTrajectoryCost(i, kSpeedTracking);
      const float jerk = NormalizeTrajectoryCost(i, kLongitudinalJerk);
      const float lateral = NormalizeTrajectoryCost(i, kLateralError);
      const float safety = NormalizeTrajectoryCost(i, kObstacleResidual);
      // Preserve the original sequential scoring order. The updated value
      // also participates in speed normalization for subsequent candidates.
      candidate_costs_(i, kSpeedTracking) = lateral_change / 8;
      cost = cost_weights_[kSpeedTracking] * speed +
             cost_weights_[kLongitudinalJerk] * jerk +
             cost_weights_[kLateralError] * lateral +
             cost_weights_[kObstacleResidual] * safety + 20 * safety;
    }
    if (cost < best_cost) {
      best_candidate = i;
      best_cost = cost;
    }
  }
  return best_candidate;
}

Controls BphtoPlanner::BuildControlCommand(int goal) const {
  Controls command;
  command.index = goal;
  command.goals = problem_.candidate_count;
  command.v = problem_.speed(goal, kControlSample);
  command.w = problem_.yaw_rate(goal, kControlSample);
  command.jx = problem_.jerk_x(goal, kControlSample);
  command.jy = problem_.jerk_y(goal, kControlSample);

  // The simulator expects each candidate's complete horizon, in goal order.
  command.batch.poses.reserve(problem_.candidate_count *
                              problem_.horizon_steps);
  for (int i = 0; i < problem_.candidate_count; ++i) {
    for (int j = 0; j < problem_.horizon_steps; ++j) {
      geometry_msgs::msg::Pose pose;
      pose.position.x = problem_.x(i, j);
      pose.position.y = problem_.y(i, j);
      command.batch.poses.push_back(pose);
    }
  }
  return command;
}

void BphtoPlanner::LogPlanningCycle(const Controls& command,
                                    double solve_seconds) {
  const int goal = command.index;
  // Preserve the archived column order, including the two speed columns.
  state_log_ << ego_.x << ' ' << ego_.y << ' ' << ego_.heading << ' '
             << command.v << ' ' << command.v << ' ' << command.w << ' '
             << (command.v - previous_speed_) / problem_.time_step << ' '
             << (command.w - previous_yaw_rate_) / problem_.time_step << ' '
             << ego_.acceleration << ' '
             << problem_.acceleration_y(goal, kControlSample) << ' '
             << command.jx << ' ' << command.jy << ' ' << solve_seconds << ' '
             << cycle_ << ' ' << goal << '\t' << previous_lateral_target_
             << std::endl;
  for (float barrier : safety_margins_) {
    safety_log_ << barrier << ' ';
  }
  safety_log_ << cycle_ + 1 << " 0" << std::endl;

  for (int j = 0; j < problem_.horizon_steps; ++j) {
    trajectory_log_ << problem_.x(goal, j) << '\t' << problem_.y(goal, j)
                    << '\t' << problem_.speed(goal, j) << '\t'
                    << problem_.acceleration_x(goal, j) << '\t'
                    << problem_.acceleration_y(goal, j) << '\t'
                    << problem_.jerk_x(goal, j) << '\t'
                    << problem_.jerk_y(goal, j) << '\n';
  }
  trajectory_log_.flush();
}

void BphtoPlanner::RunPlanningCycle() {
  if (!has_new_state_) {
    return;
  }
  has_new_state_ = false;
  GenerateManeuverGoals();
  const std::clock_t solve_start = std::clock();
  problem_ = bphto::OptimizeTrajectoryBatch(
      std::move(problem_), basis_, goal_x_, goal_y_, ego_.x, ego_.y, ego_.speed,
      ego_.heading, ego_.yaw_rate);
  const double solve_seconds =
      static_cast<double>(std::clock() - solve_start) / CLOCKS_PER_SEC;

  const int goal = SelectTrajectory();
  const auto command = BuildControlCommand(goal);
  previous_lateral_target_ = static_cast<int>(goal_y_(goal));
  ego_.acceleration = problem_.acceleration_x(goal, kControlSample);
  ++cycle_;
  LogPlanningCycle(command, solve_seconds);
  previous_speed_ = command.v;
  previous_yaw_rate_ = command.w;
  total_speed_ += command.v;
  total_solve_seconds_ += solve_seconds;
  RCLCPP_INFO(get_logger(),
              "Mean solver CPU time %.6f s, mean speed command %.3f m/s",
              total_solve_seconds_ / cycle_, total_speed_ / cycle_);
  command_publisher_->publish(command);
}

}  // namespace

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BphtoPlanner>());
  rclcpp::shutdown();
  return 0;
}
