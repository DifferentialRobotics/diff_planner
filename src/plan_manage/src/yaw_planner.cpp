#include <plan_manage/yaw_planner.h>

#include <algorithm>
#include <cmath>

namespace diff_planner
{

  double YawPlanner::unwrapNear(const double reference, double yaw)
  {
    if (!std::isfinite(yaw))
      return reference;
    while (yaw - reference > M_PI)
      yaw -= 2.0 * M_PI;
    while (yaw - reference < -M_PI)
      yaw += 2.0 * M_PI;
    return yaw;
  }

  double YawPlanner::sampleTangentYaw(const poly_traj::Trajectory &traj, const double t,
                                      const double fallback_yaw) const
  {
    const double duration = traj.getTotalDuration();
    constexpr double kDiffTime = 0.25;
    const double t0 = std::max(0.0, std::min(duration, t - kDiffTime));
    const double t1 = std::max(0.0, std::min(duration, t + kDiffTime));
    const Eigen::Vector3d direction = traj.getPos(t1) - traj.getPos(t0);
    if (direction.head<2>().norm() < 0.05)
      return fallback_yaw;
    return unwrapNear(fallback_yaw, std::atan2(direction.y(), direction.x()));
  }

  void YawPlanner::allocateTimes(const double duration, const double planning_yaw_rate,
                                 const double side_time_scale, Eigen::VectorXd &times) const
  {
    if (duration <= 1e-6)
    {
      times.resize(1);
      times(0) = 1e-3;
      return;
    }

    const double interpolation_dt = M_PI / std::max(planning_yaw_rate, 1e-3);
    const double side_dt = side_time_scale * interpolation_dt;
    if (duration <= 2.0 * side_dt)
    {
      times.resize(1);
      times(0) = duration;
      return;
    }

    constexpr int kMaxPieces = 256;
    const double middle_duration = duration - 2.0 * side_dt;
    const int middle_pieces = std::max(
        1, std::min(kMaxPieces - 2,
                    static_cast<int>(std::ceil(middle_duration / interpolation_dt))));
    times.resize(middle_pieces + 2);
    times(0) = side_dt;
    times(times.size() - 1) = side_dt;
    for (int i = 0; i < middle_pieces; ++i)
      times(i + 1) = middle_duration / middle_pieces;

    if (times.size() == 3 && times(1) < times(0) / 3.0)
    {
      times.resize(2);
      times.setConstant(duration / 2.0);
    }
  }

  void YawPlanner::allocateWaypoints(const Problem &problem, const Eigen::VectorXd &times,
                                     const double planning_yaw_rate,
                                     Eigen::MatrixXd &waypoints, double &tail_yaw) const
  {
    const int piece_num = times.size();
    waypoints.setZero(3, std::max(0, piece_num - 1));

    double elapsed = 0.0;
    double last_yaw = problem.head_state(0);
    for (int i = 0; i < piece_num; ++i)
    {
      elapsed += times(i);
      const double desired_yaw = sampleTangentYaw(problem.pos_traj, elapsed, last_yaw);
      const double delta = unwrapNear(last_yaw, desired_yaw) - last_yaw;
      const double max_delta = planning_yaw_rate * times(i);
      const double step = std::copysign(std::min(std::abs(delta), max_delta), delta);
      last_yaw += step;
      if (i < piece_num - 1)
        waypoints(0, i) = last_yaw;
    }
    tail_yaw = last_yaw;
    if (problem.use_terminal_yaw)
    {
      // Preserve tangent tracking at the front. Reserve the final three
      // segments for the requested yaw, expanding backward when needed.
      int split = std::max(0, piece_num - 3);
      while (split > 0)
      {
        const double from = waypoints(0, split - 1);
        const double remaining = times.tail(piece_num - split).sum();
        if (std::abs(unwrapNear(from, problem.terminal_yaw) - from) <=
            planning_yaw_rate * remaining)
          break;
        --split;
      }
      const double from = split > 0 ? waypoints(0, split - 1) : problem.head_state(0);
      const double remaining = times.tail(piece_num - split).sum();
      const double delta = unwrapNear(from, problem.terminal_yaw) - from;
      const double reachable_delta = std::copysign(
          std::min(std::abs(delta), planning_yaw_rate * remaining), delta);
      double tail_elapsed = 0.0;
      for (int i = split; i < piece_num - 1; ++i)
      {
        tail_elapsed += times(i);
        waypoints(0, i) = from + reachable_delta * tail_elapsed / remaining;
      }
      tail_yaw = from + reachable_delta;
    }
  }

  double YawPlanner::maxAbsYawRate(const poly_traj::Trajectory &traj) const
  {
    const double duration = traj.getTotalDuration();
    if (duration <= 0.0)
      return 0.0;
    const int sample_num = std::max(2, std::min(5000, static_cast<int>(std::ceil(duration / 0.01))));
    double max_rate = 0.0;
    for (int i = 0; i <= sample_num; ++i)
    {
      const double t = duration * static_cast<double>(i) / sample_num;
      max_rate = std::max(max_rate, std::abs(traj.getVel(t)(0)));
    }
    return max_rate;
  }

  bool YawPlanner::solve(const Problem &problem, poly_traj::Trajectory &yaw_traj) const
  {
    yaw_traj.clear();
    if (problem.pos_traj.getPieceNum() <= 0 || !problem.head_state.allFinite() ||
        !std::isfinite(problem.max_yaw_rate) || problem.max_yaw_rate <= 0.0 ||
        (problem.use_terminal_yaw && !std::isfinite(problem.terminal_yaw)))
      return false;

    const double duration = problem.pos_traj.getTotalDuration();
    if (!std::isfinite(duration) || duration <= 1e-6)
      return false;
    const double max_yaw_rate = std::max(problem.max_yaw_rate, 1e-3);
    double planning_yaw_rate = max_yaw_rate;
    double side_time_scale = 1.0;

    constexpr int kMaxRefineIterations = 10;
    constexpr double kRateTolerance = 1e-4;
    for (int iteration = 0; iteration < kMaxRefineIterations; ++iteration)
    {
      Eigen::VectorXd times;
      allocateTimes(duration, planning_yaw_rate, side_time_scale, times);

      Eigen::MatrixXd waypoints;
      double tail_yaw = problem.head_state(0);
      allocateWaypoints(problem, times, planning_yaw_rate, waypoints, tail_yaw);

      Eigen::Matrix3d head_state = Eigen::Matrix3d::Zero();
      Eigen::Matrix3d tail_state = Eigen::Matrix3d::Zero();
      head_state(0, 0) = problem.head_state(0);
      head_state(0, 1) = problem.head_state(1);
      head_state(0, 2) = problem.head_state(2);
      tail_state(0, 0) = tail_yaw;

      poly_traj::MinJerkOpt min_jerk;
      min_jerk.reset(head_state, tail_state, times.size());
      min_jerk.generate(waypoints, times);
      yaw_traj = min_jerk.getTraj();

      const double actual_max_rate = maxAbsYawRate(yaw_traj);
      if (std::isfinite(actual_max_rate) &&
          actual_max_rate <= max_yaw_rate + kRateTolerance)
      {
        if (iteration > 0)
          ROS_INFO("[YawPlanner] converged after %d refinements, max yaw rate %.3f rad/s",
                   iteration, actual_max_rate);
        return true;
      }

      const double ratio = max_yaw_rate / std::max(actual_max_rate, 1e-3);
      planning_yaw_rate = std::max(max_yaw_rate * 0.05,
                                   std::min(max_yaw_rate, planning_yaw_rate * ratio * 0.95));
      side_time_scale = std::min(2.0, side_time_scale / std::max(ratio * 0.95, 0.1));
    }

    // Never publish the last over-limit candidate. Keep yaw fixed during the
    // position trajectory; the final requested yaw is still owned by the FSM.
    yaw_traj.clear();
    poly_traj::CoefficientMat coefficients = poly_traj::CoefficientMat::Zero();
    coefficients(0, 5) = problem.head_state(0);
    yaw_traj.emplace_back(duration, coefficients);
    ROS_WARN("[YawPlanner] yaw rate refinement failed; hold yaw and finish at rest");
    return true;
  }

} // namespace diff_planner
