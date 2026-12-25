#include <iostream>
#include <limits>
#include <plan_manage/path_process.hpp>
#include <path_searching/path_search.h>
#include <corridor_gen/corridor_generator.h>
#include <corridor_gen/geometry_utils.h>
#include <plan_manage/planner_manager.h>
#include <thread>
#include "visualization_msgs/Marker.h" // zx-todo

namespace diff_planner
{
  namespace
  {
    double angularDistance(const double lhs, const double rhs)
    {
      return std::abs(std::atan2(std::sin(lhs - rhs), std::cos(lhs - rhs)));
    }
  } // namespace

  // SECTION interfaces for setup and query

  DiffPlannerManager::DiffPlannerManager() {}

  DiffPlannerManager::~DiffPlannerManager() { std::cout << "des manager" << std::endl; }

  void DiffPlannerManager::initPlanModules(ros::NodeHandle &nh, PlanningVisualization::Ptr vis)
  {
    /* read algorithm parameters */

    nh.param("manager/max_vel", pp_.max_vel_, -1.0);
    nh.param("manager/max_acc", pp_.max_acc_, -1.0);
    nh.param("manager/max_yaw_rate", pp_.max_yaw_rate_, 3.14);
    nh.param("manager/touch_goal_dist", pp_.touch_goal_dist_, 0.5);
    nh.param("manager/executable_endpoint_tolerance", pp_.executable_endpoint_tolerance_, 0.05);
    nh.param("manager/terminal_yaw_tolerance", pp_.terminal_yaw_tolerance_, 0.05);
    nh.param("manager/feasibility_tolerance", pp_.feasibility_tolerance_, 0.0);
    nh.param("manager/polyTraj_piece_length", pp_.polyTraj_piece_length, -1.0);
    nh.param("manager/planning_horizon", pp_.planning_horizon_, 5.0);
    nh.param("manager/use_multitopology_trajs", pp_.use_multitopology_trajs, false);
    nh.param("manager/drone_id", pp_.drone_id, -1);
    nh.param("manager/drone_obs_radius", pp_.drone_obs_radius, -1.0);
    nh.param("manager/avoid_unknown_path_length", pp_.avoid_unknown_path_length, -1.0);
    nh.param("manager/path_warmup_length", pp_.path_warmup_length, -1.0);
    nh.param("manager/corridor_bound_dis", pp_.corridor_bound_dis, 2.0);
    nh.param("manager/corridor_seed_line_max_length", pp_.corridor_seed_line_max_length, 5.0);
    nh.param("manager/corridor_iris_iter_num", pp_.corridor_iris_iter_num, 2);
    nh.param("manager/use_corridor_unknown_avoid", pp_.use_corridor_unknown_avoid, false);
    nh.param("manager/use_unknown", pp_.use_unknown, false);
    nh.param("manager/replan_forward_dt", pp_.replan_forward_dt_, 0.1);
    nh.param("manager/local_target_free_snap_max_dist", pp_.local_target_free_snap_max_dist_, 2.0);

    pp_.touch_goal_dist_ = std::max(0.0, pp_.touch_goal_dist_);
    pp_.executable_endpoint_tolerance_ =
        std::max(0.0, pp_.executable_endpoint_tolerance_);
    pp_.terminal_yaw_tolerance_ = std::max(0.0, pp_.terminal_yaw_tolerance_);

    grid_map_.reset(new GridMap);
    grid_map_->initMap(nh);

    path_searcher_.initGridMap(grid_map_, 100000);

    const double map_resolution = grid_map_->getResolution();
    const int neighbor_step = std::max(1, static_cast<int>(std::ceil(pp_.drone_obs_radius / map_resolution)));
    std::vector<Eigen::Vector3i> seed_line_neighbor;
    for (int x = -neighbor_step; x <= neighbor_step; ++x)
      for (int y = -neighbor_step; y <= neighbor_step; ++y)
        for (int z = -neighbor_step; z <= neighbor_step; ++z)
          if (x * x + y * y + z * z <= neighbor_step * neighbor_step)
            seed_line_neighbor.emplace_back(x, y, z);

    corridor_gen_.reset(new corridor_gen::CorridorGenerator(
        grid_map_, pp_.corridor_bound_dis, pp_.corridor_seed_line_max_length, map_resolution,
        pp_.drone_obs_radius, pp_.corridor_iris_iter_num, pp_.use_unknown));
    corridor_gen_->SetLineNeighborList(seed_line_neighbor);

    ploy_traj_opt_.reset(new PolyTrajOptimizer);
    ploy_traj_opt_->setParam(nh);
    ploy_traj_opt_->setEnvironment(grid_map_);

    visualization_ = vis;

    ploy_traj_opt_->setSwarmTrajs(&traj_.swarm_traj);
    ploy_traj_opt_->setDroneId(pp_.drone_id);
  }

  bool DiffPlannerManager::reboundReplan(
      const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel,
      const Eigen::Vector3d &start_acc, const Eigen::Vector3d &local_target_pt,
      const Eigen::Vector3d &local_target_vel, const bool flag_polyInit,
      const bool flag_randomPolyTraj, const bool catch_goal,
      const Eigen::Vector3d &start_yaw_state,
      const bool terminal_yaw_valid,
      const double terminal_yaw)
  {
    current_yaw_state_ = start_yaw_state;
    current_terminal_yaw_valid_ = terminal_yaw_valid;
    current_terminal_yaw_ = terminal_yaw;
    if (flag_polyInit) {
      keep_last_traj_ = false;
      touch_goal_ = false;
    }
    if (keep_last_traj_) {
      ROS_INFO("[reboundReplan] touch goal");
      return true;
    }

    ros::Time t_start = ros::Time::now();
    ros::Duration t_init, t_opt;

    static int count = 0;
    cout << "\033[47;30m\n[" << t_start << "] Drone " << pp_.drone_id << " Replan " << count++ << "\033[0m" << endl;
    ROS_INFO("start: [%f, %f, %f], [%f, %f, %f]\nlocal_target: [%f, %f, %f], [%f, %f, %f]",
             start_pt.x(), start_pt.y(), start_pt.z(), start_vel.x(), start_vel.y(), start_vel.z(),
             local_target_pt.x(), local_target_pt.y(), local_target_pt.z(),
             local_target_vel.x(), local_target_vel.y(), local_target_vel.z());
    // cout.precision(3);
    // cout << "start: " << start_pt.transpose() << ", " << start_vel.transpose() << "\ngoal:" << local_target_pt.transpose() << ", " << local_target_vel.transpose()
    //      << endl;
    // if ((start_pt - local_target_pt).norm() < 0.2)
    //   cout << "Close to goal" << endl;

    /*** STEP 1: INIT ***/
    ROS_INFO("reboundReplan1");
    ploy_traj_opt_->setIfTouchGoal(catch_goal);
    double ts = pp_.polyTraj_piece_length / pp_.max_vel_;
    ROS_INFO("reboundReplan2");
    poly_traj::MinJerkOpt initMJO;
    if (pp_.use_corridor_unknown_avoid) {
      if (!computeInitStateWithPolySearch(start_pt, start_vel, start_acc, local_target_pt, local_target_vel,
                          flag_polyInit, ts, initMJO))
      {
        ROS_INFO("reboundReplan3.1");
        return false;
      }
    } else {
      if (!computeInitState(start_pt, start_vel, start_acc, local_target_pt, local_target_vel,
                            flag_polyInit, flag_randomPolyTraj, ts, initMJO))
      {
        ROS_INFO("reboundReplan3.2");
        return false;
      }
    }

    // if (!computeInitState(start_pt, start_vel, start_acc, local_target_pt, local_target_vel,
    //                       flag_polyInit, flag_randomPolyTraj, ts, initMJO))
    // {
    //   return false;
    // }
    ROS_INFO("reboundReplan4");
    Eigen::MatrixXd cstr_pts = initMJO.getInitConstraintPoints(ploy_traj_opt_->get_cps_num_prePiece_());
    vector<std::pair<int, int>> segments;
    if (ploy_traj_opt_->finelyCheckAndSetConstraintPoints(segments, initMJO, true) == PolyTrajOptimizer::CHK_RET::ERR)
    {
      ROS_INFO("reboundReplan5");
      return false;
    }
    ROS_INFO("reboundReplan6");
    t_init = ros::Time::now() - t_start;

    std::vector<Eigen::Vector3d> point_set;
    for (int i = 0; i < cstr_pts.cols(); ++i)
      point_set.push_back(cstr_pts.col(i));
    visualization_->displayInitPathList(point_set, 0.2, 0);
    ROS_INFO("reboundReplan7");
    t_start = ros::Time::now();

    /*** STEP 2: OPTIMIZE ***/
    bool flag_success = false;
    vector<vector<Eigen::Vector3d>> vis_trajs;
    poly_traj::MinJerkOpt best_MJO;

    // ROS_ERROR("BBBB");

    if (pp_.use_multitopology_trajs)
    {
      ROS_INFO("reboundReplan8");
      std::vector<ConstraintPoints> trajs = ploy_traj_opt_->distinctiveTrajs(segments);
      Eigen::VectorXi success = Eigen::VectorXi::Zero(trajs.size());
      poly_traj::Trajectory initTraj = initMJO.getTraj();
      int PN = initTraj.getPieceNum();
      Eigen::MatrixXd all_pos = initTraj.getPositions();
      Eigen::MatrixXd innerPts = all_pos.block(0, 1, 3, PN - 1);
      Eigen::Matrix<double, 3, 3> headState, tailState;
      headState << initTraj.getJuncPos(0), initTraj.getJuncVel(0), initTraj.getJuncAcc(0);
      tailState << initTraj.getJuncPos(PN), initTraj.getJuncVel(PN), initTraj.getJuncAcc(PN);
      double final_cost, min_cost = 999999.0;
      ROS_INFO("reboundReplan8.1");
      for (int i = trajs.size() - 1; i >= 0; i--)
      {
        ploy_traj_opt_->setConstraintPoints(trajs[i]);
        ploy_traj_opt_->setUseMultitopologyTrajs(true);
        if (ploy_traj_opt_->optimizeTrajectory(headState, tailState,
                                               innerPts, initTraj.getDurations(), final_cost))
        {
          success[i] = true;

          if (final_cost < min_cost)
          {
            min_cost = final_cost;
            best_MJO = ploy_traj_opt_->getMinJerkOpt();
            flag_success = true;
          }

          // visualization
          Eigen::MatrixXd ctrl_pts_temp = ploy_traj_opt_->getMinJerkOpt().getInitConstraintPoints(ploy_traj_opt_->get_cps_num_prePiece_());
          std::vector<Eigen::Vector3d> point_set;
          for (int j = 0; j < ctrl_pts_temp.cols(); j++)
          {
            point_set.push_back(ctrl_pts_temp.col(j));
          }
          vis_trajs.push_back(point_set);
        }
      }
      ROS_INFO("reboundReplan8.2");
      t_opt = ros::Time::now() - t_start;

      if (trajs.size() > 1)
      {
        cout << "\033[1;33m"
             << "multi-trajs=" << trajs.size() << ",\033[1;0m"
             << " Success:fail=" << success.sum() << ":" << success.size() - success.sum() << endl;
      }

      visualization_->displayMultiOptimalPathList(vis_trajs, 0.1); // This visuallization will take up several milliseconds.
    }
    else
    {
      ROS_INFO("reboundReplan9");
      poly_traj::Trajectory initTraj = initMJO.getTraj();
      int PN = initTraj.getPieceNum();
      Eigen::MatrixXd all_pos = initTraj.getPositions();
      Eigen::MatrixXd innerPts = all_pos.block(0, 1, 3, PN - 1);
      Eigen::Matrix<double, 3, 3> headState, tailState;
      headState << initTraj.getJuncPos(0), initTraj.getJuncVel(0), initTraj.getJuncAcc(0);
      tailState << initTraj.getJuncPos(PN), initTraj.getJuncVel(PN), initTraj.getJuncAcc(PN);
      double final_cost;
      flag_success = ploy_traj_opt_->optimizeTrajectory(headState, tailState,
                                                        innerPts, initTraj.getDurations(), final_cost);
      best_MJO = ploy_traj_opt_->getMinJerkOpt();

      t_opt = ros::Time::now() - t_start;
    }

    /*** STEP 3: Store and display results ***/
    cout << "Success=" << (flag_success ? "yes" : "no") << endl;

    cstr_pts = best_MJO.getInitConstraintPoints(ploy_traj_opt_->get_cps_num_prePiece_());
    const poly_traj::Trajectory opt_traj = best_MJO.getTraj();
    std::vector<Eigen::Vector3d> junc_pts;
    junc_pts.reserve(opt_traj.getPieceNum() + 1);
    for (int i = 0; i <= opt_traj.getPieceNum(); ++i)
      junc_pts.push_back(opt_traj.getJuncPos(i));
    visualization_->displayOptResult(cstr_pts, junc_pts, flag_success, 0);

    if (flag_success)
    {
      static double sum_time = 0;
      static int count_success = 0;
      sum_time += (t_init + t_opt).toSec();
      count_success++;
      printf("Time:\033[42m%.3fms,\033[0m init:%.3fms, optimize:%.3fms, avg=%.3fms\n",
             (t_init + t_opt).toSec() * 1000, t_init.toSec() * 1000, t_opt.toSec() * 1000, sum_time / count_success * 1000);
      // cout << "total time:\033[42m" << (t_init + t_opt).toSec()
      //      << "\033[0m,init:" << t_init.toSec()
      //      << ",optimize:" << t_opt.toSec()
      //      << ",avg_time=" << sum_time / count_success << endl;
      if (replan_stitch_.enable)
      {
        const double replan_total_t = ros::Time::now().toSec() - replan_stitch_.replan_start_WT;
        if (replan_total_t > pp_.replan_forward_dt_)
        {
          ROS_WARN("[DiffPlanner] Replan overtime (%.3fs > %.3fs), reject trajectory.",
                   replan_total_t, pp_.replan_forward_dt_);
          continous_failures_count_++;
          return false;
        }
      }
      if (!setLocalTrajFromOpt(best_MJO, catch_goal))
      {
        ROS_ERROR("[DiffPlanner] Failed to commit optimized position/yaw trajectory.");
        clearReplanStitch();
        continous_failures_count_++;
        return false;
      }

      // Only latch a final trajectory that the server can execute completely.
      // Checking the optimized trajectory's mathematical endpoint alone is not
      // sufficient: the safe executable prefix may end before that endpoint.
      constexpr double kDurationTolerance = 1e-5;
      const LocalTrajData &pos_data = traj_.local_traj;
      const LocalTrajData &yaw_data = traj_.yaw_traj;
      const bool full_traj_executable =
          std::abs(pos_data.traj_timeout - pos_data.duration) <= kDurationTolerance;
      const double executable_t = std::min(pos_data.traj_timeout, pos_data.duration);
      const Eigen::Vector3d executable_end = pos_data.traj.getPos(executable_t);
      const double endpoint_error = (executable_end - local_target_pt).norm();
      const double remaining_distance =
          (opt_traj.getPos(0.0) - local_target_pt).norm();

      double terminal_yaw_error = 0.0;
      if (current_terminal_yaw_valid_)
      {
        const bool yaw_covers_executable_end =
            yaw_data.traj.getPieceNum() > 0 &&
            yaw_data.duration + kDurationTolerance >= executable_t;
        if (yaw_covers_executable_end)
        {
          const double executable_end_yaw = yaw_data.traj.getPos(executable_t)(0);
          terminal_yaw_error = angularDistance(executable_end_yaw, current_terminal_yaw_);
        }
        else
        {
          terminal_yaw_error = std::numeric_limits<double>::infinity();
        }
      }

      const bool latch_candidate = catch_goal && touch_goal_;
      // A rate-limited terminal yaw may intentionally leave a residual angle.
      // Latch the complete position trajectory; the FSM finishes yaw at rest.
      const bool should_keep_last = latch_candidate &&
                                    full_traj_executable &&
                                    remaining_distance <= pp_.touch_goal_dist_ &&
                                    endpoint_error <= pp_.executable_endpoint_tolerance_;
      keep_last_traj_ = should_keep_last;

      if (latch_candidate)
      {
        ROS_INFO("[DiffPlanner] final trajectory latch: keep=%d, full=%d "
                 "(timeout %.3f/%.3f), remaining=%.3fm/%.3fm, "
                 "endpoint_error=%.4fm/%.4fm, terminal_yaw_applied=%d, yaw_error=%.3frad/%.3frad",
                 static_cast<int>(should_keep_last), static_cast<int>(full_traj_executable),
                 pos_data.traj_timeout, pos_data.duration, remaining_distance,
                 pp_.touch_goal_dist_, endpoint_error, pp_.executable_endpoint_tolerance_,
                 static_cast<int>(current_traj_uses_terminal_yaw_), terminal_yaw_error,
                 pp_.terminal_yaw_tolerance_);
      }

      continous_failures_count_ = 0;
    }
    else
    {
      continous_failures_count_++;
    }

    return flag_success;
  }

  bool DiffPlannerManager::computeInitStateWithPolySearch(
      const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
      const Eigen::Vector3d &local_target_pt, const Eigen::Vector3d &local_target_vel,
      const bool flag_polyInit, const double &ts,
      poly_traj::MinJerkOpt &initMJO)
  {
    static bool flag_first_call = true;

    double warm_path_end_vel{0.0};
    bool cal_a_star_no_corridor_path = true;
    bool cal_tail_segment_path = true;

    // Eigen::Matrix3d pos_init_state, pos_fina_state;
    std::vector<Eigen::Vector3d> warmup_path;
    std::vector<double> warmup_stamp;
    double warmup_arc_len = 0.0;
    double pm_total_dis = 0.0;
    double pm_v0 = 0.0;
    bool use_warmup_time_alloc = false;
    double map_resolution = grid_map_->getResolution();
    int reserve_size = pp_.planning_horizon_ / map_resolution * 1.2;
    warmup_path.reserve(reserve_size);
    warmup_stamp.reserve(reserve_size);
    const double replan_process_start_WT = ros::Time::now().toSec();
    double replan_process_start_TT, replan_state_TT;
    double passed_t_on_lctraj = 0.0;
    double t_to_lc_end = 0.0;
    ROS_INFO("computeInitStateWithPolySearch1");

    if (flag_first_call || flag_polyInit) /*** case 1: polynomial initialization ***/
    {
      ROS_INFO("computeInitStateWithPolySearch2");
      flag_first_call = false;
    }
    else /*** case 2: initialize from previous optimal trajectory ***/
    {
      ROS_INFO("computeInitStateWithPolySearch3");
      // 考虑只让当前时刻在正常轨迹内时才往下做
      if (traj_.global_traj.last_glb_t_of_lc_tgt < 0.0)
      {
        ROS_ERROR("You are initialzing a trajectory from a previous optimal trajectory, but no previous trajectories up to now.");
        return false;
      }

      /* ------------------热启动------------------ */
      passed_t_on_lctraj = getReplanPassedTimeOnLocalTraj();
      t_to_lc_end = traj_.local_traj.duration - passed_t_on_lctraj;
      if (t_to_lc_end < 0)
      {
        ROS_INFO("t_to_lc_end < 0, exit and wait for another call.");
        return false;
      }

      double eval_t = passed_t_on_lctraj;
      const auto &guide_pos_traj = traj_.local_traj.traj;
      double guide_pos_traj_total_time = guide_pos_traj.getTotalDuration();
      double sample_traj_dt = map_resolution / pp_.max_vel_;

      std::vector<std::pair<double, Eigen::Vector3d>> last_local_traj_time_pos;
      std::vector<double> last_local_traj_vel;
      Eigen::Vector3d temp_pt, last_sample_pt;
      last_sample_pt = guide_pos_traj.getPos(eval_t);
      eval_t += sample_traj_dt;
      const bool limit_warmup_len = pp_.path_warmup_length > 1e-3;//2.0
      double warmup_arc = 0.0;
      Eigen::Vector3d prev_warmup_pt = start_pt;
      ROS_INFO("computeInitStateWithPolySearch4");
      for (; eval_t < guide_pos_traj_total_time; eval_t += sample_traj_dt) {
        temp_pt = guide_pos_traj.getPos(eval_t);
        if ((temp_pt - last_sample_pt).norm() < map_resolution * 0.5) {
          ROS_INFO("(temp_pt - last_sample_pt).norm(): %f, map_resolution * 0.8: %f, temp_pt: [%f, %f, %f], last_sample_pt: [%f, %f, %f], eval_t: %f", 
                    (temp_pt - last_sample_pt).norm(), map_resolution * 0.8, temp_pt.x(), temp_pt.y(), temp_pt.z(), last_sample_pt.x(), last_sample_pt.y(), last_sample_pt.z(), eval_t);
          continue;
        }
        if (grid_map_->getInflateOccupancyWithAllUnknownBigger(temp_pt)) {
          ROS_INFO("temp_pt in inflateOccupancy or unknown, stop searching local traj, temp_pt: [%f, %f, %f]", temp_pt.x(), temp_pt.y(), temp_pt.z());
          break;
        }
        const double seg_len = (temp_pt - prev_warmup_pt).norm();
        if (limit_warmup_len && warmup_arc + seg_len > pp_.path_warmup_length + 1e-6) {
          ROS_INFO("warmup arc length would exceed %.3f, stop sampling at [%f, %f, %f]",
                   pp_.path_warmup_length, temp_pt.x(), temp_pt.y(), temp_pt.z());
          break;
        }
        last_local_traj_time_pos.emplace_back(eval_t, temp_pt);
        last_local_traj_vel.emplace_back(guide_pos_traj.getVel(eval_t).norm());
        warmup_arc += seg_len;
        prev_warmup_pt = temp_pt;
        last_sample_pt = temp_pt;
      }
      ROS_INFO("computeInitStateWithPolySearch5");
      ROS_INFO("last_local_traj_time_pos.size(): %lu", last_local_traj_time_pos.size());
      const auto hasObstacleInOneGridSphericalNeighborhood =
          [this](const Eigen::Vector3d &pt) -> bool {
        const Eigen::Vector3i center_id = grid_map_->pos2GlobalIdx(pt);
        constexpr int inf_step = 1;
        for (int dx = -inf_step; dx <= inf_step; ++dx)
          for (int dy = -inf_step; dy <= inf_step; ++dy)
            for (int dz = -inf_step; dz <= inf_step; ++dz)
            {
              if (inf_step > 1 && dx * dx + dy * dy + dz * dz > inf_step * inf_step)
                continue;
              const Eigen::Vector3d q_pos =
                  grid_map_->globalIdx2Pos(center_id + Eigen::Vector3i(dx, dy, dz));
              if (grid_map_->getInflateOccupancyWithAllUnknownInfBigger(q_pos))
                return true;
            }
        return false;
      };
      if (!last_local_traj_time_pos.empty())
      {
        // 弧长已在采样阶段限制；此处只处理更严的 1-grid 膨胀邻域碰撞
        while (!last_local_traj_time_pos.empty() &&
               hasObstacleInOneGridSphericalNeighborhood(last_local_traj_time_pos.back().second))
        {
          const Eigen::Vector3d &tail_pt = last_local_traj_time_pos.back().second;
          ROS_INFO("warmup tail blocked in 1-grid neighborhood, drop point: [%f, %f, %f]",
                   tail_pt.x(), tail_pt.y(), tail_pt.z());
          last_local_traj_time_pos.pop_back();
          last_local_traj_vel.pop_back();
        }

        // while (!last_local_traj_time_pos.empty() &&
        //        hasObstacleInOneGridSphericalNeighborhood(last_local_traj_time_pos.front().second))
        // {
        //   const Eigen::Vector3d &front_pt = last_local_traj_time_pos.front().second;
        //   ROS_INFO("warmup head blocked in 1-grid neighborhood, drop point: [%f, %f, %f]",
        //            front_pt.x(), front_pt.y(), front_pt.z());
        //   last_local_traj_time_pos.erase(last_local_traj_time_pos.begin());
        //   last_local_traj_vel.erase(last_local_traj_vel.begin());
        // }

        if (last_local_traj_time_pos.empty())
          ROS_WARN("[DiffPlanner] no valid warmup traj points after trim");
      }
      ROS_INFO("computeInitStateWithPolySearch6");
      warmup_stamp.clear();
      warmup_path.clear();
      if (!last_local_traj_time_pos.empty()) {
        for (long unsigned int i = 0; i < last_local_traj_time_pos.size(); i++) {
          warmup_path.push_back(last_local_traj_time_pos[i].second);
          warmup_stamp.push_back(last_local_traj_time_pos[i].first - passed_t_on_lctraj);
        }
        warm_path_end_vel = last_local_traj_vel.back();
      } else {
        warmup_path.push_back(start_pt);
        warmup_stamp.push_back(0.0);
        last_local_traj_time_pos.emplace_back(passed_t_on_lctraj, start_pt);
        warm_path_end_vel = start_vel.norm();
      }
    }
    ROS_INFO("computeInitStateWithPolySearch7");

    if (warmup_path.empty() || ((warmup_path.front() - start_pt).norm() > 1e-2)) 
    {
      warmup_path.insert(warmup_path.begin(), start_pt);
      warmup_stamp.insert(warmup_stamp.begin(), 0.0);
    }
    /* ------------------热启动------------------ */


    /* ------------------搜索A*------------------ */
    const Eigen::Vector3d map_low = grid_map_->getLocalMapLowBound();
    const Eigen::Vector3d map_up = grid_map_->getLocalMapUpBound();
    const double map_radius_x = (map_up.x() - map_low.x()) * 0.5;
    const double map_radius_y = (map_up.y() - map_low.y()) * 0.5;
    const double warmup_path_length = computePathLength(warmup_path);
    use_warmup_time_alloc = !flag_polyInit && warmup_path_length > 1e-6;
    const double guide_use_corridor_length = std::max(0.0, pp_.avoid_unknown_path_length - warmup_path_length);
    
    constexpr double kAstarSearchDistMaxCap = 10.0;
    const double astar_search_dist_max = std::min(
        kAstarSearchDistMaxCap,
        std::max(0.0, std::min(map_radius_x, map_radius_y) - warmup_path_length - 2.0 * map_resolution));

    ROS_INFO("computeInitStateWithPolySearch8");
    std::vector<Eigen::Vector3d> a_star_path;
    ROS_INFO("warmup_path.back(): [%f, %f, %f]", warmup_path.back().x(), warmup_path.back().y(), warmup_path.back().z());
    ROS_INFO("local_target_pt: [%f, %f, %f]", local_target_pt.x(), local_target_pt.y(), local_target_pt.z());
    ROS_INFO("A* search dist max: %.3f (map xy radius [%.3f, %.3f]), guide use length: %.3f",
             astar_search_dist_max, map_radius_x, map_radius_y, guide_use_corridor_length);
    constexpr double kAstarIgnoreUnknownDist = 4.0;
    const bool ignore_unknown = ((start_pt - local_target_pt).norm() < kAstarIgnoreUnknownDist) || !pp_.use_unknown;
    if (ignore_unknown) {
      ROS_INFO("[DiffPlanner] Drone within %.1fm of local target, A* ignores unknown.", kAstarIgnoreUnknownDist);
    }
    PATH_SEARCH_RET ret = path_searcher_.PathSearch(astar_search_dist_max, warmup_path.back(), local_target_pt,
                                                    guide_use_corridor_length, ignore_unknown, true,
                                                    guide_use_corridor_length);
    /* ------------------搜索A*------------------ */

    /* ------------------A*结果分支讨论------------------ */
    if (ret == PATH_SEARCH_RET::REACH_FAR || ret == PATH_SEARCH_RET::REACH_GOAL)  {
      ROS_INFO("PathSearch for new path succeed by %s", PATH_SEARCH_RET_STR.at(ret).c_str());
      a_star_path = path_searcher_.getPath();
      if (a_star_path.empty())
      {
        ROS_WARN("[DiffPlanner] A* reported success without a path");
        return false;
      }

      std::vector<Eigen::Vector3d> path_vertices;
      std::vector<Eigen::Vector3d> guide_path;
      std::vector<double> guide_stamp = warmup_stamp;
      std::vector<Eigen::Vector3d> a_star_corridor_path;
      std::vector<Eigen::Vector3d> a_star_no_corridor_path;
      std::vector<Eigen::Vector3d> tail_segment_path;
      path_vertices.push_back(start_pt);
      guide_path.insert(guide_path.end(), warmup_path.begin(), warmup_path.end());
      a_star_corridor_path.push_back(warmup_path.back());

      if (visualization_ && !a_star_path.empty()) {
        std::vector<Eigen::Vector3d> astar_vis_path;
        astar_vis_path.reserve(a_star_path.size() + 1);
        astar_vis_path.push_back(guide_path.back());
        astar_vis_path.insert(astar_vis_path.end(), a_star_path.begin(), a_star_path.end());
        visualization_->displayAStarList({astar_vis_path}, 0);
      }

      std::vector<Eigen::Vector3d> guide_path_tmp = guide_path;
      // 时间分配（热启动段用 guide stamp，其余段用 PM profile）
      // auto allocateInitTrajPieceDurations =
      //     [this, &warmup_path, &warmup_stamp, warmup_path_length, use_warmup_time_alloc,
      //      warm_path_end_vel, start_vel](const std::vector<Eigen::Vector3d> &path_vertices,
      //                                     const double pm_v_end, Eigen::VectorXd &piece_dur_vec,
      //                                     double &pm_total_dis_out, double &pm_v0_out) {
      //       constexpr double kMinPieceDur = 0.01;
      //       pm_total_dis_out = std::max(0.0, computePathLength(path_vertices) - warmup_path_length);
      //       pm_v0_out = std::min(use_warmup_time_alloc ? warm_path_end_vel : start_vel.norm(),
      //                            pp_.max_vel_);
      //       if (use_warmup_time_alloc)
      //       {
      //         allocatePieceDurationsWarmupAndPM(
      //             path_vertices, warmup_path_length, warmup_path, warmup_stamp,
      //             pp_.max_acc_, pp_.max_vel_, pm_v0_out, pm_v_end, pm_total_dis_out,
      //             piece_dur_vec, kMinPieceDur);
      //       }
      //       else
      //       {
      //         allocatePieceDurationsPM(path_vertices, pp_.max_acc_, pp_.max_vel_,
      //                                  std::min(start_vel.norm(), pp_.max_vel_), pm_v_end,
      //                                  piece_dur_vec, kMinPieceDur);
      //       }
      //     };

      auto visualizeStartInnerTargetPts =
          [this](const std::vector<Eigen::Vector3d> &path_vertices) {
            if (visualization_)
              visualization_->displayStartInnerTargetPts(path_vertices, 0.15, 0);
          };

      auto visualizeAStarSplitPaths =
          [this](const std::vector<Eigen::Vector3d> &corridor_pts,
                 const std::vector<Eigen::Vector3d> &no_corridor_pts) {
            if (visualization_)
              visualization_->displayAStarSplitPaths(corridor_pts, no_corridor_pts, 0.12, 0);
          };

      auto countSingleSfcPrefixPieces =
          [](const std::vector<Eigen::Vector3d> &vertices,
             const corridor_gen::Polytope &polytope) -> int {
            int count = 0;
            for (size_t i = 0; i + 1 < vertices.size(); ++i)
            {
              if (!polytope.PointIsInside(vertices[i]) ||
                  !polytope.PointIsInside(vertices[i + 1]))
                break;
              ++count;
            }
            return count;
          };

      auto splitAStarPathByCorridorLength =
          [](const std::vector<Eigen::Vector3d> &a_star_path, const double corridor_len,
             Eigen::Vector3d cur_pt, std::vector<Eigen::Vector3d> &corridor_path,
             std::vector<Eigen::Vector3d> &no_corridor_path) {
            auto appendIfDistinct = [](std::vector<Eigen::Vector3d> &path, const Eigen::Vector3d &pt) {
              if (path.empty() || (pt - path.back()).norm() > 1e-3)
                path.emplace_back(pt);
            };

            double remain_len = corridor_len;
            for (size_t i = 0; i < a_star_path.size(); ++i)
            {
              const Eigen::Vector3d &next_pt = a_star_path[i];
              const double seg_len = (next_pt - cur_pt).norm();
              if (seg_len < 1e-6)
                continue;

              if (remain_len > 1e-6)
              {
                if (seg_len <= remain_len + 1e-6)
                {
                  appendIfDistinct(corridor_path, next_pt);
                  remain_len -= seg_len;
                  cur_pt = next_pt;
                }
                else
                {
                  const Eigen::Vector3d clipped_pt =
                      cur_pt + (remain_len / seg_len) * (next_pt - cur_pt);
                  appendIfDistinct(corridor_path, clipped_pt);
                  appendIfDistinct(no_corridor_path, clipped_pt);
                  remain_len = 0.0;
                  cur_pt = clipped_pt;
                  appendIfDistinct(no_corridor_path, next_pt);
                  cur_pt = next_pt;
                  for (size_t j = i + 1; j < a_star_path.size(); ++j)
                    appendIfDistinct(no_corridor_path, a_star_path[j]);
                  break;
                }
              }
              else
              {
                appendIfDistinct(no_corridor_path, next_pt);
                cur_pt = next_pt;
              }
            }
          };

      // 开始分情况讨论
      if (ret == PATH_SEARCH_RET::REACH_FAR) {
        // 算需要凸包的A*路径
        splitAStarPathByCorridorLength(a_star_path, guide_use_corridor_length, guide_path.back(),
                                       a_star_corridor_path, a_star_no_corridor_path);

        visualizeAStarSplitPaths(a_star_corridor_path, a_star_no_corridor_path);
        
        if (a_star_no_corridor_path.size() < 3)
        {
          // A short path may fit entirely inside the corridor.
          //如果这一段很短就忽略这一段
          cal_a_star_no_corridor_path = false;
          a_star_corridor_path.clear();
          a_star_corridor_path = a_star_path;
        }

        guide_path.insert(guide_path.end(), a_star_corridor_path.begin() + 1, a_star_corridor_path.end());
        const std::vector<Eigen::Vector3d> corridor_guide_path = guide_path;

        init_sfc_.clear();
        Eigen::Vector3d shifted_sfc_start_pt = Eigen::Vector3d::Zero();
        if (ignore_unknown){
          ROS_INFO("[DiffPlanner] Drone within %.1fm of local target, corridor gen ignores unknown.", kAstarIgnoreUnknownDist);
        }
        if (!corridor_gen_->SearchPolytopeOnPath(guide_path, init_sfc_, shifted_sfc_start_pt, true, ignore_unknown)) {
          ROS_WARN("[DiffPlanner] SearchPolytopeOnPath failed on guide_path with size %lu", guide_path.size());
          return false;
        }
        ROS_INFO("[DiffPlanner] Generated %lu corridor polytopes from guide_path size %lu", init_sfc_.size(), guide_path.size());

        if (!corridor_gen::SimplifySFC(guide_path.front(), guide_path.back(), init_sfc_)) {
          ROS_WARN("[DiffPlanner] SimplifySFC failed for guide_path front->back (local_target may be beyond corridor when REACH_FAR)");
          return false;
        }
        ROS_INFO("[DiffPlanner] After SimplifySFC: %lu corridor polytopes", init_sfc_.size());
        const int sfc_piece_num = static_cast<int>(init_sfc_.size());
        if (sfc_piece_num < 1) {
          ROS_WARN("[DiffPlanner] Empty SFC after SearchPolytopeOnPath");
          return false;
        }
        std::vector<Eigen::Vector3d> sfc_junctions;
        for (int i = 0; i < sfc_piece_num - 1; ++i) {
          const corridor_gen::Polytope overlap = init_sfc_[i].CrossWith(init_sfc_[i + 1]);
          Eigen::Vector3d junction;
          const double depth = corridor_gen::findInteriorDist(overlap.GetPlanes(), junction);
          if (depth <= corridor_gen::kEpsilon || std::isinf(depth)) {
            if (init_sfc_[i].HaveSeedLine() && init_sfc_[i + 1].HaveSeedLine())
              junction = 0.5 * (init_sfc_[i].seed_line_.second + init_sfc_[i + 1].seed_line_.first);
            else
              junction = 0.5 * (guide_path[std::min(i, static_cast<int>(guide_path.size()) - 1)] +
                                guide_path[std::min(i + 1, static_cast<int>(guide_path.size()) - 1)]);
            ROS_WARN("[DiffPlanner] SFC junction %d uses fallback waypoint", i);
          }
          sfc_junctions.push_back(junction);
        }

        // 算不要凸包的A*路径
        Eigen::Vector3d a_star_no_corridor_path_end_pos = a_star_corridor_path.back();
        if (cal_a_star_no_corridor_path) {
          a_star_no_corridor_path_end_pos = a_star_no_corridor_path.back();
          guide_path.insert(guide_path.end(), a_star_no_corridor_path.begin() + 1, a_star_no_corridor_path.end());
        }

        // else {
        //   double kNoCorridorSampleStep = 0.5;
        //   std::cout << "kNoCorridorSampleStep: " << kNoCorridorSampleStep << std::endl;
        //   std::vector<Eigen::Vector3d> no_corridor_samples;
        //   const double path_len = computePathLength(a_star_no_corridor_path);
        //   if (path_len <= kNoCorridorSampleStep + 1e-6) {
        //     no_corridor_samples.push_back(a_star_no_corridor_path[a_star_no_corridor_path.size() / 2]);
        //   } else {
        //     const int n = static_cast<int>(std::ceil(path_len / kNoCorridorSampleStep));
        //     const double avg_step = path_len / static_cast<double>(n);
        //     int next_k = 1;
        //     double target_s = next_k * avg_step;
        //     double acc_s = 0.0;
        //     for (size_t i = 1; i < a_star_no_corridor_path.size(); ++i) {
        //       acc_s += (a_star_no_corridor_path[i] - a_star_no_corridor_path[i - 1]).norm();
        //       while (next_k < n && acc_s >= target_s - 1e-6) {
        //         no_corridor_samples.push_back(a_star_no_corridor_path[i]);
        //         ++next_k;
        //         target_s = next_k * avg_step;
        //       }
        //     }
        //   }
        //   for (const Eigen::Vector3d &pt : no_corridor_samples) {
        //     path_vertices.push_back(pt);
        //     std::cout << "a_star_no_corridor_path pt: " << pt << std::endl;
        //   }
        //   if (!a_star_no_corridor_path.empty()) {
        //     const Eigen::Vector3d &last_pt = a_star_no_corridor_path.back();
        //     if ((last_pt - path_vertices.back()).norm() > 1e-3) {
        //       path_vertices.push_back(last_pt);
        //     }
        //   }
        // }

        // 算最后一段直线
        tail_segment_path.push_back(a_star_no_corridor_path_end_pos);
        tail_segment_path.push_back(local_target_pt);
        std::vector<Eigen::Vector3d> tail_samples;
        const double tail_len = computePathLength(tail_segment_path);
        if (tail_len < 0.1) {
          tail_samples.clear();
        } else {
          double kNoCorridorSampleStep = 0.5;
          Eigen::Vector3d tail_start = tail_segment_path.front();
          Eigen::Vector3d tail_end = tail_segment_path.back();
          if (tail_len <= kNoCorridorSampleStep + 1e-6) {
            tail_samples.push_back(0.5 * (tail_start + tail_end));
          } else {
            const int n = static_cast<int>(std::ceil(tail_len / kNoCorridorSampleStep));
            const double avg_step = tail_len / static_cast<double>(n);
            for (int k = 1; k < n; ++k) {
              const double s = k * avg_step;
              tail_samples.push_back(tail_start + (s / tail_len) * (tail_end - tail_start));
            }
          }
          for (const Eigen::Vector3d &pt : tail_samples) {
            guide_path.push_back(pt);
            // std::cout << "tail_samples pt: " << pt << std::endl;
          }
          if ((local_target_pt - guide_path.back()).norm() > 1e-3)
          {
            guide_path.push_back(local_target_pt);
          }
        }
        if ((local_target_pt - guide_path.back()).norm() > 1e-3)
          guide_path.push_back(local_target_pt);

        touch_goal_ = false;
        const Eigen::Vector3d tail_start_pt = a_star_corridor_path.back();
        const Eigen::Vector3d tail_end_pt = local_target_pt;

        // 位置初值：凸包段用 sfc_junctions；尾段从 tail_start_pt 到 local_target 按 polyTraj_piece_length 采样
        path_vertices.clear();
        path_vertices.push_back(start_pt);
        for (const Eigen::Vector3d &junction : sfc_junctions)
          appendIfDistinct(path_vertices, junction);

        int tail_piece_num = 1;
        if (sfc_piece_num == 1)
        {
          const double full_len = computePathLength(guide_path);
          if (full_len > pp_.polyTraj_piece_length * 1.5 + 1e-6)
          {
            const std::vector<Eigen::Vector3d> inner_pts =
                samplePathInnerPointsAtStep(guide_path, pp_.polyTraj_piece_length);
            for (const Eigen::Vector3d &pt : inner_pts)
              appendIfDistinct(path_vertices, pt);
            tail_piece_num = static_cast<int>(inner_pts.size()) + 1;
          }
          else
          {
            const std::vector<Eigen::Vector3d> &ref_path =
                corridor_guide_path.size() >= 2 ? corridor_guide_path : guide_path;
            if (init_sfc_.front().HaveSeedLine())
            {
              const auto &seed = init_sfc_.front().seed_line_;
              appendIfDistinct(path_vertices, 0.5 * (seed.first + seed.second));
            }
            else
            {
              appendIfDistinct(path_vertices, samplePathMidpoint(ref_path));
            }
          }
        }
        else
        {
          std::vector<Eigen::Vector3d> tail_ref_path;
          tail_ref_path.push_back(tail_start_pt);
          if (cal_a_star_no_corridor_path && a_star_no_corridor_path.size() >= 3)
          {
            for (size_t i = 1; i < a_star_no_corridor_path.size(); ++i)
              appendIfDistinct(tail_ref_path, a_star_no_corridor_path[i]);
          }
          for (const Eigen::Vector3d &pt : tail_samples)
            appendIfDistinct(tail_ref_path, pt);
          appendIfDistinct(tail_ref_path, tail_end_pt);

          const double tail_seg_len = computePathLength(tail_ref_path);
          // Short tail: fold into the last SFC piece instead of creating 0.01s fragments.
          if (tail_seg_len < pp_.polyTraj_piece_length + 1e-6)
          {
            tail_piece_num = 0;
            ROS_INFO("[DiffPlanner][REACH_FAR] short tail (%.3fm < piece_len %.3f), merge into last SFC piece",
                     tail_seg_len, pp_.polyTraj_piece_length);
          }
          else
          {
            tail_piece_num = static_cast<int>(std::ceil(tail_seg_len / pp_.polyTraj_piece_length));
            appendIfDistinct(path_vertices, tail_start_pt);
            std::vector<Eigen::Vector3d> tail_inner_pts =
                samplePathInnerPointsAtStep(tail_ref_path, pp_.polyTraj_piece_length);
            if (static_cast<int>(tail_inner_pts.size()) > tail_piece_num - 1)
              tail_inner_pts.resize(static_cast<size_t>(tail_piece_num - 1));
            for (const Eigen::Vector3d &pt : tail_inner_pts)
              appendIfDistinct(path_vertices, pt);
          }
        }
        appendIfDistinct(path_vertices, tail_end_pt);

        // 时间分配：先补全 guide_stamp，再合并挤在一起的顶点，最后算段时长
        const double pm_v_end = std::min(local_target_vel.norm(), pp_.max_vel_);
        const double pm_v_end_stamp = pm_v_end;
        pm_total_dis = std::max(0.0, computePathLength(guide_path) - warmup_path_length);
        pm_v0 = std::min(use_warmup_time_alloc ? warm_path_end_vel : start_vel.norm(), pp_.max_vel_);
        if (guide_stamp.size() < guide_path.size())
        {
          extendGuideStampWithPM(guide_path, warmup_path.back(), warmup_path.size(),
                                 pp_.max_acc_, pp_.max_vel_, pm_v0, pm_v_end_stamp,
                                 pm_total_dis, guide_stamp);
        }

        const double merge_eps = std::max(0.5 * pp_.polyTraj_piece_length, 3.0 * map_resolution);
        mergeShortPathVertices(path_vertices, guide_path, guide_stamp, merge_eps, 0.05);
        // 1-piece MinJerk only optimizes time and often fails LBFGS near the goal.
        if (!fillPathVerticesToMinPieces(path_vertices, guide_path, 2))
        {
          ROS_WARN_THROTTLE(1.0, "[DiffPlanner] Cannot form two distinct pieces from %.6f m guide path",
                            computePathLength(guide_path));
          return false;
        }

        // 多项式段数：合并后再统计
        const int piece_nums = static_cast<int>(path_vertices.size()) - 1;
        if (sfc_piece_num != 1)
        {
          const int expected_piece_nums = sfc_piece_num + tail_piece_num;
          if (piece_nums != expected_piece_nums)
          {
            ROS_WARN("[DiffPlanner] piece_nums mismatch: expected %d (sfc %d + tail %d), got %d from %lu vertices",
                     expected_piece_nums, sfc_piece_num, tail_piece_num, piece_nums, path_vertices.size());
          }
        }

        Eigen::VectorXd piece_dur_vec;
        allocatePieceDurationsFromGuidePath(path_vertices, guide_path, guide_stamp, piece_dur_vec, 0.01);
        logPathVerticesAndPieceDurations("REACH_FAR", path_vertices, guide_path, guide_stamp, piece_dur_vec);
        visualizeStartInnerTargetPts(path_vertices);
        // 初始轨迹生成
        Eigen::Matrix3d headState, tailState;
        Eigen::Vector3d tail_pos = local_target_pt;
        Eigen::Vector3d tail_vel = local_target_vel;
        Eigen::MatrixXd innerPs(3, std::max(0, piece_nums - 1));
        for (int i = 0; i < piece_nums - 1; ++i) {
          innerPs.col(i) = path_vertices[i + 1];
        }
        headState << start_pt, start_vel, start_acc;
        tailState << tail_pos, tail_vel, Eigen::Vector3d::Zero();
        initMJO.reset(headState, tailState, piece_nums);
        initMJO.generate(innerPs, piece_dur_vec);

        // 凸包分配（只分配给path_vertices前面带sfc_piece_num的点）
        sfc_init_data_.clear();
        sfc_init_data_.sfc_piece_num = sfc_piece_num;
        sfc_init_data_.hPolyIdx.resize(piece_nums);
        sfc_init_data_.hPolyIdx.setConstant(-1);
        sfc_init_data_.hPolytopes.resize(sfc_piece_num);
        for (int i = 0; i < sfc_piece_num; ++i) {
          sfc_init_data_.hPolytopes[i] = init_sfc_[i].GetPlanes();
          const Eigen::ArrayXd norms = sfc_init_data_.hPolytopes[i].leftCols<3>().rowwise().norm();
          sfc_init_data_.hPolytopes[i].array().colwise() /= norms;
          if (i < piece_nums)
            sfc_init_data_.hPolyIdx(i) = i;
        }
        if (sfc_piece_num == 1)
        {
          sfc_init_data_.hPolyIdx.setConstant(-1);
          const int sfc_prefix_piece_count =
              countSingleSfcPrefixPieces(path_vertices, init_sfc_.front());
          if (sfc_prefix_piece_count <= 0)
          {
            ROS_WARN("[DiffPlanner] Start trajectory piece is outside the only SFC polytope");
            return false;
          }
          for (int i = 0; i < sfc_prefix_piece_count; ++i)
            sfc_init_data_.hPolyIdx(i) = 0;
          ROS_INFO("[DiffPlanner] Single SFC covers %d/%d trajectory pieces",
                   sfc_prefix_piece_count, piece_nums);
        }
        else
        {
          // After short-tail merge, last corridor piece may absorb the old tail.
          if (piece_nums > 0 && piece_nums <= sfc_piece_num)
            sfc_init_data_.hPolyIdx(piece_nums - 1) = sfc_piece_num - 1;
          for (int i = sfc_piece_num; i < piece_nums; ++i)
            sfc_init_data_.hPolyIdx(i) = -1;
        }
        ploy_traj_opt_->setInitSfcCorridor(sfc_init_data_);

        // 凸包检查（没有额外行为）
        double init_sfc_violation = 0.0;
        ploy_traj_opt_->checkSfcCorridorFeasibility(initMJO, init_sfc_violation);
        if (init_sfc_violation > 1e-3) {
          ROS_WARN("[DiffPlanner] initMJO initial SFC violation max=%.3f", init_sfc_violation);
        }

        // 凸包可视化
        if (visualization_) {
          std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> seed_lines;
          seed_lines.reserve(init_sfc_.size());
          for (const auto &poly : init_sfc_) {
            if (poly.HaveSeedLine())
              seed_lines.emplace_back(poly.seed_line_.first, poly.seed_line_.second);
          }
          visualization_->displaySfcCorridor(sfc_init_data_.hPolytopes, seed_lines, ploy_traj_opt_->getInitSfcCorridor().waypoint_attractor, 0);
        }

        ROS_INFO("[DiffPlanner] initMJO: %d pieces (%s), tail dist=%.2f, last dt=%.2f",
                piece_nums, (sfc_piece_num == 1) ? "single_sfc"
                                      : (touch_goal_ ? "touch_goal" : "with tail to local_target"),
                (piece_nums >= 1 ? (tail_pos - path_vertices[piece_nums - 1]).norm() : 0.0),
                piece_dur_vec(piece_nums - 1));
      } else if (ret == PATH_SEARCH_RET::REACH_GOAL) {
        // 算需要凸包的 A* 路径
        splitAStarPathByCorridorLength(a_star_path, guide_use_corridor_length, guide_path.back(),
                                       a_star_corridor_path, a_star_no_corridor_path);

        visualizeAStarSplitPaths(a_star_corridor_path, a_star_no_corridor_path);

        if (a_star_no_corridor_path.size() < 3)
        {
          // A short path may fit entirely inside the corridor.
          cal_a_star_no_corridor_path = false;
          a_star_corridor_path.clear();
          a_star_corridor_path = a_star_path;
        }

        guide_path.insert(guide_path.end(), a_star_corridor_path.begin() + 1, a_star_corridor_path.end());
        const std::vector<Eigen::Vector3d> corridor_guide_path = guide_path;

        init_sfc_.clear();
        Eigen::Vector3d shifted_sfc_start_pt = Eigen::Vector3d::Zero();
        if (ignore_unknown) {
          ROS_INFO("[DiffPlanner] Drone within %.1fm of local target, corridor gen ignores unknown.", kAstarIgnoreUnknownDist);
        }
        if (!corridor_gen_->SearchPolytopeOnPath(guide_path, init_sfc_, shifted_sfc_start_pt, true, ignore_unknown)) {
          ROS_WARN("[DiffPlanner] SearchPolytopeOnPath failed on guide_path with size %lu", guide_path.size());
          return false;
        }
        ROS_INFO("[DiffPlanner] Generated %lu corridor polytopes from guide_path size %lu", init_sfc_.size(), guide_path.size());

        if (!corridor_gen::SimplifySFC(guide_path.front(), guide_path.back(), init_sfc_)) {
          ROS_WARN("[DiffPlanner] SimplifySFC failed for guide_path front->back");
          return false;
        }
        ROS_INFO("[DiffPlanner] After SimplifySFC: %lu corridor polytopes", init_sfc_.size());
        const int sfc_piece_num = static_cast<int>(init_sfc_.size());
        if (sfc_piece_num < 1) {
          ROS_WARN("[DiffPlanner] Empty SFC after SearchPolytopeOnPath");
          return false;
        }

        std::vector<Eigen::Vector3d> sfc_junctions;
        for (int i = 0; i < sfc_piece_num - 1; ++i) {
          const corridor_gen::Polytope overlap = init_sfc_[i].CrossWith(init_sfc_[i + 1]);
          Eigen::Vector3d junction;
          const double depth = corridor_gen::findInteriorDist(overlap.GetPlanes(), junction);
          if (depth <= corridor_gen::kEpsilon || std::isinf(depth)) {
            if (init_sfc_[i].HaveSeedLine() && init_sfc_[i + 1].HaveSeedLine())
              junction = 0.5 * (init_sfc_[i].seed_line_.second + init_sfc_[i + 1].seed_line_.first);
            else
              junction = 0.5 * (guide_path[std::min(i, static_cast<int>(guide_path.size()) - 1)] +
                                guide_path[std::min(i + 1, static_cast<int>(guide_path.size()) - 1)]);
            ROS_WARN("[DiffPlanner] SFC junction %d uses fallback waypoint", i);
          }
          sfc_junctions.push_back(junction);
        }

        // 算不需要凸包的 A* 路径（可能不存在）
        if (cal_a_star_no_corridor_path && a_star_no_corridor_path.size() >= 3) {
          guide_path.insert(guide_path.end(), a_star_no_corridor_path.begin() + 1,
                            a_star_no_corridor_path.end());
        }
        if ((local_target_pt - guide_path.back()).norm() > 1e-3)
          guide_path.push_back(local_target_pt);

        // 算最后一段直线（没有，tail_samples不给入元素）
        std::vector<Eigen::Vector3d> tail_samples;

        touch_goal_ = true;
        const Eigen::Vector3d tail_start_pt = a_star_corridor_path.back();
        const Eigen::Vector3d tail_end_pt = local_target_pt;

        // 位置初值：凸包段用 sfc_junctions；尾段从 tail_start_pt 到 local_target 按 polyTraj_piece_length 采样
        path_vertices.clear();
        path_vertices.push_back(start_pt);
        for (const Eigen::Vector3d &junction : sfc_junctions)
          appendIfDistinct(path_vertices, junction);

        int tail_piece_num = 1;
        if (sfc_piece_num == 1)
        {
          const double full_len = computePathLength(guide_path);
          if (full_len > pp_.polyTraj_piece_length * 1.5 + 1e-6)
          {
            const std::vector<Eigen::Vector3d> inner_pts =
                samplePathInnerPointsAtStep(guide_path, pp_.polyTraj_piece_length);
            for (const Eigen::Vector3d &pt : inner_pts)
              appendIfDistinct(path_vertices, pt);
            tail_piece_num = static_cast<int>(inner_pts.size()) + 1;
          }
          else
          {
            const std::vector<Eigen::Vector3d> &ref_path =
                corridor_guide_path.size() >= 2 ? corridor_guide_path : guide_path;
            if (init_sfc_.front().HaveSeedLine())
            {
              const auto &seed = init_sfc_.front().seed_line_;
              appendIfDistinct(path_vertices, 0.5 * (seed.first + seed.second));
            }
            else
            {
              appendIfDistinct(path_vertices, samplePathMidpoint(ref_path));
            }
          }
        }
        else
        {
          std::vector<Eigen::Vector3d> tail_ref_path;
          tail_ref_path.push_back(tail_start_pt);
          if (cal_a_star_no_corridor_path && a_star_no_corridor_path.size() >= 3)
          {
            for (size_t i = 1; i < a_star_no_corridor_path.size(); ++i)
              appendIfDistinct(tail_ref_path, a_star_no_corridor_path[i]);
          }
          for (const Eigen::Vector3d &pt : tail_samples)
            appendIfDistinct(tail_ref_path, pt);
          appendIfDistinct(tail_ref_path, tail_end_pt);

          const double tail_seg_len = computePathLength(tail_ref_path);
          // Short tail: fold into the last SFC piece instead of creating 0.01s fragments.
          if (tail_seg_len < pp_.polyTraj_piece_length + 1e-6)
          {
            tail_piece_num = 0;
            ROS_INFO("[DiffPlanner][REACH_GOAL] short tail (%.3fm < piece_len %.3f), merge into last SFC piece",
                     tail_seg_len, pp_.polyTraj_piece_length);
          }
          else
          {
            tail_piece_num = static_cast<int>(std::ceil(tail_seg_len / pp_.polyTraj_piece_length));
            appendIfDistinct(path_vertices, tail_start_pt);
            std::vector<Eigen::Vector3d> tail_inner_pts =
                samplePathInnerPointsAtStep(tail_ref_path, pp_.polyTraj_piece_length);
            if (static_cast<int>(tail_inner_pts.size()) > tail_piece_num - 1)
              tail_inner_pts.resize(static_cast<size_t>(tail_piece_num - 1));
            for (const Eigen::Vector3d &pt : tail_inner_pts)
              appendIfDistinct(path_vertices, pt);
          }
        }
        appendIfDistinct(path_vertices, tail_end_pt);

        // 时间分配：先补全 guide_stamp，再合并挤在一起的顶点，最后算段时长
        const double pm_v_end = std::min(local_target_vel.norm(), pp_.max_vel_);
        const double pm_v_end_stamp = pm_v_end;
        pm_total_dis = std::max(0.0, computePathLength(guide_path) - warmup_path_length);
        pm_v0 = std::min(use_warmup_time_alloc ? warm_path_end_vel : start_vel.norm(), pp_.max_vel_);
        if (guide_stamp.size() < guide_path.size())
        {
          extendGuideStampWithPM(guide_path, warmup_path.back(), warmup_path.size(),
                                 pp_.max_acc_, pp_.max_vel_, pm_v0, pm_v_end_stamp,
                                 pm_total_dis, guide_stamp);
        }

        const double merge_eps = std::max(0.5 * pp_.polyTraj_piece_length, 3.0 * map_resolution);
        mergeShortPathVertices(path_vertices, guide_path, guide_stamp, merge_eps, 0.05);
        // 1-piece MinJerk only optimizes time and often fails LBFGS near the goal.
        if (!fillPathVerticesToMinPieces(path_vertices, guide_path, 2))
        {
          ROS_WARN_THROTTLE(1.0, "[DiffPlanner] Cannot form two distinct pieces from %.6f m guide path",
                            computePathLength(guide_path));
          return false;
        }

        // 多项式段数：合并后再统计
        const int piece_nums = static_cast<int>(path_vertices.size()) - 1;
        if (sfc_piece_num != 1)
        {
          const int expected_piece_nums = sfc_piece_num + tail_piece_num;
          if (piece_nums != expected_piece_nums)
          {
            ROS_WARN("[DiffPlanner] piece_nums mismatch: expected %d (sfc %d + tail %d), got %d from %lu vertices",
                     expected_piece_nums, sfc_piece_num, tail_piece_num, piece_nums, path_vertices.size());
          }
        }

        Eigen::VectorXd piece_dur_vec;
        allocatePieceDurationsFromGuidePath(path_vertices, guide_path, guide_stamp, piece_dur_vec, 0.01);
        logPathVerticesAndPieceDurations("REACH_GOAL", path_vertices, guide_path, guide_stamp, piece_dur_vec);
        visualizeStartInnerTargetPts(path_vertices);
        // 初始轨迹生成
        Eigen::Matrix3d headState, tailState;
        Eigen::Vector3d tail_pos = local_target_pt;
        Eigen::Vector3d tail_vel = local_target_vel;
        Eigen::MatrixXd innerPs(3, std::max(0, piece_nums - 1));
        for (int i = 0; i < piece_nums - 1; ++i)
        {
          innerPs.col(i) = path_vertices[i + 1];
        }
        headState << start_pt, start_vel, start_acc;
        tailState << tail_pos, tail_vel, Eigen::Vector3d::Zero();
        initMJO.reset(headState, tailState, piece_nums);
        initMJO.generate(innerPs, piece_dur_vec);

        // 凸包分配（只分配给path_vertices前面带sfc_piece_num的点）
        sfc_init_data_.clear();
        sfc_init_data_.sfc_piece_num = sfc_piece_num;
        sfc_init_data_.hPolyIdx.resize(piece_nums);
        sfc_init_data_.hPolyIdx.setConstant(-1);
        sfc_init_data_.hPolytopes.resize(sfc_piece_num);
        for (int i = 0; i < sfc_piece_num; ++i)
        {
          sfc_init_data_.hPolytopes[i] = init_sfc_[i].GetPlanes();
          const Eigen::ArrayXd norms = sfc_init_data_.hPolytopes[i].leftCols<3>().rowwise().norm();
          sfc_init_data_.hPolytopes[i].array().colwise() /= norms;
          if (i < piece_nums)
            sfc_init_data_.hPolyIdx(i) = i;
        }
        if (sfc_piece_num == 1)
        {
          sfc_init_data_.hPolyIdx.setConstant(-1);
          const int sfc_prefix_piece_count =
              countSingleSfcPrefixPieces(path_vertices, init_sfc_.front());
          if (sfc_prefix_piece_count <= 0)
          {
            ROS_WARN("[DiffPlanner] Start trajectory piece is outside the only SFC polytope");
            return false;
          }
          for (int i = 0; i < sfc_prefix_piece_count; ++i)
            sfc_init_data_.hPolyIdx(i) = 0;
          ROS_INFO("[DiffPlanner] Single SFC covers %d/%d trajectory pieces",
                   sfc_prefix_piece_count, piece_nums);
        }
        else
        {
          // After short-tail merge, last corridor piece may absorb the old tail.
          if (piece_nums > 0 && piece_nums <= sfc_piece_num)
            sfc_init_data_.hPolyIdx(piece_nums - 1) = sfc_piece_num - 1;
          for (int i = sfc_piece_num; i < piece_nums; ++i)
            sfc_init_data_.hPolyIdx(i) = -1;
        }
        ploy_traj_opt_->setInitSfcCorridor(sfc_init_data_);

        // 凸包检查（没有额外行为）
        double init_sfc_violation = 0.0;
        ploy_traj_opt_->checkSfcCorridorFeasibility(initMJO, init_sfc_violation);
        if (init_sfc_violation > 1e-3)
        {
          ROS_WARN("[DiffPlanner] initMJO initial SFC violation max=%.3f", init_sfc_violation);
        }

        // 凸包可视化
        if (visualization_)
        {
          std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> seed_lines;
          seed_lines.reserve(init_sfc_.size());
          for (const auto &poly : init_sfc_)
          {
            if (poly.HaveSeedLine())
              seed_lines.emplace_back(poly.seed_line_.first, poly.seed_line_.second);
          }
          visualization_->displaySfcCorridor(sfc_init_data_.hPolytopes, seed_lines, ploy_traj_opt_->getInitSfcCorridor().waypoint_attractor, 0);
        }

        ROS_INFO("[DiffPlanner] initMJO: %d pieces (%s), tail dist=%.2f, last dt=%.2f",
                 piece_nums, (sfc_piece_num == 1) ? "single_sfc" : (touch_goal_ ? "touch_goal" : "with tail to local_target"),
                 (piece_nums >= 1 ? (tail_pos - path_vertices[piece_nums - 1]).norm() : 0.0),
                 piece_dur_vec(piece_nums - 1));
      }
    }
    else {
      ROS_WARN("PathSearch for init path failed, the error info: %s", PATH_SEARCH_RET_STR.at(ret).c_str());
      return false;
    }
    return true;
  }


  bool DiffPlannerManager::computeInitState(
      const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
      const Eigen::Vector3d &local_target_pt, const Eigen::Vector3d &local_target_vel,
      const bool flag_polyInit, const bool flag_randomPolyTraj, const double &ts,
      poly_traj::MinJerkOpt &initMJO)
  {

    static bool flag_first_call = true;

    if (flag_first_call || flag_polyInit) /*** case 1: polynomial initialization ***/
    {
      flag_first_call = false;

      /* basic params */
      Eigen::Matrix3d headState, tailState;
      Eigen::MatrixXd innerPs;
      Eigen::VectorXd piece_dur_vec;
      int piece_nums;
      constexpr double init_of_init_totaldur = 2.0;
      headState << start_pt, start_vel, start_acc;
      tailState << local_target_pt, local_target_vel, Eigen::Vector3d::Zero();

      /* determined or random inner point */
      if (!flag_randomPolyTraj)
      {
        if (innerPs.cols() != 0)
        {
          ROS_ERROR("innerPs.cols() != 0");
        }

        piece_nums = 1;
        piece_dur_vec.resize(1);
        piece_dur_vec(0) = init_of_init_totaldur;
      }
      else
      {
        Eigen::Vector3d horizen_dir = ((start_pt - local_target_pt).cross(Eigen::Vector3d(0, 0, 1))).normalized();
        Eigen::Vector3d vertical_dir = ((start_pt - local_target_pt).cross(horizen_dir)).normalized();
        innerPs.resize(3, 1);
        innerPs = (start_pt + local_target_pt) / 2 +
                  (((double)rand()) / RAND_MAX - 0.5) *
                      (start_pt - local_target_pt).norm() *
                      horizen_dir * 0.8 * (-0.978 / (continous_failures_count_ + 0.989) + 0.989) +
                  (((double)rand()) / RAND_MAX - 0.5) *
                      (start_pt - local_target_pt).norm() *
                      vertical_dir * 0.4 * (-0.978 / (continous_failures_count_ + 0.989) + 0.989);

        piece_nums = 2;
        piece_dur_vec.resize(2);
        piece_dur_vec = Eigen::Vector2d(init_of_init_totaldur / 2, init_of_init_totaldur / 2);
      }

      /* generate the init of init trajectory */
      initMJO.reset(headState, tailState, piece_nums);
      initMJO.generate(innerPs, piece_dur_vec);
      poly_traj::Trajectory initTraj = initMJO.getTraj();

      /* generate the real init trajectory */
      piece_nums = round((headState.col(0) - tailState.col(0)).norm() / pp_.polyTraj_piece_length);
      if (piece_nums < 2)
        piece_nums = 2;
      double piece_dur = init_of_init_totaldur / (double)piece_nums;
      piece_dur_vec.resize(piece_nums);
      innerPs.resize(3, piece_nums - 1);
      int id = 0;
      double t_s = piece_dur, t_e = init_of_init_totaldur - piece_dur / 2;
      for (double t = t_s; t < t_e; t += piece_dur)
      {
        innerPs.col(id++) = initTraj.getPos(t);
      }
      if (id != piece_nums - 1)
      {
        ROS_ERROR("Should not happen! x_x");
        return false;
      }

      std::vector<Eigen::Vector3d> path_vertices;
      path_vertices.reserve(piece_nums + 1);
      path_vertices.push_back(start_pt);
      for (int i = 0; i < piece_nums - 1; ++i)
        path_vertices.push_back(innerPs.col(i));
      path_vertices.push_back(local_target_pt);
      allocatePieceDurationsPM(path_vertices, pp_.max_acc_, pp_.max_vel_,
                               std::min(start_vel.norm(), pp_.max_vel_),
                               std::min(local_target_vel.norm(), pp_.max_vel_),
                               piece_dur_vec);

      initMJO.reset(headState, tailState, piece_nums);
      initMJO.generate(innerPs, piece_dur_vec);
    }
    else /*** case 2: initialize from previous optimal trajectory ***/
    {
      if (traj_.global_traj.last_glb_t_of_lc_tgt < 0.0)
      {
        ROS_ERROR("You are initialzing a trajectory from a previous optimal trajectory, but no previous trajectories up to now.");
        return false;
      }

      /* the trajectory time system is a little bit complicated... */
      double passed_t_on_lctraj = getReplanPassedTimeOnLocalTraj();
      double t_to_lc_end = traj_.local_traj.duration - passed_t_on_lctraj;
      if (t_to_lc_end < 0)
      {
        ROS_INFO("t_to_lc_end < 0, exit and wait for another call.");
        return false;
      }
      double t_to_lc_tgt = t_to_lc_end +
                           (traj_.global_traj.glb_t_of_lc_tgt - traj_.global_traj.last_glb_t_of_lc_tgt);
      int piece_nums = ceil((start_pt - local_target_pt).norm() / pp_.polyTraj_piece_length);
      if (piece_nums < 2)
        piece_nums = 2;

      Eigen::Matrix3d headState, tailState;
      Eigen::MatrixXd innerPs(3, piece_nums - 1);
      Eigen::VectorXd piece_dur_vec;
      const double uniform_dt = t_to_lc_tgt / piece_nums;
      headState << start_pt, start_vel, start_acc;
      tailState << local_target_pt, local_target_vel, Eigen::Vector3d::Zero();

      double t = uniform_dt;
      for (int i = 0; i < piece_nums - 1; ++i)
      {
        if (t < t_to_lc_end)
        {
          innerPs.col(i) = traj_.local_traj.traj.getPos(t + passed_t_on_lctraj);
        }
        else if (t <= t_to_lc_tgt)
        {
          double glb_t = t - t_to_lc_end + traj_.global_traj.last_glb_t_of_lc_tgt - traj_.global_traj.global_start_time;
          innerPs.col(i) = traj_.global_traj.traj.getPos(glb_t);
        }
        else
        {
          ROS_ERROR("Should not happen! x_x 0x88 t=%.2f, t_to_lc_end=%.2f, t_to_lc_tgt=%.2f", t, t_to_lc_end, t_to_lc_tgt);
        }

        t += uniform_dt;
      }

      std::vector<Eigen::Vector3d> path_vertices;
      path_vertices.reserve(piece_nums + 1);
      path_vertices.push_back(start_pt);
      for (int i = 0; i < piece_nums - 1; ++i)
        path_vertices.push_back(innerPs.col(i));
      path_vertices.push_back(local_target_pt);
      allocatePieceDurationsPM(path_vertices, pp_.max_acc_, pp_.max_vel_,
                               std::min(start_vel.norm(), pp_.max_vel_),
                               std::min(local_target_vel.norm(), pp_.max_vel_),
                               piece_dur_vec);

      initMJO.reset(headState, tailState, piece_nums);
      initMJO.generate(innerPs, piece_dur_vec);
    }

    return true;
  }

  void DiffPlannerManager::getLocalTarget(
      const double planning_horizen, const Eigen::Vector3d &start_pt,
      const Eigen::Vector3d &global_end_pt, Eigen::Vector3d &local_target_pos,
      Eigen::Vector3d &local_target_vel, bool &catch_goal)
  {
    double t;
    catch_goal = false;

    traj_.global_traj.last_glb_t_of_lc_tgt = traj_.global_traj.glb_t_of_lc_tgt;

    double t_step = planning_horizen / 20 / pp_.max_vel_;
    // double dist_min = 9999, dist_min_t = 0.0;
    for (t = traj_.global_traj.glb_t_of_lc_tgt;
         t < (traj_.global_traj.global_start_time + traj_.global_traj.duration);
         t += t_step)
    {
      Eigen::Vector3d pos_t = traj_.global_traj.traj.getPos(t - traj_.global_traj.global_start_time);
      double dist = (pos_t - start_pt).norm();

      if (dist >= planning_horizen)
      {
        local_target_pos = pos_t;
        traj_.global_traj.glb_t_of_lc_tgt = t;
        break;
      }
    }

    if ((t - traj_.global_traj.global_start_time) >= traj_.global_traj.duration - 1e-5) // Last global point
    {
      local_target_pos = global_end_pt;
      traj_.global_traj.glb_t_of_lc_tgt = traj_.global_traj.global_start_time + traj_.global_traj.duration;
      catch_goal = true;
    }

    const auto isLocalTargetFree = [this](const Eigen::Vector3d &pt) -> bool
    {
      return grid_map_->getBiggerInflateOccupancy(pt) == 0;
    };

    if (!isLocalTargetFree(local_target_pos))
    {
      const Eigen::Vector3d orig_target = local_target_pos;
      const double t_min = traj_.global_traj.last_glb_t_of_lc_tgt;
      const double t_end = traj_.global_traj.glb_t_of_lc_tgt;
      bool fixed = false;

      for (double t_free = t_end; t_free >= t_min - 1e-6; t_free -= t_step)
      {
        const Eigen::Vector3d cand =
            traj_.global_traj.traj.getPos(t_free - traj_.global_traj.global_start_time);
        if (!isLocalTargetFree(cand))
          continue;
        local_target_pos = cand;
        traj_.global_traj.glb_t_of_lc_tgt = t_free;
        t = t_free;
        if (catch_goal && (global_end_pt - cand).norm() > 1e-2)
          catch_goal = false;
        fixed = true;
        ROS_WARN("[DiffPlanner] local_target infeasible, walk back on global traj to [%.2f, %.2f, %.2f]",
                 cand.x(), cand.y(), cand.z());
        break;
      }

      if (!fixed)
      {
        Eigen::Vector3d snap_pt;
        if (grid_map_->getNearestInflateFreePoint(local_target_pos, snap_pt,
                                                  pp_.local_target_free_snap_max_dist_))
        {
          local_target_pos = snap_pt;
          fixed = true;
          ROS_WARN("[DiffPlanner] local_target snap to nearest free [%.2f, %.2f, %.2f]",
                   snap_pt.x(), snap_pt.y(), snap_pt.z());
        }
      }

      if (!fixed)
      {
        const double t_goal = traj_.global_traj.global_start_time + traj_.global_traj.duration;
        Eigen::Vector3d last_inside_pt = orig_target;
        double last_inside_t = t_end;
        if (!grid_map_->isInsideBuffer(last_inside_pt))
        {
          last_inside_pt = start_pt;
          last_inside_t = t_min;
        }

        for (double t_fwd = t_end + t_step; t_fwd <= t_goal + 1e-6; t_fwd += t_step)
        {
          const Eigen::Vector3d cand =
              traj_.global_traj.traj.getPos(t_fwd - traj_.global_traj.global_start_time);

          if (!grid_map_->isInsideBuffer(cand))
          {
            Eigen::Vector3d dir = cand - last_inside_pt;
            const double seg_len = dir.norm();
            if (seg_len < 1e-6)
              dir = global_end_pt - last_inside_pt;
            if (dir.norm() < 1e-6)
              dir = Eigen::Vector3d(1.0, 0.0, 0.0);
            dir.normalize();
            local_target_pos = last_inside_pt + dir * (seg_len + 5 * grid_map_->getResolution());
            traj_.global_traj.glb_t_of_lc_tgt = last_inside_t;
            t = last_inside_t;
            catch_goal = false;
            fixed = true;
            ROS_WARN("[DiffPlanner] local_target hit map boundary before free point, extrapolate outside to [%.2f, %.2f, %.2f]",
                     local_target_pos.x(), local_target_pos.y(), local_target_pos.z());
            break;
          }

          if (isLocalTargetFree(cand))
          {
            local_target_pos = cand;
            traj_.global_traj.glb_t_of_lc_tgt = t_fwd;
            t = t_fwd;
            catch_goal = (t_fwd >= t_goal - 1e-5) && ((global_end_pt - cand).norm() < 1e-2);
            fixed = true;
            ROS_WARN("[DiffPlanner] local_target infeasible, walk forward on global traj to [%.2f, %.2f, %.2f]",
                     cand.x(), cand.y(), cand.z());
            break;
          }
          // 因为有mondifyInCollisionFinalGoal这个所以目标点一定不在障碍物里
          last_inside_pt = cand;
          last_inside_t = t_fwd;
        }
        
        // if (!fixed && (t_goal - t_end) <= 1e-6 && !grid_map_->isInsideBuffer(global_end_pt))
        // {
        //   Eigen::Vector3d dir = global_end_pt - last_inside_pt;
        //   if (dir.norm() < 1e-6)
        //   {
        //     dir = Eigen::Vector3d(1.0, 0.0, 0.0);
        //   }
        //   dir.normalize();
        //   local_target_pos = last_inside_pt + dir * (grid_map_->getResolution() + 1e-3);
        //   traj_.global_traj.glb_t_of_lc_tgt = last_inside_t;
        //   t = last_inside_t;
        //   catch_goal = false;
        //   fixed = true;
        //   ROS_WARN("[DiffPlanner] final goal outside map, extrapolate local_target to [%.2f, %.2f, %.2f]",
        //            local_target_pos.x(), local_target_pos.y(), local_target_pos.z());
        // }
      }

      if (!fixed)
        ROS_WARN("[DiffPlanner] local_target [%.2f, %.2f, %.2f] not free, no substitute found",
                 orig_target.x(), orig_target.y(), orig_target.z());
    }

    if ((global_end_pt - local_target_pos).norm() < (pp_.max_vel_ * pp_.max_vel_) / (2 * pp_.max_acc_))
    {
      local_target_vel = Eigen::Vector3d::Zero();
    }
    else
    {
      local_target_vel = traj_.global_traj.traj.getVel(t - traj_.global_traj.global_start_time);
    }
  }

  bool DiffPlannerManager::setLocalTrajFromOpt(const poly_traj::MinJerkOpt &opt, const bool catch_goal)
  {
    poly_traj::Trajectory new_traj = opt.getTraj();
    poly_traj::Trajectory committed_traj = new_traj;
    double start_WT = ros::Time::now().toSec();
    bool position_stitched = false;

    if (replan_stitch_.enable)
    {
      start_WT = replan_stitch_.replan_start_WT;
      if (!stitchReplanTrajectory(traj_.local_traj.traj, new_traj, replan_stitch_, committed_traj))
      {
        ROS_WARN("[DiffPlanner] stitchReplanTrajectory failed, use optimized segment only.");
        committed_traj = new_traj;
      }
      else
      {
        position_stitched = true;
        ROS_INFO("[DiffPlanner] Stitched replan: prefix TT [%.3f, %.3f], opt dur %.3f, total dur %.3f",
                 replan_stitch_.replan_process_start_TT, replan_stitch_.replan_state_TT,
                 new_traj.getTotalDuration(), committed_traj.getTotalDuration());
      }
    }

    ROS_INFO("opt traj dur: %f, start_pos: [%f, %f, %f], end_pos: [%f, %f, %f]", committed_traj.getTotalDuration(),
             committed_traj.getPos(0).x(), committed_traj.getPos(0).y(), committed_traj.getPos(0).z(),
             committed_traj.getPos(committed_traj.getTotalDuration()).x(),
             committed_traj.getPos(committed_traj.getTotalDuration()).y(),
             committed_traj.getPos(committed_traj.getTotalDuration()).z());
    Eigen::MatrixXd cps = opt.getInitConstraintPoints(getCpsNumPrePiece());
    PtsChk_t pts_to_check;
    const int sfc_piece_count = ploy_traj_opt_->getSfcPieceCount(new_traj.getPieceNum());
    const int prefix_piece_count = std::max(0, committed_traj.getPieceNum() - new_traj.getPieceNum());
    int id_cps_end;
    double traj_timeout = committed_traj.getTotalDuration();
    if (sfc_piece_count > 0)
    {
      const int cps_num = getCpsNumPrePiece();
      id_cps_end = cps_num * (prefix_piece_count + sfc_piece_count);
      const double prefix_duration = std::max(
          0.0, committed_traj.getTotalDuration() - new_traj.getTotalDuration());
      traj_timeout = std::min(committed_traj.getTotalDuration(),
                              prefix_duration + ploy_traj_opt_->getSfcTrajectoryDuration(new_traj));
    }
    else
    {
      id_cps_end = ConstraintPoints::two_thirds_id(cps, catch_goal);
      if (prefix_piece_count > 0)
      {
        const int cps_num = getCpsNumPrePiece();
        id_cps_end = std::max(id_cps_end, cps_num * committed_traj.getPieceNum() * 2 / 3);
      }
    }
    bool ret = ploy_traj_opt_->computePointsToCheck(committed_traj, id_cps_end, pts_to_check);
    if (ret && pts_to_check.size() >= 1 && pts_to_check.back().size() >= 1)
    {
      YawPlanner::Problem yaw_problem;
      yaw_problem.head_state = current_yaw_state_;
      yaw_problem.max_yaw_rate = pp_.max_yaw_rate_;
      yaw_problem.use_terminal_yaw = catch_goal && current_terminal_yaw_valid_ &&
          std::abs(traj_timeout - committed_traj.getTotalDuration()) <= 1e-5;
      yaw_problem.terminal_yaw = current_terminal_yaw_;
      yaw_problem.pos_traj = new_traj;
      poly_traj::Trajectory new_yaw_traj;
      if (!yaw_planner_.solve(yaw_problem, new_yaw_traj))
      {
        ROS_ERROR("[DiffPlanner] yaw trajectory optimization failed.");
        return false;
      }

      poly_traj::Trajectory committed_yaw_traj = new_yaw_traj;
      if (position_stitched)
      {
        if (traj_.yaw_traj.traj.getPieceNum() <= 0 ||
            !stitchReplanTrajectory(traj_.yaw_traj.traj, new_yaw_traj,
                                    replan_stitch_, committed_yaw_traj))
        {
          ROS_ERROR("[DiffPlanner] yaw trajectory stitch failed.");
          return false;
        }

        const double prefix_duration = replan_stitch_.replan_state_TT -
                                       replan_stitch_.replan_process_start_TT;
        const Eigen::Vector3d stitched_state(
            committed_yaw_traj.getPos(prefix_duration)(0),
            committed_yaw_traj.getVel(prefix_duration)(0),
            committed_yaw_traj.getAcc(prefix_duration)(0));
        if ((stitched_state - current_yaw_state_).cwiseAbs().maxCoeff() > 1e-5)
        {
          ROS_ERROR("[DiffPlanner] yaw stitch state is discontinuous: error [%g, %g, %g]",
                    stitched_state(0) - current_yaw_state_(0),
                    stitched_state(1) - current_yaw_state_(1),
                    stitched_state(2) - current_yaw_state_(2));
          return false;
        }
        ROS_INFO("[DiffPlanner] Stitched yaw replan: prefix %.3fs, opt dur %.3fs, total dur %.3fs",
                 prefix_duration, new_yaw_traj.getTotalDuration(),
                 committed_yaw_traj.getTotalDuration());
      }

      if (std::abs(committed_traj.getTotalDuration() -
                   committed_yaw_traj.getTotalDuration()) > 1e-5)
      {
        ROS_ERROR("[DiffPlanner] position/yaw duration mismatch after stitch: %.6f vs %.6f",
                  committed_traj.getTotalDuration(), committed_yaw_traj.getTotalDuration());
        return false;
      }

      traj_.setLocalTraj(committed_traj, pts_to_check, start_WT, -1, traj_timeout);
      traj_.setYawTraj(committed_yaw_traj, start_WT, -1);
      current_traj_uses_terminal_yaw_ = yaw_problem.use_terminal_yaw;
      ROS_INFO("[DiffPlanner] trajectory timeout %.3fs (total %.3fs, SFC pieces %d/%d)",
               traj_timeout, committed_traj.getTotalDuration(), sfc_piece_count,
               new_traj.getPieceNum());
      clearReplanStitch();
    }
    else
    {
      ROS_ERROR("[DiffPlanner] Cannot commit trajectory: collision-check samples are invalid.");
      return false;
    }

    return true;
  }

  void DiffPlannerManager::beginReplanStitch(const double replan_start_WT, const double t_cur,
                                             const double t_replan_state)
  {
    replan_stitch_.enable = true;
    replan_stitch_.replan_start_WT = replan_start_WT;
    replan_stitch_.replan_process_start_TT = t_cur;
    replan_stitch_.replan_state_TT = t_replan_state;
  }

  void DiffPlannerManager::clearReplanStitch()
  {
    replan_stitch_.enable = false;
    replan_stitch_.replan_start_WT = 0.0;
    replan_stitch_.replan_process_start_TT = 0.0;
    replan_stitch_.replan_state_TT = 0.0;
  }

  double DiffPlannerManager::getReplanPassedTimeOnLocalTraj() const
  {
    if (replan_stitch_.enable)
      return replan_stitch_.replan_state_TT;
    return ros::Time::now().toSec() - traj_.local_traj.start_time;
  }

  bool DiffPlannerManager::EmergencyStop(Eigen::Vector3d stop_pos,
                                         const Eigen::Vector3d &start_yaw_state)
  {
    current_yaw_state_ = start_yaw_state;
    current_terminal_yaw_valid_ = false;
    current_traj_uses_terminal_yaw_ = false;
    auto ZERO = Eigen::Vector3d::Zero();
    Eigen::Matrix<double, 3, 3> headState, tailState;
    headState << stop_pos, ZERO, ZERO;
    tailState = headState;
    poly_traj::MinJerkOpt stopMJO;
    stopMJO.reset(headState, tailState, 2);
    stopMJO.generate(stop_pos, Eigen::Vector2d(1.0, 1.0));

    setLocalTrajFromOpt(stopMJO, false);

    return true;
  }

  bool DiffPlannerManager::checkCollision(int drone_id)
  {
    if (traj_.local_traj.start_time < 1e9) // It means my first planning has not started
      return false;
    if (traj_.swarm_traj[drone_id].drone_id != drone_id) // The trajectory is invalid
      return false;

    double my_traj_start_time = traj_.local_traj.start_time;
    double other_traj_start_time = traj_.swarm_traj[drone_id].start_time;

    double t_start = max(my_traj_start_time, other_traj_start_time);
    double t_end = min(my_traj_start_time + traj_.local_traj.duration * 2 / 3,
                       other_traj_start_time + traj_.swarm_traj[drone_id].duration);

    for (double t = t_start; t < t_end; t += 0.03)
    {
      if ((traj_.local_traj.traj.getPos(t - my_traj_start_time) -
           traj_.swarm_traj[drone_id].traj.getPos(t - other_traj_start_time))
              .norm() < (getSwarmClearance() + traj_.swarm_traj[drone_id].des_clearance) )
      {
        return true;
      }
    }

    return false;
  }
  bool DiffPlannerManager::planGlobalTrajWaypoints(
      const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel,
      const Eigen::Vector3d &start_acc, const std::vector<Eigen::Vector3d> &waypoints,
      const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc,
      const bool reset_local_traj, const double corner_time_scale)
  {

    poly_traj::MinJerkOpt globalMJO;
    Eigen::Matrix<double, 3, 3> headState, tailState;
    headState << start_pos, start_vel, start_acc;
    tailState << waypoints.back(), end_vel, end_acc;
    Eigen::MatrixXd innerPts;

    if (waypoints.size() > 1)
    {

      innerPts.resize(3, waypoints.size() - 1);
      for (int i = 0; i < (int)waypoints.size() - 1; ++i)
      {
        innerPts.col(i) = waypoints[i];
      }
    }
    else
    {
      if (innerPts.size() != 0)
      {
        ROS_ERROR("innerPts.size() != 0");
      }
    }

    globalMJO.reset(headState, tailState, waypoints.size());

    double des_vel = pp_.max_vel_ / 1.5;
    Eigen::VectorXd time_vec(waypoints.size());

    for (int j = 0; j < 2; ++j)
    {
      for (size_t i = 0; i < waypoints.size(); ++i)
      {
        time_vec(i) = (i == 0) ? (waypoints[0] - start_pos).norm() / des_vel
                               : (waypoints[i] - waypoints[i - 1]).norm() / des_vel;
      }

      if (corner_time_scale > 1.0 && waypoints.size() > 1)
      {
        for (size_t i = 0; i + 1 < waypoints.size(); ++i)
        {
          const Eigen::Vector3d prev = (i == 0) ? start_pos : waypoints[i - 1];
          const Eigen::Vector3d incoming = waypoints[i] - prev;
          const Eigen::Vector3d outgoing = waypoints[i + 1] - waypoints[i];
          if (incoming.norm() < 1e-6 || outgoing.norm() < 1e-6)
            continue;
          const double cosine = std::max(
              -1.0, std::min(1.0, incoming.normalized().dot(outgoing.normalized())));
          const double turn_ratio = std::acos(cosine) / M_PI;
          const double scale = 1.0 + (corner_time_scale - 1.0) * turn_ratio;
          time_vec(i) *= scale;
          time_vec(i + 1) *= scale;
        }
      }

      globalMJO.generate(innerPts, time_vec);

      if (globalMJO.getTraj().getMaxVelRate() < pp_.max_vel_ ||
          start_vel.norm() > pp_.max_vel_ ||
          end_vel.norm() > pp_.max_vel_)
      {
        break;
      }

      if (j == 2)
      {
        ROS_WARN("Global traj MaxVel = %f > set_max_vel", globalMJO.getTraj().getMaxVelRate());
        cout << "headState=" << endl
             << headState << endl;
        cout << "tailState=" << endl
             << tailState << endl;
      }

      des_vel /= 1.5;
    }

    auto time_now = ros::Time::now();
    traj_.setGlobalTraj(globalMJO.getTraj(), time_now.toSec(), reset_local_traj);

    return true;
  }

} // namespace diff_planner
