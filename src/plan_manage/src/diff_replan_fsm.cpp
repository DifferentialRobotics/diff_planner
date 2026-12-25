
#include <plan_manage/diff_replan_fsm.h>
#include <cmath>
#include <limits>

namespace diff_planner
{

  namespace
  {
    constexpr double kGoalFreeSearchRadius = 3.0;

    double normalizeYaw(double yaw)
    {
      return std::atan2(std::sin(yaw), std::cos(yaw));
    }

    bool extractGoalYaw(const geometry_msgs::Quaternion &orientation, double &yaw)
    {
      const double norm2 = orientation.x * orientation.x +
                           orientation.y * orientation.y +
                           orientation.z * orientation.z +
                           orientation.w * orientation.w;
      if (!std::isfinite(norm2) || norm2 < 1e-8)
        return false;

      const double inv_norm = 1.0 / std::sqrt(norm2);
      const double x = orientation.x * inv_norm;
      const double y = orientation.y * inv_norm;
      const double z = orientation.z * inv_norm;
      const double w = orientation.w * inv_norm;
      yaw = normalizeYaw(std::atan2(2.0 * (w * z + x * y),
                                    1.0 - 2.0 * (y * y + z * z)));
      return std::isfinite(yaw);
    }
  } // namespace

  void DiffReplanFSM::init(ros::NodeHandle &nh)
  {
    exec_state_ = FSM_EXEC_STATE::INIT;
    have_target_ = false;
    have_odom_ = false;
    have_recv_pre_agent_ = false;
    flag_escape_emergency_ = true;
    mandatory_stop_ = false;

    /*  fsm param  */
    nh.param("fsm/flight_type", target_type_, -1);
    nh.param("fsm/thresh_replan_time", replan_thresh_, -1.0);
    nh.param("fsm/planning_horizon", planning_horizon_, -1.0);
    nh.param("fsm/emergency_time", emergency_time_, 1.0);
    nh.param("fsm/realworld_experiment", flag_realworld_experiment_, false);
    nh.param("fsm/fail_safe", enable_fail_safe_, true);
    nh.param("fsm/ground_height_measurement", enable_ground_height_measurement_, false);
    nh.param("fsm/mondify_final_goal", mondify_final_goal_, true);
    nh.param("fsm/enable_stuck_detect", enable_stuck_detect_, true);
    nh.param("fsm/mapping_only", mapping_only_, true);
    nh.param("fsm/yaw_in_place_stop_speed", yaw_in_place_stop_speed_, 0.15);
    nh.param("fsm/yaw_in_place_settle_timeout", yaw_in_place_settle_timeout_, 2.0);
    if (!std::isfinite(yaw_in_place_stop_speed_) || yaw_in_place_stop_speed_ < 0.0)
      yaw_in_place_stop_speed_ = 0.15;
    if (!std::isfinite(yaw_in_place_settle_timeout_) || yaw_in_place_settle_timeout_ < 0.0)
      yaw_in_place_settle_timeout_ = 2.0;
    nh.param("fsm/batch_shape_sample_spacing", batch_shape_sample_spacing_, 0.8);
    nh.param("fsm/batch_shape_tolerance", batch_shape_tolerance_, 0.3);
    nh.param("fsm/batch_corner_time_scale", batch_corner_time_scale_, 1.5);
    nh.param("fsm/batch_max_global_pieces", batch_max_global_pieces_, 80);
    nh.param("fsm/batch_shape_refine_attempts", batch_shape_refine_attempts_, 3);

    batch_shape_sample_spacing_ = std::max(0.05, batch_shape_sample_spacing_);
    batch_shape_tolerance_ = std::max(0.0, batch_shape_tolerance_);
    batch_corner_time_scale_ = std::max(1.0, batch_corner_time_scale_);
    batch_max_global_pieces_ = std::max(1, batch_max_global_pieces_);
    batch_shape_refine_attempts_ = std::max(1, batch_shape_refine_attempts_);

    if (target_type_ == TARGET_TYPE::PRESET_TARGET_BATCH)
    {
      ROS_INFO("Batch waypoint shape settings: spacing=%.3fm, tolerance=%.3fm, corner scale=%.2f, max pieces=%d, attempts=%d",
               batch_shape_sample_spacing_, batch_shape_tolerance_,
               batch_corner_time_scale_, batch_max_global_pieces_,
               batch_shape_refine_attempts_);
    }

    if (mapping_only_)
      ROS_WARN("[DiffReplanFSM] mapping_only=true: execFSMCallback skips planning FSM, grid_map only.");

    nh.param("fsm/waypoint_num", waypoint_num_, -1);
    for (int i = 0; i < waypoint_num_; i++)
    {
      nh.param("fsm/waypoint" + to_string(i) + "_x", waypoints_[i][0], -1.0);
      nh.param("fsm/waypoint" + to_string(i) + "_y", waypoints_[i][1], -1.0);
      nh.param("fsm/waypoint" + to_string(i) + "_z", waypoints_[i][2], -1.0);
    }

    /* initialize main modules */
    visualization_.reset(new PlanningVisualization(nh));
    planner_manager_.reset(new DiffPlannerManager);
    planner_manager_->initPlanModules(nh, visualization_);

    have_trigger_ = !flag_realworld_experiment_;
    no_replan_thresh_ = 0.5 * emergency_time_ * planner_manager_->pp_.max_vel_;

    /* initialize  Anomaly Detection Parameters */
    last_local_target_pos_.setZero();
    last_target_change_time_ = ros::Time::now().toSec();
    last_near_unknown_box_update_time_ = 0.0;
    replan_fail_count_ = 0;
    TARGET_STUCK_TIME = 1.5 * planning_horizon_ / planner_manager_->pp_.max_vel_;
    need_hover_stop_ = false;

    /* callback */
    exec_timer_ = nh.createTimer(ros::Duration(0.01), &DiffReplanFSM::execFSMCallback, this);
    safety_timer_ = nh.createTimer(ros::Duration(0.05), &DiffReplanFSM::checkCollisionCallback, this);

    odom_sub_ = nh.subscribe("odom_world", 1, &DiffReplanFSM::odometryCallback, this);
    mandatory_stop_sub_ = nh.subscribe("mandatory_stop", 1, &DiffReplanFSM::mandatoryStopCallback, this);

    /* Use MINCO trajectory to minimize the message size in wireless communication */
    broadcast_ploytraj_pub_ = nh.advertise<traj_utils::MINCOTraj>("planning/broadcast_traj_send", 10);
    broadcast_ploytraj_sub_ = nh.subscribe<traj_utils::MINCOTraj>("planning/broadcast_traj_recv", 100,
                                                                  &DiffReplanFSM::RecvBroadcastMINCOTrajCallback,
                                                                  this,
                                                                  ros::TransportHints().tcpNoDelay());

    poly_traj_pub_ = nh.advertise<traj_utils::PolyTraj>("planning/trajectory", 10);
    yaw_in_place_cmd_pub_ = nh.advertise<traj_utils::YawInPlace>("planning/yaw_in_place_cmd", 10);
    yaw_in_place_status_pub_ = nh.advertise<traj_utils::YawInPlaceStatus>(
        "planning/yaw_in_place_status", 1, true);
    yaw_in_place_service_ = nh.advertiseService(
        "planning/yaw_in_place", &DiffReplanFSM::yawInPlaceCallback, this);
    publishYawInPlaceStatus(traj_utils::YawInPlaceStatus::IDLE);
    data_disp_pub_ = nh.advertise<traj_utils::DataDisp>("planning/data_display", 100);
    heartbeat_pub_ = nh.advertise<std_msgs::Empty>("planning/heartbeat", 10);
    fsm_state_pub_ = nh.advertise<std_msgs::UInt8>("planning/fsm_state", 10);
    ground_height_pub_ = nh.advertise<std_msgs::Float64>("/ground_height_measurement", 10);
    // 发布修改后的目标点（复用 PoseStamped），与 user_command(multipoint) 的 /goal_modified 订阅配套
    goal_modified_pub_ = nh.advertise<geometry_msgs::PoseStamped>("/goal_modified", 10);

    if (target_type_ == TARGET_TYPE::MANUAL_TARGET)
    {
      waypoint_sub_ = nh.subscribe("/goal", 1, &DiffReplanFSM::waypointCallback, this);
    }
    else if (target_type_ == TARGET_TYPE::PRESET_TARGET ||
             target_type_ == TARGET_TYPE::PRESET_TARGET_BATCH)
    {
      trigger_sub_ = nh.subscribe("/traj_start_trigger", 1, &DiffReplanFSM::triggerCallback, this);

      ROS_INFO("Wait for 2 second.");
      int count = 0;
      while (ros::ok() && count++ < 2000)
      {
        ros::spinOnce();
        ros::Duration(0.001).sleep();
      }

      readGivenWpsAndPlan();
    }
    else
      cout << "Wrong target_type_ value! target_type_=" << target_type_ << endl;
  }

  void DiffReplanFSM::execMappingCallback(const ros::TimerEvent & /*e*/)
  {
    std_msgs::Empty heartbeat_msg;
    heartbeat_pub_.publish(heartbeat_msg);
  }

  void DiffReplanFSM::execFSMCallback(const ros::TimerEvent &e)
  {
    exec_timer_.stop(); // To avoid blockage
    execMappingCallback(e);

    if (mapping_only_)
      goto force_return;

    static int fsm_num = 0;
    fsm_num++;
    if (fsm_num == 500)
    {
      fsm_num = 0;
      printFSMExecState();
    }
    // printFSMExecState();
    // ROS_WARN("flag_escape_emergency_1 = %d", (int)flag_escape_emergency_);

    switch (exec_state_)
    {
    case INIT:
    {
      if (!have_odom_)
      {
        goto force_return; // return;
      }
      changeFSMExecState(WAIT_TARGET, "FSM");
      break;
    }

    case WAIT_TARGET:
    {
      if (!have_target_ || !have_trigger_)
        goto force_return; // return;
      else
      {
        changeFSMExecState(SEQUENTIAL_START, "FSM");
      }
      break;
    }

    case SEQUENTIAL_START: // for swarm or single drone with drone_id = 0
    {
      if (planner_manager_->pp_.drone_id <= 0 || (planner_manager_->pp_.drone_id >= 1 && have_recv_pre_agent_))
      {
        if (!mondify_final_goal_ && planner_manager_->grid_map_->getInflateOccupancy(final_goal_))
        {
          ROS_WARN("Final goal in obstacle, unsafe. Emergency stop.");
          need_hover_stop_ = true;
          flag_escape_emergency_ = true;
          changeFSMExecState(EMERGENCY_STOP, "STUCK_DETECT");
        }
        else
        {
          bool success = planFromGlobalTraj(10); // zx-todo
          if (success)
          {
            replan_fail_count_ = 0;
            changeFSMExecState(EXEC_TRAJ, "FSM");
          }
          else
          {
            ROS_WARN("Failed to generate the first trajectory, keep trying");
            replan_fail_count_++;
            changeFSMExecState(SEQUENTIAL_START, "FSM"); // "changeFSMExecState" must be called each time planned
          }
        }
      }
      break;
    }

    case GEN_NEW_TRAJ:
    {
      if (!mondify_final_goal_ && planner_manager_->grid_map_->getInflateOccupancy(final_goal_))
      {
        ROS_WARN("Final goal in obstacle, unsafe. Emergency stop.");
        need_hover_stop_ = true;
        flag_escape_emergency_ = true;
        changeFSMExecState(EMERGENCY_STOP, "STUCK_DETECT");
      }
      else
      {
        bool success = planFromGlobalTraj(10); // zx-todo
        if (success)
        {
          replan_fail_count_ = 0;
          changeFSMExecState(EXEC_TRAJ, "FSM");
          flag_escape_emergency_ = true;
          ROS_WARN("flag_escape_emergency_GEN_NEW_TRAJ = %d", (int)flag_escape_emergency_);
        }
        else
        {
          replan_fail_count_++;
          changeFSMExecState(GEN_NEW_TRAJ, "FSM"); // "changeFSMExecState" must be called each time planned
        }
      }
      break;
    }

    case REPLAN_TRAJ:
    {

      if (planFromLocalTraj(1))
      {
        replan_fail_count_ = 0;
        changeFSMExecState(EXEC_TRAJ, "FSM");
      }
      else
      {
        replan_fail_count_++;
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }

      break;
    }

    case EXEC_TRAJ:
    {
      /* update near-unknown collision box at 10 Hz */
      {
        const double now = ros::Time::now().toSec();
        if (now - last_near_unknown_box_update_time_ >= replan_thresh_)
        {
          last_near_unknown_box_update_time_ = now;
          // planner_manager_->grid_map_->setNearUnknownCollisionBoxAtEnd(final_goal_);
        }
      }

      /* determine if need to replan */
      LocalTrajData *info = &planner_manager_->traj_.local_traj;
      double t_cur = ros::Time::now().toSec() - info->start_time;
      t_cur = min(info->duration, t_cur);
      Eigen::Vector3d pos = info->traj.getPos(t_cur);
      bool touch_the_goal = ((local_target_pt_ - final_goal_).norm() < 1e-2);
      const bool full_traj_executable =
          std::abs(info->traj_timeout - info->duration) <= 1e-5;
      const double goal_position_error = (odom_pos_ - final_goal_).norm();
      const double goal_yaw_error = final_yaw_valid_
                                        ? std::abs(std::atan2(std::sin(odom_yaw_ - final_yaw_),
                                                             std::cos(odom_yaw_ - final_yaw_)))
                                        : 0.0;
      const bool position_reached =
          goal_position_error <= planner_manager_->pp_.touch_goal_dist_;
      const bool yaw_reached = !final_yaw_valid_ ||
          goal_yaw_error <= planner_manager_->pp_.terminal_yaw_tolerance_;

      const PtsChk_t *chk_ptr = &planner_manager_->traj_.local_traj.pts_chk;
      bool close_to_current_traj_end = (chk_ptr->size() >= 1 && chk_ptr->back().size() >= 1) ? chk_ptr->back().back().first - t_cur < emergency_time_ : 0; // In case of empty vector

      if (planner_manager_->grid_map_->getBiggerInflateOccupancy(final_goal_))
      {
        if (!mondify_final_goal_)
        {
          ROS_WARN("Final goal in obstacle, unsafe. Emergency stop.");
          need_hover_stop_ = true;
          flag_escape_emergency_ = true;
          changeFSMExecState(EMERGENCY_STOP, "STUCK_DETECT");
        }
        else if (mondifyInCollisionFinalGoal())
        {
          ROS_WARN("Successfully modified final_goal in EXEC_TRAJ !!!");
          changeFSMExecState(REPLAN_TRAJ, "mondify_FSM");
        }
        else
        {
          ROS_ERROR("Failed to move the occupied final goal: neither the 3 m search "
                    "nor the global-trajectory fallback found a usable free point. "
                    "Emergency stop.");
          need_hover_stop_ = true;
          flag_escape_emergency_ = true;
          changeFSMExecState(EMERGENCY_STOP, "mondify_FSM");
        }
      }
      else if ((target_type_ == TARGET_TYPE::PRESET_TARGET) &&
               (wpt_id_ < waypoint_num_ - 1) &&
               (final_goal_ - pos).norm() < no_replan_thresh_) // case 2: assign the next waypoint
      {
        wpt_id_++;
        planNextWaypoint(wps_[wpt_id_], true, true);
      }
      else if ((t_cur > info->duration - 1e-2) && touch_the_goal &&
               full_traj_executable && position_reached && yaw_reached) // case 3: the final waypoint reached
      {
        finishNavigation();
        break;
      }
      else if ((t_cur > info->duration - 1e-2) && touch_the_goal &&
               full_traj_executable && position_reached && !yaw_reached)
      {
        // Position has completed. Wait for translation to settle before
        // handing the fixed endpoint to the dedicated yaw controller.
        startYawInPlace(final_yaw_, planner_manager_->pp_.max_yaw_rate_, true);
        break;
      }
      else if (t_cur > replan_thresh_ || (!touch_the_goal && close_to_current_traj_end)) // case 3: time to perform next replan
      {
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }
      // ROS_ERROR("AAAA");
      if (enable_stuck_detect_)
      {
        /* Avoid getting stuck wandering around large obstacles */
        static bool baseline_initialized = false;
        if (touch_the_goal)
        {
          static double last_proj_len = 0.0;
          static Eigen::Vector3d baseline_origin = odom_pos_;
          static Eigen::Vector3d last_goal_when_baseline = final_goal_;
          if (!baseline_initialized || (last_goal_when_baseline - final_goal_).norm() > 0.1)
          {
            baseline_origin = odom_pos_;
            last_goal_when_baseline = final_goal_;
            last_proj_len = 0.0;
            baseline_initialized = true;
          }
          Eigen::Vector3d cur_pos = odom_pos_;
          Eigen::Vector3d global2cur = cur_pos - baseline_origin;
          Eigen::Vector3d proj_pos = projectPointToLineSegment(baseline_origin, final_goal_, cur_pos);
          double proj_len = (proj_pos - baseline_origin).norm();
          if (proj_len - last_proj_len < TARGET_STUCK_THRESH)
          {
            if (ros::Time::now().toSec() - last_target_change_time_ > TARGET_STUCK_TIME)
            {
              ROS_WARN("Drone stuck! Obstacle too large and near final goal. Emergency stop.");
              need_hover_stop_ = true;
              flag_escape_emergency_ = true;
              changeFSMExecState(EMERGENCY_STOP, "STUCK_DETECT");
            }
          }
          else
          {
            last_proj_len = proj_len;
            last_target_change_time_ = ros::Time::now().toSec();
          }

          if (global2cur.norm() > planning_horizon_ * M_SQRT2)
          {
            ROS_WARN("Drone stuck! The drone flew too far out of its way . Emergency stop.");
            need_hover_stop_ = true;
            flag_escape_emergency_ = true;
            changeFSMExecState(EMERGENCY_STOP, "STUCK_DETECT");
          }
        }
        else
        {
          baseline_initialized = false;
          if ((local_target_pt_ - last_local_target_pos_).norm() < TARGET_STUCK_THRESH)
          {
            if (ros::Time::now().toSec() - last_target_change_time_ > TARGET_STUCK_TIME)
            {
              ROS_WARN("Drone stuck! Obstacle too large. Emergency stop.");
              need_hover_stop_ = true;
              flag_escape_emergency_ = true;
              changeFSMExecState(EMERGENCY_STOP, "STUCK_DETECT");
            }
          }
          else
          {
            last_local_target_pos_ = local_target_pt_;
            last_target_change_time_ = ros::Time::now().toSec();
          }
        }
      }
      break;
    }

    case YAW_IN_PLACE:
    {
      const double elapsed = (ros::Time::now() - yaw_in_place_start_time_).toSec();
      const double yaw_error = normalizeYaw(yaw_in_place_cmd_.target_yaw - odom_yaw_);
      const bool fresh_odom = (ros::Time::now() - last_odom_time_).toSec() <= 0.5;
      const bool settled = fresh_odom &&
          std::abs(yaw_error) <= planner_manager_->pp_.terminal_yaw_tolerance_ &&
          std::abs(odom_yaw_rate_) <= 3.0 * M_PI / 180.0;
      yaw_in_place_cmd_pub_.publish(yaw_in_place_cmd_);
      publishYawInPlaceStatus(traj_utils::YawInPlaceStatus::TURNING);
      if (elapsed >= yaw_in_place_expected_duration_ && settled)
      {
        stopYawInPlace(traj_utils::YawInPlaceStatus::SUCCEEDED);
        if (yaw_in_place_finishes_goal_)
          finishNavigation();
        else
          changeFSMExecState(WAIT_TARGET, "YAW_FINISHED");
      }
      else if (!fresh_odom ||
               elapsed >= yaw_in_place_expected_duration_ + yaw_in_place_settle_timeout_)
      {
        stopYawInPlace(traj_utils::YawInPlaceStatus::TIMED_OUT);
        have_target_ = false;
        have_trigger_ = false;
        changeFSMExecState(WAIT_TARGET, "YAW_TIMEOUT");
      }
      break;
    }

    case EMERGENCY_STOP:
    {
      if (flag_escape_emergency_) // Avoiding repeated calls
      {
        // ROS_INFO("flag_escape_emergency_ odom_pos: (%.2f, %.2f, %.2f), odom_vel: (%.2f, %.2f, %.2f)", odom_pos_.x(), odom_pos_.y(), odom_pos_.z(), odom_vel_.x(), odom_vel_.y(), odom_vel_.z());
        callEmergencyStop(odom_pos_);
      }
      else
      {
        // ROS_INFO("EMERGENCY_STOP odom_pos: (%.2f, %.2f, %.2f), odom_vel: (%.2f, %.2f, %.2f)", odom_pos_.x(), odom_pos_.y(), odom_pos_.z(), odom_vel_.x(), odom_vel_.y(), odom_vel_.z());
        if (enable_fail_safe_ && !need_hover_stop_ && odom_vel_.norm() < 0.1)
        {
          last_target_change_time_ = ros::Time::now().toSec();
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
        }
        else if (enable_fail_safe_ && need_hover_stop_ && odom_vel_.norm() < 0.1)
        {
          ROS_INFO("Exiting EMERGENCY_STOP. Switching to WAIT_TARGET. Need a new target point !!!");
          need_hover_stop_ = false;
          have_target_ = false;
          have_trigger_ = false;
          // planner_manager_->grid_map_->resetNearUnknownCollisionBox();
          changeFSMExecState(WAIT_TARGET, "EMERGENCY_EXIT");
        }
      }

      flag_escape_emergency_ = false;
      break;
    }
    }
    data_disp_.header.stamp = ros::Time::now();
    data_disp_pub_.publish(data_disp_);
    // ROS_WARN("flag_escape_emergency_2 = %d", (int)flag_escape_emergency_);

  force_return:;
    finishProcess();
    exec_timer_.start();
  }
  bool DiffReplanFSM::yawInPlaceCallback(diff_planner::YawInPlace::Request &request,
                                         diff_planner::YawInPlace::Response &response)
  {
    response.accepted = false;
    if (mapping_only_ || mandatory_stop_ ||
        (exec_state_ != WAIT_TARGET && exec_state_ != YAW_IN_PLACE) ||
        (exec_state_ == WAIT_TARGET && have_target_) ||
        (exec_state_ == YAW_IN_PLACE && yaw_in_place_finishes_goal_))
    {
      response.message = "Planner is busy, stopped, or in mapping-only mode";
      return true;
    }
    const double rate = request.max_yaw_rate == 0.0
                            ? planner_manager_->pp_.max_yaw_rate_ : request.max_yaw_rate;
    if (!std::isfinite(request.target_yaw) || !std::isfinite(rate) || rate <= 0.0 ||
        rate > planner_manager_->pp_.max_yaw_rate_)
    {
      response.message = "Invalid yaw/rate; use 0 < rate <= manager/max_yaw_rate (0 selects default)";
      return true;
    }
    if (!have_odom_ || (ros::Time::now() - last_odom_time_).toSec() > 0.5 ||
        odom_vel_.norm() > yaw_in_place_stop_speed_)
    {
      response.message = "Fresh stationary odometry is required";
      return true;
    }
    response.accepted = startYawInPlace(request.target_yaw, rate, false);
    response.message = response.accepted ? "Yaw request accepted" : "Yaw request rejected";
    return true;
  }

  bool DiffReplanFSM::startYawInPlace(double target_yaw, double max_yaw_rate,
                                      bool finishes_goal)
  {
    if (!have_odom_ || !std::isfinite(target_yaw) ||
        !std::isfinite(max_yaw_rate) || max_yaw_rate <= 0.0 ||
        (ros::Time::now() - last_odom_time_).toSec() > 0.5 ||
        odom_vel_.norm() > yaw_in_place_stop_speed_)
      return false;

    if (exec_state_ == YAW_IN_PLACE)
      stopYawInPlace(traj_utils::YawInPlaceStatus::PREEMPTED);
    yaw_in_place_cmd_.target_yaw = normalizeYaw(target_yaw);
    yaw_in_place_cmd_.max_yaw_rate = max_yaw_rate;
    // Automatic completion holds the executable trajectory endpoint; a
    // standalone request starts at current odometry, even before first flight.
    const Eigen::Vector3d hold_position = finishes_goal
        ? planner_manager_->traj_.local_traj.traj.getPos(planner_manager_->traj_.local_traj.duration)
        : odom_pos_;
    yaw_in_place_cmd_.hold_position.x = hold_position.x();
    yaw_in_place_cmd_.hold_position.y = hold_position.y();
    yaw_in_place_cmd_.hold_position.z = hold_position.z();
    yaw_in_place_cmd_.start_yaw = odom_yaw_;
    yaw_in_place_cmd_.cancel = false;
    yaw_in_place_finishes_goal_ = finishes_goal;
    yaw_in_place_expected_duration_ =
        std::abs(normalizeYaw(target_yaw - odom_yaw_)) / max_yaw_rate;
    yaw_in_place_start_time_ = ros::Time::now();
    replan_fail_count_ = 0;
    planner_manager_->clearReplanStitch();
    yaw_in_place_cmd_pub_.publish(yaw_in_place_cmd_);
    publishYawInPlaceStatus(traj_utils::YawInPlaceStatus::TURNING);
    changeFSMExecState(YAW_IN_PLACE, "YAW_START");
    return true;
  }

  void DiffReplanFSM::publishYawInPlaceStatus(uint8_t status)
  {
    traj_utils::YawInPlaceStatus msg;
    msg.state = status;
    msg.target_yaw = yaw_in_place_cmd_.target_yaw;
    msg.yaw_error = have_odom_ ? normalizeYaw(msg.target_yaw - odom_yaw_) : 0.0;
    yaw_in_place_status_pub_.publish(msg);
  }

  void DiffReplanFSM::stopYawInPlace(uint8_t status)
  {
    yaw_in_place_cmd_.cancel = true;
    yaw_in_place_cmd_pub_.publish(yaw_in_place_cmd_);
    publishYawInPlaceStatus(status);
  }

  void DiffReplanFSM::finishNavigation()
  {
    have_target_ = false;
    have_trigger_ = false;
    changeFSMExecState(WAIT_TARGET, "GOAL_FINISHED");
    if (target_type_ == TARGET_TYPE::PRESET_TARGET ||
        target_type_ == TARGET_TYPE::PRESET_TARGET_BATCH)
    {
      wpt_id_ = 0;
      planNextWaypoint(wps_[wpt_id_], false, true,
                       target_type_ == TARGET_TYPE::PRESET_TARGET_BATCH);
    }
  }

  void DiffReplanFSM::finishProcess()
  {
    if (replan_fail_count_ > MAX_REPLAN_FAIL_COUNT)
    {
      ROS_WARN("replan fail too much. Emergency stop.");
      replan_fail_count_ = 0;
      // need_hover_stop_ = true;
      flag_escape_emergency_ = true;
      changeFSMExecState(EMERGENCY_STOP, "finishProcess");
    }

    std_msgs::UInt8 state_msg;
    state_msg.data = static_cast<uint8_t>(exec_state_);
    fsm_state_pub_.publish(state_msg);
  }

  void DiffReplanFSM::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call)
  {

    if (new_state == exec_state_)
      continously_called_times_++;
    else
      continously_called_times_ = 1;

    static string state_str[8] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START", "YAW_IN_PLACE"};
    int pre_s = int(exec_state_);
    if (exec_state_ == YAW_IN_PLACE && new_state != YAW_IN_PLACE &&
        !yaw_in_place_cmd_.cancel)
      stopYawInPlace(traj_utils::YawInPlaceStatus::PREEMPTED);
    exec_state_ = new_state;
    cout << "[" + pos_call + "]"
         << "Drone:" << planner_manager_->pp_.drone_id << ", from " + state_str[pre_s] + " to " + state_str[int(new_state)] << endl;
  }

  void DiffReplanFSM::printFSMExecState()
  {
    static string state_str[8] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START", "YAW_IN_PLACE"};

    cout << "\r[FSM]: state: " + state_str[int(exec_state_)] << ", Drone:" << planner_manager_->pp_.drone_id;

    // some warnings
    if (!have_odom_ || !have_target_ || !have_trigger_ || (planner_manager_->pp_.drone_id >= 1 && !have_recv_pre_agent_))
    {
      cout << ". Waiting for ";
    }
    if (!have_odom_)
    {
      cout << "odom,";
    }
    if (!have_target_)
    {
      cout << "target,";
    }
    if (!have_trigger_)
    {
      cout << "trigger,";
    }
    if (planner_manager_->pp_.drone_id >= 1 && !have_recv_pre_agent_)
    {
      cout << "prev traj,";
    }

    cout << endl;
  }

  std::pair<int, DiffReplanFSM::FSM_EXEC_STATE> DiffReplanFSM::timesOfConsecutiveStateCalls()
  {
    return std::pair<int, FSM_EXEC_STATE>(continously_called_times_, exec_state_);
  }

  void DiffReplanFSM::checkCollisionCallback(const ros::TimerEvent &e)
  {
    // check ground height by the way
    if (enable_ground_height_measurement_)
    {
      double height;
      measureGroundHeight(height);
    }

    // A pure yaw reference has no position trajectory to sample.
    if (exec_state_ == YAW_IN_PLACE)
    {
      if (planner_manager_->grid_map_->getOdomDepthTimeout())
      {
        flag_escape_emergency_ = true;
        need_hover_stop_ = true;
        changeFSMExecState(EMERGENCY_STOP, "YAW_DEPTH_LOST");
      }
      return;
    }

    /* --------- collision check data ---------- */
    LocalTrajData *info = &planner_manager_->traj_.local_traj;
    auto map = planner_manager_->grid_map_;
    const double t_cur = ros::Time::now().toSec() - info->start_time;
    PtsChk_t pts_chk = info->pts_chk;

    if (exec_state_ == WAIT_TARGET || exec_state_ == EMERGENCY_STOP || info->traj_id <= 0)
      return;

    /* ---------- check lost of depth ---------- */
    if (map->getOdomDepthTimeout())
    {
      ROS_ERROR("Depth Lost! EMERGENCY_STOP");
      enable_fail_safe_ = false;
      changeFSMExecState(EMERGENCY_STOP, "SAFETY");
    }

    /* ---------- check trajectory ---------- */
    double t_temp = t_cur; // t_temp will be changed in the next function!
    int i_start = info->traj.locatePieceIdx(t_temp);

    if (i_start >= (int)pts_chk.size())
    {
      return;
    }
    size_t j_start = 0;
    for (; i_start < (int)pts_chk.size(); ++i_start)
    {
      for (j_start = 0; j_start < pts_chk[i_start].size(); ++j_start)
      {
        if (pts_chk[i_start][j_start].first > t_cur)
        {
          goto find_ij_start;
        }
      }
    }
  find_ij_start:;

    const bool touch_the_end = ((local_target_pt_ - final_goal_).norm() < 1e-2);
    size_t i_end = touch_the_end ? pts_chk.size() : pts_chk.size() * 3 / 4;
    for (size_t i = i_start; i < i_end; ++i)
    {
      for (size_t j = j_start; j < pts_chk[i].size(); ++j)
      {

        double t = pts_chk[i][j].first;
        Eigen::Vector3d p = pts_chk[i][j].second;

        bool dangerous = false;
        dangerous |= map->getInflateOccupancy(p);

        for (size_t id = 0; id < planner_manager_->traj_.swarm_traj.size(); id++)
        {
          if ((planner_manager_->traj_.swarm_traj.at(id).drone_id != (int)id) ||
              (planner_manager_->traj_.swarm_traj.at(id).drone_id == planner_manager_->pp_.drone_id))
          {
            continue;
          }

          double t_X = t + (info->start_time - planner_manager_->traj_.swarm_traj.at(id).start_time);
          if (t_X > 0 && t_X < planner_manager_->traj_.swarm_traj.at(id).duration)
          {
            Eigen::Vector3d swarm_pridicted = planner_manager_->traj_.swarm_traj.at(id).traj.getPos(t_X);
            double dist = (p - swarm_pridicted).norm();
            double allowed_dist = planner_manager_->getSwarmClearance() + planner_manager_->traj_.swarm_traj.at(id).des_clearance;
            if (dist < allowed_dist)
            {
              ROS_WARN("swarm distance between drone %d and drone %d is %f, too close!",
                       planner_manager_->pp_.drone_id, (int)id, dist);
              dangerous = true;
              break;
            }
          }
        }

        if (dangerous)
        {
          /* Handle the collided case immediately */
          planner_manager_->keep_last_traj_ = false;
          if (planFromLocalTraj()) // Make a chance
          {
            ROS_INFO("Plan success when detect collision. %f", t / info->duration);
            changeFSMExecState(EXEC_TRAJ, "SAFETY");
            flag_escape_emergency_ = true;
            return;
          }
          else
          {
            if (t - t_cur < emergency_time_) // 0.8s of emergency time
            {
              ROS_WARN("Emergency stop! time=%f", t - t_cur);
              flag_escape_emergency_ = true;
              changeFSMExecState(EMERGENCY_STOP, "SAFETY");
            }
            else
            {
              ROS_WARN("current traj in collision, replan.");
              changeFSMExecState(REPLAN_TRAJ, "SAFETY");
            }
            return;
          }
          break;
        }
      }
      j_start = 0;
    }
  }

  bool DiffReplanFSM::callEmergencyStop(Eigen::Vector3d stop_pos)
  {

    const Eigen::Vector3d stop_yaw_state(odom_yaw_, odom_yaw_rate_, 0.0);
    planner_manager_->EmergencyStop(stop_pos, stop_yaw_state);

    traj_utils::PolyTraj poly_msg;
    traj_utils::MINCOTraj MINCO_msg;
    if (!polyTraj2ROSMsg(poly_msg, MINCO_msg))
      return false;
    poly_traj_pub_.publish(poly_msg);
    broadcast_ploytraj_pub_.publish(MINCO_msg);
    return true;
  }

  bool DiffReplanFSM::callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj)
  {
    if (mondify_final_goal_ &&
        planner_manager_->grid_map_->getBiggerInflateOccupancy(final_goal_) != 0)
    {
      if (!mondifyInCollisionFinalGoal())
      {
        ROS_ERROR("Unable to replan: occupied final goal has no usable free "
                  "replacement within 3 m or along the global trajectory.");
        return false;
      }
      ROS_WARN("Successfully modified final_goal in callReboundReplan !!!");
    }
    planner_manager_->getLocalTarget(
        planning_horizon_, start_pt_, final_goal_,
        local_target_pt_, local_target_vel_,
        catch_goal_);

    bool plan_success = planner_manager_->reboundReplan(
        start_pt_, start_vel_, start_acc_,
        local_target_pt_, local_target_vel_,
        (have_new_target_ || flag_use_poly_init),
        flag_randomPolyTraj, catch_goal_, start_yaw_state_,
        final_yaw_valid_, final_yaw_);

    have_new_target_ = false;

    if (plan_success)
    {
      traj_utils::PolyTraj poly_msg;
      traj_utils::MINCOTraj MINCO_msg;
      if (!polyTraj2ROSMsg(poly_msg, MINCO_msg))
        return false;
      poly_traj_pub_.publish(poly_msg);
      broadcast_ploytraj_pub_.publish(MINCO_msg);
    }

    return plan_success;
  }

  bool DiffReplanFSM::planFromGlobalTraj(const int trial_times /*=1*/) // zx-todo
  {
    if (!first_plan_unknown_inf_cleared_)
    {
      first_plan_unknown_inf_cleared_ = true;
      planner_manager_->grid_map_->clearUnknownInflateInBox(odom_pos_);
    }

    // Keep the continuous odometry position instead of snapping a valid start to a voxel center.
    const auto &grid = planner_manager_->grid_map_;
    Eigen::Vector3d local_start_pt = odom_pos_;
    if (grid->isUnknown(odom_pos_) ||
        grid->getInflateOccupancyWithAllUnknownInfBigger(odom_pos_) != 0)
    {
      const double start_shift_max_dist = 3.0;
      if (!grid->getNearestInflateFreePoint(odom_pos_, local_start_pt, start_shift_max_dist))
      {
        ROS_ERROR("[DiffReplanFSM] Local start point is deeply occupied, cannot find free cell within %.1fm.",
                  start_shift_max_dist);
        return false;
      }
      if ((local_start_pt - odom_pos_).norm() > 1e-2)
      {
        ROS_WARN("[DiffReplanFSM] Shift planning start from odom (%.2f, %.2f, %.2f) to (%.2f, %.2f, %.2f), dist=%.3f",
                 odom_pos_.x(), odom_pos_.y(), odom_pos_.z(),
                 local_start_pt.x(), local_start_pt.y(), local_start_pt.z(), (local_start_pt - odom_pos_).norm());
      }
    }
    start_pt_ = local_start_pt;
    start_vel_ = odom_vel_;
    start_acc_.setZero();
    start_yaw_state_ << odom_yaw_, odom_yaw_rate_, 0.0;

    bool flag_random_poly_init;
    if (timesOfConsecutiveStateCalls().first == 1)
      flag_random_poly_init = false;
    else
      flag_random_poly_init = true;

    for (int i = 0; i < trial_times; i++)
    {
      if (callReboundReplan(true, flag_random_poly_init))
      {
        return true;
      }
    }
    return false;
  }

  bool DiffReplanFSM::planFromLocalTraj(const int trial_times /*=1*/)
  {
    planner_manager_->clearReplanStitch();

    LocalTrajData *info = &planner_manager_->traj_.local_traj;
    const double replan_start_WT = ros::Time::now().toSec();
    double t_cur = replan_start_WT - info->start_time;
    t_cur = std::max(0.0, std::min(info->duration, t_cur));

    const double forward_dt = planner_manager_->pp_.replan_forward_dt_;
    double t_replan_state = t_cur + forward_dt;
    bool use_stitch = (info->traj_id > 0 && info->duration > 1e-3 &&
                       t_replan_state < info->duration - 1e-3);
    if (!use_stitch)
    {
      t_replan_state = t_cur;
    }
    else
    {
      planner_manager_->beginReplanStitch(replan_start_WT, t_cur, t_replan_state);
    }

    start_pt_ = info->traj.getPos(t_replan_state);
    start_vel_ = info->traj.getVel(t_replan_state);
    start_acc_ = info->traj.getAcc(t_replan_state);

    const LocalTrajData *yaw_info = &planner_manager_->traj_.yaw_traj;
    if (yaw_info->traj.getPieceNum() > 0 &&
        t_replan_state <= yaw_info->duration + 1e-6)
    {
      const double yaw_t = std::max(0.0, std::min(yaw_info->duration, t_replan_state));
      start_yaw_state_ << yaw_info->traj.getPos(yaw_t)(0),
          yaw_info->traj.getVel(yaw_t)(0),
          yaw_info->traj.getAcc(yaw_t)(0);
      ROS_INFO("[DiffPlanner] yaw replan state from previous trajectory at t=%.3f: "
               "yaw=%.3f, rate=%.3f, acc=%.3f",
               yaw_t, start_yaw_state_(0), start_yaw_state_(1), start_yaw_state_(2));
    }
    else
    {
      start_yaw_state_ << odom_yaw_, odom_yaw_rate_, 0.0;
      ROS_WARN("[DiffPlanner] previous yaw trajectory unavailable; use odometry yaw state.");
    }

    bool success = callReboundReplan(false, false);

    // if (!success)
    // {
    //   success = callReboundReplan(true, false);
    //   if (!success)
    //   {
    //     for (int i = 0; i < trial_times; i++)
    //     {
    //       success = callReboundReplan(true, true);
    //       if (success)
    //         break;
    //     }
    //   }
    // }

    if (!success)
      planner_manager_->clearReplanStitch();

    return success;
  }
  bool DiffReplanFSM::planNextWaypoint(const Eigen::Vector3d next_wp, bool flag_2replan,
                                       bool keep_local_exec_traj,
                                       bool use_all_preset_waypoints)
  {
    if (exec_state_ == YAW_IN_PLACE)
    {
      // A new navigation goal preempts yaw and plans from current odometry.
      changeFSMExecState(WAIT_TARGET, "YAW_NEW_GOAL");
      have_target_ = false;
    }
    bool success = false;
    std::vector<Eigen::Vector3d> one_pt_wps;
    if (use_all_preset_waypoints && !wps_.empty())
    {
      const Eigen::Vector3d batch_start_pos = odom_pos_;
      const int piece_cap = std::max(batch_max_global_pieces_,
                                     static_cast<int>(wps_.size()));

      auto buildDenseWaypoints = [&](const double requested_spacing)
      {
        double effective_spacing = std::max(0.05, requested_spacing);
        std::vector<int> subdivisions(wps_.size(), 1);

        for (int adjust = 0; adjust < 12; ++adjust)
        {
          int total_pieces = 0;
          Eigen::Vector3d segment_start = batch_start_pos;
          for (size_t i = 0; i < wps_.size(); ++i)
          {
            const double length = (wps_[i] - segment_start).norm();
            subdivisions[i] = std::max(1, static_cast<int>(std::ceil(length / effective_spacing)));
            total_pieces += subdivisions[i];
            segment_start = wps_[i];
          }
          if (total_pieces <= piece_cap)
            break;
          effective_spacing *= 1.05 * static_cast<double>(total_pieces) / piece_cap;
        }

        std::vector<Eigen::Vector3d> dense_waypoints;
        dense_waypoints.reserve(piece_cap);
        Eigen::Vector3d segment_start = batch_start_pos;
        Eigen::Vector3d last_sample = batch_start_pos;
        for (size_t i = 0; i < wps_.size(); ++i)
        {
          const Eigen::Vector3d segment_end = wps_[i];
          const int sample_num = subdivisions[i];
          for (int k = 1; k <= sample_num; ++k)
          {
            const double ratio = static_cast<double>(k) / sample_num;
            const Eigen::Vector3d sample =
                segment_start + ratio * (segment_end - segment_start);
            if ((sample - last_sample).norm() > 1e-6)
            {
              dense_waypoints.push_back(sample);
              last_sample = sample;
            }
          }
          segment_start = segment_end;
        }
        return dense_waypoints;
      };

      auto pointToSegmentDistance = [](const Eigen::Vector3d &point,
                                       const Eigen::Vector3d &seg_start,
                                       const Eigen::Vector3d &seg_end)
      {
        const Eigen::Vector3d segment = seg_end - seg_start;
        const double length2 = segment.squaredNorm();
        if (length2 < 1e-12)
          return (point - seg_start).norm();
        const double ratio = std::max(
            0.0, std::min(1.0, (point - seg_start).dot(segment) / length2));
        return (point - (seg_start + ratio * segment)).norm();
      };

      auto trajectoryPolylineDeviation = [&]()
      {
        const poly_traj::Trajectory &trajectory =
            planner_manager_->traj_.global_traj.traj;
        const double duration = trajectory.getTotalDuration();
        double max_deviation = 0.0;
        for (double t = 0.0; t <= duration + 1e-6; t += 0.05)
        {
          const Eigen::Vector3d point = trajectory.getPos(std::min(t, duration));
          double min_distance = std::numeric_limits<double>::infinity();
          Eigen::Vector3d segment_start = batch_start_pos;
          for (const Eigen::Vector3d &segment_end : wps_)
          {
            min_distance = std::min(
                min_distance,
                pointToSegmentDistance(point, segment_start, segment_end));
            segment_start = segment_end;
          }
          max_deviation = std::max(max_deviation, min_distance);
        }
        return max_deviation;
      };

      double spacing = batch_shape_sample_spacing_;
      size_t previous_piece_count = 0;
      double last_max_deviation = std::numeric_limits<double>::infinity();
      for (int attempt = 0; attempt < batch_shape_refine_attempts_; ++attempt)
      {
        std::vector<Eigen::Vector3d> candidate = buildDenseWaypoints(spacing);
        if (candidate.empty())
        {
          ROS_ERROR("Unable to densify preset waypoint polyline.");
          success = false;
          break;
        }
        if (attempt > 0 && candidate.size() <= previous_piece_count)
        {
          ROS_WARN("Batch shape refinement reached the %d-piece cap.", piece_cap);
          break;
        }

        one_pt_wps.swap(candidate);
        previous_piece_count = one_pt_wps.size();
        success = planner_manager_->planGlobalTrajWaypoints(
            batch_start_pos, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
            one_pt_wps, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
            !keep_local_exec_traj, batch_corner_time_scale_);
        if (!success)
          break;

        const double max_deviation = trajectoryPolylineDeviation();
        last_max_deviation = max_deviation;
        ROS_INFO("Batch global trajectory: attempt %d, %zu pieces, spacing %.3fm, max shape deviation %.3fm",
                 attempt + 1, one_pt_wps.size(), spacing, max_deviation);
        if (max_deviation <= batch_shape_tolerance_)
          break;
        spacing *= 0.5;
      }
      if (success && last_max_deviation > batch_shape_tolerance_)
      {
        ROS_WARN("Batch global trajectory remains %.3fm from the user polyline (tolerance %.3fm) after refinement",
                 last_max_deviation, batch_shape_tolerance_);
      }
    }
    else
    {
      one_pt_wps.push_back(next_wp);
      success = planner_manager_->planGlobalTrajWaypoints(
          odom_pos_, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
          one_pt_wps, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
          !keep_local_exec_traj);
    }
    // visualization_->displayGoalPoint(next_wp, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, 0);
    if (success)
    {
      final_goal_ = one_pt_wps.back();
      if (use_all_preset_waypoints)
        wpt_id_ = waypoint_num_ - 1;
      // planner_manager_->grid_map_->setNearUnknownCollisionBoxAtEnd(next_wp);
      /*** display ***/
      constexpr double step_size_t = 0.1;
      int i_end = floor(planner_manager_->traj_.global_traj.duration / step_size_t);
      vector<Eigen::Vector3d> gloabl_traj(i_end);
      for (int i = 0; i < i_end; i++)
      {
        gloabl_traj[i] = planner_manager_->traj_.global_traj.traj.getPos(i * step_size_t);
      }
      have_target_ = true;
      // A successful call always installs a new global trajectory/goal. Keeping
      // the previous local trajectory is only for motion continuity; it must not
      // make the optimizer treat the newly selected waypoint as an ordinary
      // warm-start replan of the old target.
      have_new_target_ = true;
      /*** FSM ***/
      if (exec_state_ != WAIT_TARGET && flag_2replan && exec_state_ != EMERGENCY_STOP)
      {
        ros::Time start_time = ros::Time::now();
        ros::Duration timeout(0.5);
        while (exec_state_ != EXEC_TRAJ)
        {
          ros::spinOnce();
          ros::Duration(0.001).sleep();
          if (ros::Time::now() - start_time > timeout)
          {
            ROS_WARN("Timeout waiting for state to change to EXEC_TRAJ.");
            return false;
          }
        }
        changeFSMExecState(REPLAN_TRAJ, "TRIG");
      }
      else if (exec_state_ == EMERGENCY_STOP)
      {
        return true;
      }
      // visualization_->displayGoalPoint(final_goal_, Eigen::Vector4d(1, 0, 0, 1), 0.3, 0);
      visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    }
    else
    {
      ROS_ERROR("Unable to generate global trajectory!");
    }
    return success;
  }

  // 将推离后的替代目标点回告 user_command(multipoint)。
  // 注意：header.stamp 必须为"发布时刻"，multipoint 用它与最近一次 /goal
  // 发布时间比较来过滤跨航点迟到的旧消息；若填 0 或旧时间戳，回告会被
  // multipoint 全部丢弃，航点巡航会卡在推离点（开源版 P1 修复的根因）。
  void DiffReplanFSM::publishGoalModified(const Eigen::Vector3d &modified_goal)
  {
    geometry_msgs::PoseStamped modified_msg;
    modified_msg.header.stamp = ros::Time::now();
    modified_msg.header.seq = wpt_id_;
    modified_msg.header.frame_id = "modified";
    modified_msg.pose.position.x = modified_goal(0);
    modified_msg.pose.position.y = modified_goal(1);
    modified_msg.pose.position.z = modified_goal(2);
    goal_modified_pub_.publish(modified_msg);

    ROS_INFO("[diff_planner] Goal modified (pushed out) for waypoint %d: -> (%.2f, %.2f, %.2f)",
             wpt_id_, modified_goal(0), modified_goal(1), modified_goal(2));
  }

  bool DiffReplanFSM::mondifyInCollisionFinalGoal()
  {
    if (planner_manager_->grid_map_->getBiggerInflateOccupancy(final_goal_) == 0)
      return false;

    const Eigen::Vector3d orig_goal = final_goal_;
    Eigen::Vector3d nearest_free_pt;
    if (planner_manager_->grid_map_->getNearestBiggerInflateFreePoint(
            orig_goal, nearest_free_pt, kGoalFreeSearchRadius))
    {
      if (!planNextWaypoint(nearest_free_pt, false, true))
      {
        ROS_ERROR("Found nearest BiggerInflate-free point [%.3f, %.3f, %.3f], "
                  "but failed to update the global trajectory.",
                  nearest_free_pt.x(), nearest_free_pt.y(), nearest_free_pt.z());
        return false;
      }

      // 回告 user_command：目标点已被推离（此时 final_goal_ 已被 planNextWaypoint 落盘为替代点）
      publishGoalModified(final_goal_);

      // 推离成功后必须清除 keep_last_traj_ 锁存（实机卡死根因）：
      // 该锁存一旦置位，reboundReplan 会直接 return true（"touch goal" 短路），
      // 后续 REPLAN_TRAJ → planFromLocalTraj → callReboundReplan(false,false)
      // 永远不会为新推离点生成新轨迹，只会反复重发旧推离点的旧轨迹；
      // 无人机悬停在旧推离点（实测距新点约 0.19~0.21m），multipoint 按新推离点
      // 判定到达（next_distance=0.10m）永不满足 → 航点巡航卡死。
      planner_manager_->keep_last_traj_ = false;
      planner_manager_->touch_goal_ = false;

      ROS_INFO("Current in-collision waypoint (%.3f, %.3f, %.3f) has been modified "
               "to nearest BiggerInflate-free point (%.3f, %.3f, %.3f), distance %.3f m",
               orig_goal.x(), orig_goal.y(), orig_goal.z(),
               final_goal_.x(), final_goal_.y(), final_goal_.z(),
               (final_goal_ - orig_goal).norm());
      return true;
    }

    ROS_WARN("Can't find a BiggerInflate-free point within %.1f m of final goal "
             "[%.3f, %.3f, %.3f]; falling back to searching backward along the global trajectory.",
             kGoalFreeSearchRadius, orig_goal.x(), orig_goal.y(), orig_goal.z());

    const double max_vel = planner_manager_->pp_.max_vel_;
    if (max_vel <= 1e-6)
    {
      ROS_ERROR("Can't search backward along global trajectory: max_vel is %.6f.", max_vel);
      return false;
    }

    const double t_step = planner_manager_->grid_map_->getResolution() / max_vel;
    for (double t = planner_manager_->traj_.global_traj.duration; t > 0.0; t -= t_step)
    {
      Eigen::Vector3d fallback_pt = planner_manager_->traj_.global_traj.traj.getPos(t);
      if (planner_manager_->grid_map_->getInflateOccupancyWithAllUnknownInfBigger(fallback_pt) != 0 ||
          planner_manager_->grid_map_->isUnknown(fallback_pt))
        continue;

      // Keep the safety margin used by the previous implementation: when
      // possible, select an additional six sampling steps back on the path.
      for (int i = 6; i > 0; --i)
      {
        const double earlier_t = t - i * t_step;
        if (earlier_t <= 0.0)
          continue;

        const Eigen::Vector3d earlier_pt =
            planner_manager_->traj_.global_traj.traj.getPos(earlier_t);
        if (planner_manager_->grid_map_->getInflateOccupancyWithAllUnknownInfBigger(earlier_pt) == 0 &&
            !planner_manager_->grid_map_->isUnknown(earlier_pt))
        {
          fallback_pt = earlier_pt;
          break;
        }
      }

      if (planNextWaypoint(fallback_pt, false, true))
      {
        // 回告 user_command：目标点已被推离（此时 final_goal_ 已被 planNextWaypoint 落盘为回退点）
        publishGoalModified(final_goal_);

        // 同 3m 搜索分支：清除 keep_last_traj_ 锁存，确保后续局部重规划
        // 真正为新推离点生成轨迹，而不是重发旧轨迹（否则航点巡航卡死）。
        planner_manager_->keep_last_traj_ = false;
        planner_manager_->touch_goal_ = false;

        ROS_INFO("Current in-collision waypoint (%.3f, %.3f, %.3f) has been modified "
                 "by global-trajectory fallback to (%.3f, %.3f, %.3f)",
                 orig_goal.x(), orig_goal.y(), orig_goal.z(),
                 final_goal_.x(), final_goal_.y(), final_goal_.z());
        return true;
      }
    }

    ROS_ERROR("Can't find a usable BiggerInflate-free point along the global trajectory.");
    return false;
  }

  bool DiffReplanFSM::handleNearbyGoal(const Eigen::Vector3d &effective_goal)
  {
    if (exec_state_ == WAIT_TARGET || exec_state_ == YAW_IN_PLACE)
    {
      // Apply the position test after push-out to avoid a zero-length translation.
      if (!final_yaw_valid_ || !have_odom_ ||
          (effective_goal - odom_pos_).norm() > planner_manager_->pp_.executable_endpoint_tolerance_ ||
          !startYawInPlace(final_yaw_, planner_manager_->pp_.max_yaw_rate_, false))
        return false;
      have_target_ = false;
      have_trigger_ = false;
      return true;
    }

    // Repeated manual goals can snap to the same free voxel. Only keep a live,
    // fully executable final approach. EXEC_TRAJ still checks the latest yaw
    // and finishes it at rest if needed.
    if ((exec_state_ != EXEC_TRAJ && exec_state_ != REPLAN_TRAJ) ||
        !have_target_ || have_new_target_ || !planner_manager_->keep_last_traj_ ||
        (effective_goal - final_goal_).norm() > 1e-6)
      return false;

    const auto &traj = planner_manager_->traj_.local_traj;
    if (traj.traj_id <= 0 || traj.traj.getPieceNum() == 0)
      return false;

    const double elapsed = ros::Time::now().toSec() - traj.start_time;
    return elapsed >= 0.0 && elapsed < traj.traj_timeout &&
           std::abs(traj.traj_timeout - traj.duration) <= 1e-5 &&
           (traj.traj.getPos(traj.duration) - effective_goal).norm() <=
               planner_manager_->pp_.executable_endpoint_tolerance_;
  }

  void DiffReplanFSM::waypointCallback(const geometry_msgs::PoseStampedPtr &msg)
  {
    Eigen::Vector3d end_wp(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
    // Eigen::Vector3d end_wp(odom_pos_.x(), odom_pos_.y(), odom_pos_.z() + 80); //这里定死测试背后unknown现象
    if (planner_manager_->grid_map_->getInflateOccupancy(end_wp) == -1)
    {
      ROS_WARN("The goal is outside the safe fence, ignore this goal!");
      return;
    }

    final_yaw_valid_ = extractGoalYaw(msg->pose.orientation, final_yaw_);
    if (final_yaw_valid_)
      ROS_INFO("Received goal: %.3f, %.3f, %.3f, terminal yaw=%.3f rad",
               end_wp(0), end_wp(1), end_wp(2), final_yaw_);
    else
      ROS_INFO("Received goal: %.3f, %.3f, %.3f, terminal yaw=auto",
               end_wp(0), end_wp(1), end_wp(2));

    const bool idle = exec_state_ == WAIT_TARGET || exec_state_ == YAW_IN_PLACE;
    if (planner_manager_->keep_last_traj_ || (idle && have_odom_ && final_yaw_valid_))
    {
      const auto &map = planner_manager_->grid_map_;
      const bool occupied = map->getBiggerInflateOccupancy(end_wp) != 0;
      Eigen::Vector3d effective_goal = end_wp;
      const bool resolved = !occupied ||
          (mondify_final_goal_ && map->getNearestBiggerInflateFreePoint(
              end_wp, effective_goal, kGoalFreeSearchRadius));
      if (resolved && handleNearbyGoal(effective_goal))
      {
        if (occupied)
          publishGoalModified(effective_goal);
        return;
      }
    }

    if (planNextWaypoint(end_wp, true, true))
    {
      last_target_change_time_ = ros::Time::now().toSec();
      have_trigger_ = true;
    }
  }

  void DiffReplanFSM::readGivenWpsAndPlan()
  {
    if (waypoint_num_ <= 0)
    {
      ROS_ERROR("Wrong waypoint_num_ = %d", waypoint_num_);
      return;
    }

    wps_.resize(waypoint_num_);
    for (int i = 0; i < waypoint_num_; i++)
    {
      wps_[i](0) = waypoints_[i][0];
      wps_[i](1) = waypoints_[i][1];
      wps_[i](2) = waypoints_[i][2];
    }

    for (size_t i = 0; i < (size_t)waypoint_num_; i++)
    {
      visualization_->displayGoalPoint(wps_[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
      ros::Duration(0.001).sleep();
    }

    // Plan either the first waypoint only or all preset waypoints in one trajectory.
    wpt_id_ = 0;
    planNextWaypoint(wps_[wpt_id_], true, true,
                     target_type_ == TARGET_TYPE::PRESET_TARGET_BATCH);
  }

  void DiffReplanFSM::mandatoryStopCallback(const std_msgs::Empty &msg)
  {
    mandatory_stop_ = true;
    ROS_ERROR("Received a mandatory stop command!");
    changeFSMExecState(EMERGENCY_STOP, "Mandatory Stop");
    enable_fail_safe_ = false;
  }

  void DiffReplanFSM::odometryCallback(const nav_msgs::OdometryConstPtr &msg)
  {
    odom_pos_(0) = msg->pose.pose.position.x;
    odom_pos_(1) = msg->pose.pose.position.y;
    odom_pos_(2) = msg->pose.pose.position.z;

    odom_vel_(0) = msg->twist.twist.linear.x;
    odom_vel_(1) = msg->twist.twist.linear.y;
    odom_vel_(2) = msg->twist.twist.linear.z;

    const double qx = msg->pose.pose.orientation.x;
    const double qy = msg->pose.pose.orientation.y;
    const double qz = msg->pose.pose.orientation.z;
    const double qw = msg->pose.pose.orientation.w;
    odom_yaw_ = std::atan2(2.0 * (qw * qz + qx * qy),
                           1.0 - 2.0 * (qy * qy + qz * qz));
    odom_yaw_rate_ = msg->twist.twist.angular.z;

    have_odom_ = odom_pos_.allFinite() && odom_vel_.allFinite() &&
                 std::isfinite(odom_yaw_) && std::isfinite(odom_yaw_rate_);
    last_odom_time_ = ros::Time::now();
  }

  void DiffReplanFSM::triggerCallback(const geometry_msgs::PoseStampedPtr &msg)
  {
    have_trigger_ = true;
    cout << "Triggered!" << endl;
  }

  void DiffReplanFSM::RecvBroadcastMINCOTrajCallback(const traj_utils::MINCOTrajConstPtr &msg)
  {
    const size_t recv_id = (size_t)msg->drone_id;
    if ((int)recv_id == planner_manager_->pp_.drone_id) // myself
      return;

    if (msg->drone_id < 0)
    {
      ROS_ERROR("drone_id < 0 is not allowed in a swarm system!");
      return;
    }
    if (msg->order != 5)
    {
      ROS_ERROR("Only support trajectory order equals 5 now!");
      return;
    }
    if (msg->duration.size() != (msg->inner_x.size() + 1))
    {
      ROS_ERROR("WRONG trajectory parameters.");
      return;
    }
    if (planner_manager_->traj_.swarm_traj.size() > recv_id &&
        planner_manager_->traj_.swarm_traj[recv_id].drone_id == (int)recv_id &&
        msg->start_time.toSec() - planner_manager_->traj_.swarm_traj[recv_id].start_time <= 0)
    {
      ROS_WARN("Received drone %d's trajectory out of order or duplicated, abandon it.", (int)recv_id);
      return;
    }

    ros::Time t_now = ros::Time::now();
    if (abs((t_now - msg->start_time).toSec()) > 0.25)
    {

      if (abs((t_now - msg->start_time).toSec()) < 10.0) // 10 seconds offset, more likely to be caused by unsynced system time.
      {
        ROS_WARN("Time stamp diff: Local - Remote Agent %d = %fs",
                 msg->drone_id, (t_now - msg->start_time).toSec());
      }
      else
      {
        ROS_ERROR("Time stamp diff: Local - Remote Agent %d = %fs, swarm time seems not synchronized, abandon!",
                  msg->drone_id, (t_now - msg->start_time).toSec());
        return;
      }
    }

    /* Fill up the buffer */
    if (planner_manager_->traj_.swarm_traj.size() <= recv_id)
    {
      for (size_t i = planner_manager_->traj_.swarm_traj.size(); i <= recv_id; i++)
      {
        LocalTrajData blank;
        blank.drone_id = -1;
        blank.start_time = 0.0;
        planner_manager_->traj_.swarm_traj.push_back(blank);
      }
    }

    if (msg->start_time.toSec() <= planner_manager_->traj_.swarm_traj[recv_id].start_time) // This must be called after buffer fill-up
    {
      ROS_WARN("Old traj received, ignored.");
      return;
    }

    /* Parse and store data */

    int piece_nums = msg->duration.size();
    Eigen::Matrix<double, 3, 3> headState, tailState;
    headState << msg->start_p[0], msg->start_v[0], msg->start_a[0],
        msg->start_p[1], msg->start_v[1], msg->start_a[1],
        msg->start_p[2], msg->start_v[2], msg->start_a[2];
    tailState << msg->end_p[0], msg->end_v[0], msg->end_a[0],
        msg->end_p[1], msg->end_v[1], msg->end_a[1],
        msg->end_p[2], msg->end_v[2], msg->end_a[2];
    Eigen::MatrixXd innerPts(3, piece_nums - 1);
    Eigen::VectorXd durations(piece_nums);
    for (int i = 0; i < piece_nums - 1; i++)
      innerPts.col(i) << msg->inner_x[i], msg->inner_y[i], msg->inner_z[i];
    for (int i = 0; i < piece_nums; i++)
      durations(i) = msg->duration[i];
    poly_traj::MinJerkOpt MJO;
    MJO.reset(headState, tailState, piece_nums);
    MJO.generate(innerPts, durations);

    /* Ignore the trajectories that are far away */
    Eigen::MatrixXd cps_chk = MJO.getInitConstraintPoints(5); // K = 5, such accuracy is sufficient
    bool far_away = true;
    for (int i = 0; i < cps_chk.cols(); ++i)
    {
      if ((cps_chk.col(i) - odom_pos_).norm() < planner_manager_->pp_.planning_horizon_ * 4 / 3) // close to me that can not be ignored
      {
        far_away = false;
        break;
      }
    }
    if (!far_away || !have_recv_pre_agent_) // Accept a far traj if no previous agent received
    {
      poly_traj::Trajectory trajectory = MJO.getTraj();
      planner_manager_->traj_.swarm_traj[recv_id].traj = trajectory;
      planner_manager_->traj_.swarm_traj[recv_id].drone_id = recv_id;
      planner_manager_->traj_.swarm_traj[recv_id].traj_id = msg->traj_id;
      planner_manager_->traj_.swarm_traj[recv_id].start_time = msg->start_time.toSec();
      planner_manager_->traj_.swarm_traj[recv_id].duration = trajectory.getTotalDuration();
      planner_manager_->traj_.swarm_traj[recv_id].start_pos = trajectory.getPos(0.0);
      planner_manager_->traj_.swarm_traj[recv_id].des_clearance = msg->des_clearance;

      /* Check Collision */
      if (planner_manager_->checkCollision(recv_id))
      {
        planner_manager_->keep_last_traj_ = false;
        changeFSMExecState(REPLAN_TRAJ, "SWARM_CHECK");
      }

      /* Check if receive agents have lower drone id */
      if (!have_recv_pre_agent_)
      {
        if ((int)planner_manager_->traj_.swarm_traj.size() >= planner_manager_->pp_.drone_id)
        {
          for (int i = 0; i < planner_manager_->pp_.drone_id; ++i)
          {
            if (planner_manager_->traj_.swarm_traj[i].drone_id != i)
            {
              break;
            }

            have_recv_pre_agent_ = true;
          }
        }
      }
    }
    else
    {
      planner_manager_->traj_.swarm_traj[recv_id].drone_id = -1; // Means this trajectory is invalid
    }
  }

  bool DiffReplanFSM::polyTraj2ROSMsg(traj_utils::PolyTraj &poly_msg, traj_utils::MINCOTraj &MINCO_msg)
  {

    auto data = &planner_manager_->traj_.local_traj;
    auto yaw_data = &planner_manager_->traj_.yaw_traj;
    Eigen::VectorXd durs = data->traj.getDurations();
    Eigen::VectorXd yaw_durs = yaw_data->traj.getDurations();
    int piece_num = data->traj.getPieceNum();
    int yaw_piece_num = yaw_data->traj.getPieceNum();

    if (yaw_piece_num <= 0 || std::abs(data->duration - yaw_data->duration) > 1e-4)
    {
      ROS_ERROR("[DiffPlanner] invalid yaw trajectory: position duration %.6f, yaw duration %.6f",
                data->duration, yaw_data->duration);
      return false;
    }

    poly_msg.drone_id = planner_manager_->pp_.drone_id;
    poly_msg.traj_id = data->traj_id;
    poly_msg.start_time = ros::Time(data->start_time);
    poly_msg.traj_order = 5;
    poly_msg.yaw_order = 5;
    poly_msg.traj_timeout = data->traj_timeout;
    poly_msg.duration.resize(piece_num);
    poly_msg.yaw_duration.resize(yaw_piece_num);
    poly_msg.coef_x.resize(6 * piece_num);
    poly_msg.coef_y.resize(6 * piece_num);
    poly_msg.coef_z.resize(6 * piece_num);
    poly_msg.coef_yaw.resize(6 * yaw_piece_num);
    for (int i = 0; i < piece_num; ++i)
    {
      poly_msg.duration[i] = durs(i);

      poly_traj::CoefficientMat cMat = data->traj.getPiece(i).getCoeffMat();
      int i6 = i * 6;
      for (int j = 0; j < 6; j++)
      {
        poly_msg.coef_x[i6 + j] = cMat(0, j);
        poly_msg.coef_y[i6 + j] = cMat(1, j);
        poly_msg.coef_z[i6 + j] = cMat(2, j);
      }
    }
    for (int i = 0; i < yaw_piece_num; ++i)
    {
      poly_msg.yaw_duration[i] = yaw_durs(i);
      const poly_traj::CoefficientMat cMat = yaw_data->traj.getPiece(i).getCoeffMat();
      const int i6 = i * 6;
      for (int j = 0; j < 6; ++j)
        poly_msg.coef_yaw[i6 + j] = cMat(0, j);
    }

    MINCO_msg.drone_id = planner_manager_->pp_.drone_id;
    MINCO_msg.traj_id = data->traj_id;
    MINCO_msg.start_time = ros::Time(data->start_time);
    MINCO_msg.order = 5; // todo, only support order = 5 now.
    MINCO_msg.duration.resize(piece_num);
    MINCO_msg.des_clearance = planner_manager_->getSwarmClearance();
    Eigen::Vector3d vec;
    vec = data->traj.getPos(0);
    MINCO_msg.start_p[0] = vec(0), MINCO_msg.start_p[1] = vec(1), MINCO_msg.start_p[2] = vec(2);
    vec = data->traj.getVel(0);
    MINCO_msg.start_v[0] = vec(0), MINCO_msg.start_v[1] = vec(1), MINCO_msg.start_v[2] = vec(2);
    vec = data->traj.getAcc(0);
    MINCO_msg.start_a[0] = vec(0), MINCO_msg.start_a[1] = vec(1), MINCO_msg.start_a[2] = vec(2);
    vec = data->traj.getPos(data->duration);
    MINCO_msg.end_p[0] = vec(0), MINCO_msg.end_p[1] = vec(1), MINCO_msg.end_p[2] = vec(2);
    vec = data->traj.getVel(data->duration);
    MINCO_msg.end_v[0] = vec(0), MINCO_msg.end_v[1] = vec(1), MINCO_msg.end_v[2] = vec(2);
    vec = data->traj.getAcc(data->duration);
    MINCO_msg.end_a[0] = vec(0), MINCO_msg.end_a[1] = vec(1), MINCO_msg.end_a[2] = vec(2);
    MINCO_msg.inner_x.resize(piece_num - 1);
    MINCO_msg.inner_y.resize(piece_num - 1);
    MINCO_msg.inner_z.resize(piece_num - 1);
    Eigen::MatrixXd pos = data->traj.getPositions();
    for (int i = 0; i < piece_num - 1; i++)
    {
      MINCO_msg.inner_x[i] = pos(0, i + 1);
      MINCO_msg.inner_y[i] = pos(1, i + 1);
      MINCO_msg.inner_z[i] = pos(2, i + 1);
    }
    for (int i = 0; i < piece_num; i++)
      MINCO_msg.duration[i] = durs[i];
    return true;
  }

  bool DiffReplanFSM::measureGroundHeight(double &height)
  {
    if (planner_manager_->traj_.local_traj.pts_chk.size() < 3) // means planning have not started
    {
      return false;
    }

    auto traj = &planner_manager_->traj_.local_traj;
    auto map = planner_manager_->grid_map_;
    ros::Time t_now = ros::Time::now();

    double forward_t = 2.0 / planner_manager_->pp_.max_vel_; // 2.0m
    double traj_t = (t_now.toSec() - traj->start_time) + forward_t;
    if (traj_t <= traj->duration)
    {
      Eigen::Vector3d forward_p = traj->traj.getPos(traj_t);

      double reso = map->getResolution();
      for (;; forward_p(2) -= reso)
      {
        int ret = map->getOccupancy(forward_p);
        if (ret == -1) // reach map bottom
        {
          return false;
        }
        if (ret == 1) // reach the ground
        {
          height = forward_p(2);

          std_msgs::Float64 height_msg;
          height_msg.data = height;
          ground_height_pub_.publish(height_msg);

          return true;
        }
      }
    }

    return false;
  }
  Eigen::Vector3d DiffReplanFSM::projectPointToLineSegment(const Eigen::Vector3d &a,
                                                           const Eigen::Vector3d &b,
                                                           const Eigen::Vector3d &p)
  {
    double t = 0.0;
    Eigen::Vector3d ab = b - a;
    double ab2 = ab.squaredNorm();
    if (ab2 < 1e-8)
    {
      t = 0.0;
      return a;
    }
    t = (p - a).dot(ab) / ab2;
    if (t < 0.0)
    {
      t = 0.0;
      return a;
    }
    else if (t > 1.0)
    {
      t = 1.0;
      return b;
    }
    return a + t * ab;
  }
} // namespace diff_planner
