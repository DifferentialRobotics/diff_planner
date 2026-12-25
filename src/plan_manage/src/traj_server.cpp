#include <traj_utils/PolyTraj.h>
#include <traj_utils/YawInPlace.h>
#include <optimizer/poly_traj_utils.hpp>
#include <quadrotor_msgs/PositionCommand.h>
#include <std_msgs/Empty.h>
#include <ros/ros.h>

#include <algorithm>
#include <cmath>

using namespace Eigen;

namespace
{
enum class ServerState { IDLE, EXEC_TRAJECTORY, HOLD_ENDPOINT, YAW_IN_PLACE };

ros::Publisher pos_cmd_pub;
quadrotor_msgs::PositionCommand cmd;
boost::shared_ptr<poly_traj::Trajectory> traj_;
boost::shared_ptr<poly_traj::Trajectory> yaw_traj_;
double traj_duration_ = 0.0;
double yaw_duration_ = 0.0;
double traj_timeout_ = 0.0;
ros::Time start_time_(0), heartbeat_time_(0), traj_finish_time_(0);
int traj_id_ = 0;
ServerState server_state_ = ServerState::IDLE;

double endpoint_hold_time_ = 1.0;

Vector3d last_pos_(Vector3d::Zero());
double last_yaw_ = 0.0;
bool yaw_initialized_ = false;
double yaw_target_ = 0.0;
double yaw_max_rate_ = 0.0;
ros::Time yaw_last_time_(0);

double normalizeYaw(double yaw)
{
  return std::atan2(std::sin(yaw), std::cos(yaw));
}

void publishCmd(const Vector3d &p, const Vector3d &v, const Vector3d &a,
                const Vector3d &j, const double yaw, const double yaw_rate)
{
  cmd.header.stamp = ros::Time::now();
  cmd.header.frame_id = "world";
  cmd.trajectory_flag = quadrotor_msgs::PositionCommand::TRAJECTORY_STATUS_READY;
  cmd.trajectory_id = traj_id_;
  cmd.position.x = p.x(); cmd.position.y = p.y(); cmd.position.z = p.z();
  cmd.velocity.x = v.x(); cmd.velocity.y = v.y(); cmd.velocity.z = v.z();
  cmd.acceleration.x = a.x(); cmd.acceleration.y = a.y(); cmd.acceleration.z = a.z();
  cmd.jerk.x = j.x(); cmd.jerk.y = j.y(); cmd.jerk.z = j.z();
  cmd.yaw = normalizeYaw(yaw);
  cmd.yaw_dot = yaw_rate;
  pos_cmd_pub.publish(cmd);
  last_pos_ = p;
}

void heartbeatCallback(const std_msgs::EmptyPtr &)
{
  heartbeat_time_ = ros::Time::now();
}

void polyTrajCallback(const traj_utils::PolyTrajPtr &msg)
{
  if (msg->traj_order != 5 || msg->yaw_order != 5)
  {
    ROS_ERROR("[traj_server] Only fifth-order position and yaw trajectories are supported.");
    return;
  }
  if (msg->duration.empty() || msg->yaw_duration.empty() ||
      msg->duration.size() * 6 != msg->coef_x.size() ||
      msg->duration.size() * 6 != msg->coef_y.size() ||
      msg->duration.size() * 6 != msg->coef_z.size() ||
      msg->yaw_duration.size() * 6 != msg->coef_yaw.size())
  {
    ROS_ERROR("[traj_server] Wrong position or yaw trajectory parameters.");
    return;
  }

  const int piece_num = static_cast<int>(msg->duration.size());
  std::vector<double> durations(piece_num);
  std::vector<poly_traj::CoefficientMat> coefficients(piece_num);
  for (int i = 0; i < piece_num; ++i)
  {
    const int k = i * 6;
    coefficients[i].row(0) << msg->coef_x[k], msg->coef_x[k + 1], msg->coef_x[k + 2], msg->coef_x[k + 3], msg->coef_x[k + 4], msg->coef_x[k + 5];
    coefficients[i].row(1) << msg->coef_y[k], msg->coef_y[k + 1], msg->coef_y[k + 2], msg->coef_y[k + 3], msg->coef_y[k + 4], msg->coef_y[k + 5];
    coefficients[i].row(2) << msg->coef_z[k], msg->coef_z[k + 1], msg->coef_z[k + 2], msg->coef_z[k + 3], msg->coef_z[k + 4], msg->coef_z[k + 5];
    durations[i] = msg->duration[i];
  }

  const int yaw_piece_num = static_cast<int>(msg->yaw_duration.size());
  std::vector<double> yaw_durations(yaw_piece_num);
  std::vector<poly_traj::CoefficientMat> yaw_coefficients(yaw_piece_num);
  for (int i = 0; i < yaw_piece_num; ++i)
  {
    const int k = i * 6;
    yaw_coefficients[i].setZero();
    yaw_coefficients[i].row(0) << msg->coef_yaw[k], msg->coef_yaw[k + 1], msg->coef_yaw[k + 2], msg->coef_yaw[k + 3], msg->coef_yaw[k + 4], msg->coef_yaw[k + 5];
    yaw_durations[i] = msg->yaw_duration[i];
  }

  boost::shared_ptr<poly_traj::Trajectory> new_traj(new poly_traj::Trajectory(durations, coefficients));
  boost::shared_ptr<poly_traj::Trajectory> new_yaw_traj(new poly_traj::Trajectory(yaw_durations, yaw_coefficients));
  const double new_duration = new_traj->getTotalDuration();
  const double new_yaw_duration = new_yaw_traj->getTotalDuration();
  if (std::abs(new_duration - new_yaw_duration) > 1e-3)
  {
    ROS_ERROR("[traj_server] Position/yaw duration mismatch: %.6f vs %.6f", new_duration, new_yaw_duration);
    return;
  }

  traj_ = new_traj;
  yaw_traj_ = new_yaw_traj;
  traj_duration_ = new_duration;
  yaw_duration_ = new_yaw_duration;
  traj_timeout_ = std::isfinite(msg->traj_timeout) && msg->traj_timeout > 0.0
                      ? std::min(static_cast<double>(msg->traj_timeout), traj_duration_)
                      : traj_duration_;
  start_time_ = msg->start_time;
  traj_id_ = msg->traj_id;
  traj_finish_time_ = ros::Time(0);
  server_state_ = ServerState::EXEC_TRAJECTORY;

  if (!yaw_initialized_)
  {
    const double initial_yaw = yaw_traj_->getPos(0.0)(0);
    if (std::isfinite(initial_yaw))
    {
      last_yaw_ = normalizeYaw(initial_yaw);
      yaw_initialized_ = true;
    }
  }
  last_pos_ = traj_->getPos(0.0);
  ROS_INFO("[traj_server] trajectory %d accepted: timeout %.3fs, duration %.3fs",
           traj_id_, traj_timeout_, traj_duration_);
}

void yawInPlaceCallback(const traj_utils::YawInPlaceConstPtr &msg)
{
  const ros::Time now = ros::Time::now();
  if (msg->cancel)
  {
    if (server_state_ == ServerState::YAW_IN_PLACE)
    {
      server_state_ = ServerState::HOLD_ENDPOINT;
      traj_finish_time_ = now;
    }
    return;
  }
  // Translation owns the command stream until its executable prefix ends.
  if (server_state_ == ServerState::EXEC_TRAJECTORY &&
      (now - start_time_).toSec() < traj_timeout_)
    return;
  if (!std::isfinite(msg->target_yaw) || !std::isfinite(msg->max_yaw_rate) ||
      msg->max_yaw_rate <= 0.0 || !std::isfinite(msg->start_yaw) ||
      !std::isfinite(msg->hold_position.x) || !std::isfinite(msg->hold_position.y) ||
      !std::isfinite(msg->hold_position.z))
  {
    ROS_WARN_THROTTLE(1.0, "[traj_server] Invalid yaw-in-place command rejected");
    return;
  }
  if (server_state_ != ServerState::YAW_IN_PLACE)
  {
    last_pos_ << msg->hold_position.x, msg->hold_position.y, msg->hold_position.z;
    // Preserve a live reference across trajectory/yaw handover. With no live
    // command (including first use), initialize from the supplied odometry yaw.
    if (!yaw_initialized_ || server_state_ == ServerState::IDLE)
      last_yaw_ = normalizeYaw(msg->start_yaw);
    yaw_initialized_ = true;
    yaw_last_time_ = now;
  }
  yaw_target_ = normalizeYaw(msg->target_yaw);
  yaw_max_rate_ = msg->max_yaw_rate;
  server_state_ = ServerState::YAW_IN_PLACE;
}

void cmdCallback(const ros::TimerEvent &)
{
  if (heartbeat_time_.toSec() <= 1e-5)
    return;
  const ros::Time now = ros::Time::now();
  if ((now - heartbeat_time_).toSec() > 0.5)
  {
    ROS_ERROR_THROTTLE(1.0, "[traj_server] Lost heartbeat from planner.");
    server_state_ = ServerState::IDLE;
    if (yaw_initialized_)
      publishCmd(last_pos_, Vector3d::Zero(), Vector3d::Zero(), Vector3d::Zero(), last_yaw_, 0.0);
    return;
  }

  if (server_state_ == ServerState::YAW_IN_PLACE)
  {
    // Cap callback delays so a stalled timer cannot jump the yaw reference.
    const double dt = std::max(0.0, std::min(0.05, (now - yaw_last_time_).toSec()));
    yaw_last_time_ = now;
    const double error = normalizeYaw(yaw_target_ - last_yaw_);
    const double max_step = yaw_max_rate_ * dt;
    const bool reached = std::abs(error) <= max_step;
    last_yaw_ = normalizeYaw(last_yaw_ + (reached ? error : std::copysign(max_step, error)));
    const double rate = reached ? 0.0 : std::copysign(yaw_max_rate_, error);
    publishCmd(last_pos_, Vector3d::Zero(), Vector3d::Zero(), Vector3d::Zero(), last_yaw_, rate);
    // Keep holding the reached reference until the FSM confirms odometry has
    // settled or cancels. Repeated requests must not restart interpolation.
    return;
  }

  if (server_state_ == ServerState::EXEC_TRAJECTORY)
  {
    const double t_cur = (now - start_time_).toSec();
    if (t_cur < 0.0)
      return;
    if (t_cur < traj_timeout_)
    {
      const Vector3d pos = traj_->getPos(t_cur);
      const Vector3d vel = traj_->getVel(t_cur);
      const Vector3d acc = traj_->getAcc(t_cur);
      const Vector3d jerk = traj_->getJer(t_cur);
      const double yaw_t = std::min(t_cur, yaw_duration_);
      double yaw = yaw_traj_->getPos(yaw_t)(0);
      double yaw_rate = yaw_traj_->getVel(yaw_t)(0);
      if (!std::isfinite(yaw) || !std::isfinite(yaw_rate))
      {
        ROS_ERROR_THROTTLE(1.0, "[traj_server] Non-finite optimized yaw state; hold previous yaw.");
        yaw = last_yaw_;
        yaw_rate = 0.0;
      }
      last_yaw_ = normalizeYaw(yaw);
      yaw_initialized_ = true;
      publishCmd(pos, vel, acc, jerk, yaw, yaw_rate);
      return;
    }

    last_pos_ = traj_->getPos(traj_timeout_);
    const double final_yaw = yaw_traj_->getPos(std::min(traj_timeout_, yaw_duration_))(0);
    if (std::isfinite(final_yaw))
      last_yaw_ = normalizeYaw(final_yaw);
    traj_finish_time_ = now;
    server_state_ = ServerState::HOLD_ENDPOINT;
    ROS_INFO("[traj_server] trajectory %d finished at yaw %.3f", traj_id_, last_yaw_);
  }

  if (server_state_ == ServerState::HOLD_ENDPOINT)
  {
    if (traj_finish_time_.toSec() <= 1e-5 || (now - traj_finish_time_).toSec() <= endpoint_hold_time_)
      publishCmd(last_pos_, Vector3d::Zero(), Vector3d::Zero(), Vector3d::Zero(), last_yaw_, 0.0);
    else
      server_state_ = ServerState::IDLE;
  }
}
} // namespace

int main(int argc, char **argv)
{
  ros::init(argc, argv, "traj_server");
  ros::NodeHandle nh("~");
  ros::Subscriber poly_traj_sub = nh.subscribe("planning/trajectory", 10, polyTrajCallback);
  ros::Subscriber heartbeat_sub = nh.subscribe("heartbeat", 10, heartbeatCallback);
  ros::Subscriber yaw_sub = nh.subscribe("planning/yaw_in_place_cmd", 10, yawInPlaceCallback);
  pos_cmd_pub = nh.advertise<quadrotor_msgs::PositionCommand>("position_cmd", 50);
  nh.param("traj_server/endpoint_hold_time", endpoint_hold_time_, 1.0);
  endpoint_hold_time_ = std::max(0.0, endpoint_hold_time_);

  ros::Timer cmd_timer = nh.createTimer(ros::Duration(0.01), cmdCallback);
  ros::Duration(1.0).sleep();
  ROS_INFO("[traj_server] ready");
  ros::spin();
  return 0;
}
