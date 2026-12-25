#include <plan_manage/trajectory_visualizer.h>

#include <optimizer/poly_traj_utils.hpp>

#include <cmath>

namespace
{
template <typename Arr3>
bool isFinite3(const Arr3 &v)
{
  return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

bool isValidRosPoint(const geometry_msgs::Point &p)
{
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

bool validateMincoTraj(const traj_utils::MINCOTraj &traj, int &piece_nums)
{
  piece_nums = static_cast<int>(traj.duration.size());
  if (piece_nums < 1)
    return false;

  if (!isFinite3(traj.start_p) || !isFinite3(traj.start_v) || !isFinite3(traj.start_a))
    return false;
  if (!isFinite3(traj.end_p) || !isFinite3(traj.end_v) || !isFinite3(traj.end_a))
    return false;

  for (int j = 0; j < piece_nums; ++j)
  {
    if (!std::isfinite(traj.duration[j]) || traj.duration[j] <= 1e-6)
      return false;
  }

  if (piece_nums > 1)
  {
    if (static_cast<int>(traj.inner_x.size()) < piece_nums - 1 ||
        static_cast<int>(traj.inner_y.size()) < piece_nums - 1 ||
        static_cast<int>(traj.inner_z.size()) < piece_nums - 1)
      return false;

    for (int j = 0; j < piece_nums - 1; ++j)
    {
      if (!std::isfinite(traj.inner_x[j]) || !std::isfinite(traj.inner_y[j]) ||
          !std::isfinite(traj.inner_z[j]))
        return false;
    }
  }

  return true;
}

void appendClearMarkers(visualization_msgs::MarkerArray &array, int drone_id)
{
  const std::vector<std::string> nss = {
      "drone_" + std::to_string(drone_id) + "_path",
      "drone_" + std::to_string(drone_id) + "_points",
      "drone_" + std::to_string(drone_id) + "_start",
      "drone_" + std::to_string(drone_id) + "_end",
  };
  for (const auto &ns : nss)
  {
    visualization_msgs::Marker clear;
    clear.header.frame_id = "world";
    clear.header.stamp = ros::Time::now();
    clear.ns = ns;
    clear.action = visualization_msgs::Marker::DELETEALL;
    array.markers.push_back(clear);
  }
}
}  // namespace

TrajectoryVisualizer::TrajectoryVisualizer(ros::NodeHandle &nh, ros::NodeHandle &nh_private)
    : nh_(nh), nh_private_(nh_private)
{
  nh_private_.param<int>("num_drones", num_drones_, 5);
  nh_private_.param<std::string>("bridge_topic", bridge_topic_, "/bridge/broadcast_traj_from_planner");
  nh_private_.param<std::string>("local_topic", local_topic_, "/broadcast_traj_from_planner");
  nh_private_.param<std::string>("output_topic", output_topic_, "/trajectory_visualization");
  nh_private_.param<double>("update_rate", update_rate_, 0.2);
  nh_private_.param<double>("sample_interval", sample_interval_, 0.2);

  drone_buffers_.reserve(num_drones_);
  for (int i = 0; i < num_drones_; ++i)
    drone_buffers_.emplace_back(std::make_shared<DroneTrajectoryBuffer>(i));

  bridge_traj_sub_ =
      nh_.subscribe(bridge_topic_, 100, &TrajectoryVisualizer::trajCallback, this);
  local_traj_sub_ =
      nh_.subscribe(local_topic_, 100, &TrajectoryVisualizer::trajCallback, this);
  marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>(output_topic_, 1);

  update_timer_ =
      nh_.createTimer(ros::Duration(update_rate_), &TrajectoryVisualizer::updateCallback, this);

  colors_ = {
      {1.0, 0.0, 0.0},
      {0.0, 1.0, 0.0},
      {0.0, 0.0, 1.0},
      {1.0, 1.0, 0.0},
      {1.0, 0.0, 1.0},
  };

  ROS_INFO("[TrajectoryVisualizer] num_drones=%d, bridge_topic=%s, local_topic=%s, output=%s",
           num_drones_, bridge_topic_.c_str(), local_topic_.c_str(), output_topic_.c_str());
}

void TrajectoryVisualizer::trajCallback(const traj_utils::MINCOTraj::ConstPtr &msg)
{
  const int drone_id = msg->drone_id;
  if (drone_id < 0 || drone_id >= num_drones_)
  {
    ROS_WARN_THROTTLE(1.0, "[TrajectoryVisualizer] Unknown drone_id=%d", drone_id);
    return;
  }

  int piece_nums = 0;
  if (!validateMincoTraj(*msg, piece_nums))
  {
    ROS_WARN_THROTTLE(2.0, "[TrajectoryVisualizer] Drop invalid MINCO traj for drone %d", drone_id);
    return;
  }

  drone_buffers_[drone_id]->addTrajectory(*msg);
}

void TrajectoryVisualizer::updateCallback(const ros::TimerEvent & /*e*/)
{
  visualization_msgs::MarkerArray marker_array;

  for (int drone_id = 0; drone_id < num_drones_; ++drone_id)
  {
    traj_utils::MINCOTraj minco_traj;
    if (!drone_buffers_[drone_id]->getLatestTrajectory(minco_traj))
      continue;

    int piece_nums = 0;
    if (!validateMincoTraj(minco_traj, piece_nums))
    {
      ROS_WARN_THROTTLE(2.0, "[TrajectoryVisualizer] Skip invalid MINCO traj for drone %d", drone_id);
      appendClearMarkers(marker_array, drone_id);
      continue;
    }

    Eigen::Matrix<double, 3, 3> headState, tailState;
    headState << minco_traj.start_p[0], minco_traj.start_v[0], minco_traj.start_a[0],
        minco_traj.start_p[1], minco_traj.start_v[1], minco_traj.start_a[1],
        minco_traj.start_p[2], minco_traj.start_v[2], minco_traj.start_a[2];
    tailState << minco_traj.end_p[0], minco_traj.end_v[0], minco_traj.end_a[0],
        minco_traj.end_p[1], minco_traj.end_v[1], minco_traj.end_a[1],
        minco_traj.end_p[2], minco_traj.end_v[2], minco_traj.end_a[2];

    if (!headState.allFinite() || !tailState.allFinite())
    {
      ROS_WARN_THROTTLE(2.0, "[TrajectoryVisualizer] Non-finite head/tail state for drone %d", drone_id);
      appendClearMarkers(marker_array, drone_id);
      continue;
    }

    Eigen::MatrixXd innerPts(3, std::max(0, piece_nums - 1));
    Eigen::VectorXd durations(piece_nums);
    for (int j = 0; j < piece_nums - 1; ++j)
      innerPts.col(j) << minco_traj.inner_x[j], minco_traj.inner_y[j], minco_traj.inner_z[j];
    for (int j = 0; j < piece_nums; ++j)
      durations(j) = minco_traj.duration[j];

    poly_traj::MinJerkOpt mjo;
    mjo.reset(headState, tailState, piece_nums);
    mjo.generate(innerPts, durations);
    const poly_traj::Trajectory trajectory = mjo.getTraj();
    const std::vector<geometry_msgs::Point> list = sampleTrajectory(trajectory, sample_interval_);
    if (list.size() < 2)
    {
      ROS_WARN_THROTTLE(2.0, "[TrajectoryVisualizer] Too few valid samples for drone %d", drone_id);
      appendClearMarkers(marker_array, drone_id);
      continue;
    }

    marker_array.markers.push_back(createTrajectoryMarker(list, drone_id));
    marker_array.markers.push_back(createPointsMarker(list, drone_id));
    marker_array.markers.push_back(
        createPointMarker(list.front(), drone_id, "start", colors_[drone_id % colors_.size()]));
    marker_array.markers.push_back(
        createPointMarker(list.back(), drone_id, "end", colors_[drone_id % colors_.size()]));
  }

  if (!marker_array.markers.empty())
    marker_pub_.publish(marker_array);
}

std::vector<geometry_msgs::Point> TrajectoryVisualizer::sampleTrajectory(
    const poly_traj::Trajectory &trajectory, double interval) const
{
  std::vector<geometry_msgs::Point> points;
  const double total_duration = trajectory.getTotalDuration();
  if (!std::isfinite(total_duration) || total_duration <= 1e-6 || interval <= 1e-6)
    return points;

  constexpr double kMaxDuration = 120.0;
  const double sample_end = std::min(total_duration, kMaxDuration);

  auto tryAddPoint = [&](const Eigen::Vector3d &pos) {
    if (!pos.allFinite())
      return;
    geometry_msgs::Point point;
    point.x = pos.x();
    point.y = pos.y();
    point.z = pos.z();
    if (!points.empty())
    {
      const geometry_msgs::Point &last = points.back();
      const double dx = point.x - last.x;
      const double dy = point.y - last.y;
      const double dz = point.z - last.z;
      if (dx * dx + dy * dy + dz * dz < 1e-8)
        return;
    }
    points.push_back(point);
  };

  for (double t = 0.0; t <= sample_end; t += interval)
    tryAddPoint(trajectory.getPos(t));

  tryAddPoint(trajectory.getPos(sample_end));

  std::vector<geometry_msgs::Point> valid_points;
  valid_points.reserve(points.size());
  for (const auto &p : points)
  {
    if (isValidRosPoint(p))
      valid_points.push_back(p);
  }
  return valid_points;
}

visualization_msgs::Marker TrajectoryVisualizer::createTrajectoryMarker(
    const std::vector<geometry_msgs::Point> &points, int drone_id) const
{
  visualization_msgs::Marker marker;
  marker.header.frame_id = "world";
  marker.header.stamp = ros::Time::now();
  marker.ns = "drone_" + std::to_string(drone_id) + "_path";
  marker.id = 0;
  marker.type = visualization_msgs::Marker::LINE_STRIP;
  marker.action = visualization_msgs::Marker::ADD;
  marker.pose.orientation.w = 1.0;

  const std::vector<double> &color = colors_[drone_id % colors_.size()];
  marker.color.r = color[0];
  marker.color.g = color[1];
  marker.color.b = color[2];
  marker.color.a = 0.8;
  marker.scale.x = 0.05;
  for (const auto &p : points)
  {
    if (isValidRosPoint(p))
      marker.points.push_back(p);
  }
  return marker;
}

visualization_msgs::Marker TrajectoryVisualizer::createPointsMarker(
    const std::vector<geometry_msgs::Point> &points, int drone_id) const
{
  visualization_msgs::Marker marker;
  marker.header.frame_id = "world";
  marker.header.stamp = ros::Time::now();
  marker.ns = "drone_" + std::to_string(drone_id) + "_points";
  marker.id = 1;
  marker.type = visualization_msgs::Marker::POINTS;
  marker.action = visualization_msgs::Marker::ADD;
  marker.pose.orientation.w = 1.0;

  const std::vector<double> &color = colors_[drone_id % colors_.size()];
  marker.color.r = color[0];
  marker.color.g = color[1];
  marker.color.b = color[2];
  marker.color.a = 1.0;
  marker.scale.x = 0.03;
  marker.scale.y = 0.03;
  for (const auto &p : points)
  {
    if (isValidRosPoint(p))
      marker.points.push_back(p);
  }
  return marker;
}

visualization_msgs::Marker TrajectoryVisualizer::createPointMarker(
    const geometry_msgs::Point &point, int drone_id, const std::string &type,
    const std::vector<double> &color) const
{
  visualization_msgs::Marker marker;
  marker.header.frame_id = "world";
  marker.header.stamp = ros::Time::now();
  marker.ns = "drone_" + std::to_string(drone_id) + "_" + type;
  marker.id = (type == "start") ? 2 : 3;
  marker.type = visualization_msgs::Marker::SPHERE;
  marker.action = visualization_msgs::Marker::ADD;
  if (!isValidRosPoint(point))
    marker.action = visualization_msgs::Marker::DELETE;
  marker.pose.position = point;
  marker.pose.orientation.w = 1.0;
  marker.color.r = color[0];
  marker.color.g = color[1];
  marker.color.b = color[2];
  marker.color.a = 1.0;
  marker.scale.x = 0.1;
  marker.scale.y = 0.1;
  marker.scale.z = 0.1;
  return marker;
}

int main(int argc, char **argv)
{
  ros::init(argc, argv, "trajectory_visualizer");
  ros::NodeHandle nh;
  ros::NodeHandle nh_private("~");

  TrajectoryVisualizer visualizer(nh, nh_private);

  ros::AsyncSpinner spinner(2);
  spinner.start();
  ros::waitForShutdown();
  return 0;
}
