#include "plan_env/grid_map.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>

void GridMap::initMap(ros::NodeHandle &nh)
{
  node_ = nh;

  /* get parameter */
  // double x_size, y_size, z_size;
  node_.param("grid_map/pose_type", mp_.pose_type_, 1);
  node_.param("grid_map/frame_id", mp_.frame_id_, string("world"));
  node_.param("grid_map/odom_depth_timeout", mp_.odom_depth_timeout_, 1.0);

  node_.param("grid_map/resolution", mp_.resolution_, -1.0);
  node_.param("grid_map/local_update_range_x", mp_.local_update_range3d_(0), -1.0);
  node_.param("grid_map/local_update_range_y", mp_.local_update_range3d_(1), -1.0);
  node_.param("grid_map/local_update_range_z", mp_.local_update_range3d_(2), -1.0);
  node_.param("grid_map/obstacles_inflation", mp_.obstacles_inflation_, -1.0);
  node_.param("grid_map/obstacles_bigger_inflation", mp_.obstacles_bigger_inflation_, -1.0);
  node_.param("grid_map/drone_obs_radius", mp_.drone_obs_radius_, 0.4);
  node_.param("grid_map/enable_virtual_wall", mp_.enable_virtual_wall_, false);
  node_.param("grid_map/virtual_ceil", mp_.virtual_ceil_, -1.0);
  node_.param("grid_map/virtual_ground", mp_.virtual_ground_, -1.0);

  node_.param("grid_map/fx", mp_.fx_, -1.0);
  node_.param("grid_map/fy", mp_.fy_, -1.0);
  node_.param("grid_map/cx", mp_.cx_, -1.0);
  node_.param("grid_map/cy", mp_.cy_, -1.0);

  node_.param("grid_map/use_depth_filter", mp_.use_depth_filter_, true);
  node_.param("grid_map/depth_filter_tolerance", mp_.depth_filter_tolerance_, -1.0);
  node_.param("grid_map/depth_filter_mindist", mp_.depth_filter_mindist_, 0.1);
  node_.param("grid_map/depth_filter_margin", mp_.depth_filter_margin_, -1);
  node_.param("grid_map/k_depth_scaling_factor", mp_.k_depth_scaling_factor_, -1.0);
  node_.param("grid_map/skip_pixel", mp_.skip_pixel_, -1);

  node_.param("grid_map/p_hit", mp_.p_hit_, 0.70);
  node_.param("grid_map/p_miss", mp_.p_miss_, 0.35);
  node_.param("grid_map/p_min", mp_.p_min_, 0.12);
  node_.param("grid_map/p_max", mp_.p_max_, 0.97);
  node_.param("grid_map/p_occ", mp_.p_occ_, 0.80);
  node_.param("grid_map/lidar_p_hit", mp_.lidar_p_hit_, 0.90);
  node_.param("grid_map/lidar_p_miss", mp_.lidar_p_miss_, 0.49);
  node_.param("grid_map/lidar_p_free", mp_.lidar_p_free_, 0.499);
  node_.param("grid_map/lidar_p_min", mp_.lidar_p_min_, 0.12);
  node_.param("grid_map/lidar_p_max", mp_.lidar_p_max_, 0.98);
  node_.param("grid_map/lidar_p_occ", mp_.lidar_p_occ_, 0.85);
  node_.param("grid_map/cloud_enable_raycast", mp_.cloud_enable_raycast_, true);
  node_.param("grid_map/cloud_filter_min_dist", mp_.cloud_filter_min_dist_, 0.0);
  if (!std::isfinite(mp_.cloud_filter_min_dist_) || mp_.cloud_filter_min_dist_ < 0.0)
  {
    ROS_WARN("[GridMap] Invalid cloud_filter_min_dist; disabling near-cloud filtering.");
    mp_.cloud_filter_min_dist_ = 0.0;
  }
  node_.param("grid_map/fading_time", mp_.fading_time_, 1000.0);
  node_.param("grid_map/min_ray_length", mp_.min_ray_length_, 0.1);

  node_.param("grid_map/show_occ_time", mp_.show_occ_time_, false);
  node_.param("grid_map/enable_visualization", mp_.enable_visualization_, true);
  node_.param("grid_map/near_unknown_collision_box_size", mp_.near_unknown_collision_box_size_max_, 3.0);
  node_.param("grid_map/near_unknown_collision_box_end_margin", mp_.near_unknown_collision_box_end_margin_, 0.5);
  node_.param("grid_map/drone_body_box_size", mp_.drone_body_box_size_, 0.0);
  node_.param("grid_map/nearest_free_search_max_dist", mp_.nearest_free_search_max_dist_, 3.0);
  mp_.near_unknown_collision_active_size_ = mp_.near_unknown_collision_box_size_max_;
  mp_.near_unknown_collision_exchange_size_ = mp_.near_unknown_collision_box_size_max_;

  node_.param("grid_map/init_x", mp_.init_x_, 0.0);
  node_.param("grid_map/init_y", mp_.init_y_, 0.0);
  node_.param("grid_map/init_z", mp_.init_z_, 0.0);

  mp_.inf_grid_ = ceil((mp_.obstacles_inflation_ - 1e-5) / mp_.resolution_);
  if (mp_.inf_grid_ > 4)
  {
    mp_.inf_grid_ = 4;
    mp_.resolution_ = mp_.obstacles_inflation_ / mp_.inf_grid_;
    ROS_WARN("Inflation is too big, which will cause siginificant computation! Resolution enalrged to %f automatically.", mp_.resolution_);
  }

  if (mp_.obstacles_bigger_inflation_ <= mp_.obstacles_inflation_ + 1e-5)
    mp_.obstacles_bigger_inflation_ = mp_.obstacles_inflation_ + 0.15;

  mp_.bigger_inf_grid_ = static_cast<int>(ceil((mp_.obstacles_bigger_inflation_ - 1e-5) / mp_.resolution_));
  if (mp_.bigger_inf_grid_ > 4)
  {
    mp_.bigger_inf_grid_ = 4;
    ROS_WARN("Bigger inflation is too big (obstacles_bigger_inflation=%.3f), clamp bigger_inf_grid to 4.",
             mp_.obstacles_bigger_inflation_);
  }

  // mp_.unknown_inf_grid_ = static_cast<int>(ceil((mp_.drone_obs_radius_ - 1e-5) / mp_.resolution_));
  mp_.unknown_inf_grid_ = static_cast<int>(ceil((mp_.resolution_ - 1e-5) / mp_.resolution_));
  if (mp_.unknown_inf_grid_ > 4)
  {
    mp_.unknown_inf_grid_ = 4;
    ROS_WARN("Unknown inflation is too big (drone_obs_radius=%.3f), clamp unknown_inf_grid to 4.",
             mp_.drone_obs_radius_);
  }
  mp_.max_inf_grid_ = std::max({mp_.inf_grid_, mp_.unknown_inf_grid_, mp_.bigger_inf_grid_});
  initSphericalInfNeighbors();
  initSearchSphericalNeighbors(mp_.nearest_free_search_max_dist_);

  mp_.resolution_inv_ = 1 / mp_.resolution_;
  mp_.local_update_range3i_ = (mp_.local_update_range3d_ * mp_.resolution_inv_).array().ceil().cast<int>();
  mp_.local_update_range3d_ = mp_.local_update_range3i_.array().cast<double>() * mp_.resolution_;

  node_.param("grid_map/visualization_range_x", mp_.visualization_range3d_(0), -1.0);
  node_.param("grid_map/visualization_range_y", mp_.visualization_range3d_(1), -1.0);
  node_.param("grid_map/visualization_range_z", mp_.visualization_range3d_(2), -1.0);
  for (int i = 0; i < 3; ++i)
  {
    if (mp_.visualization_range3d_(i) <= 0.0)
      mp_.visualization_range3d_(i) = 2.0 * mp_.local_update_range3d_(i);
  }

  md_.ringbuffer_size3i_ = 2 * mp_.local_update_range3i_;
  md_.ringbuffer_inf_size3i_ = md_.ringbuffer_size3i_ + Eigen::Vector3i(2 * mp_.max_inf_grid_, 2 * mp_.max_inf_grid_, 2 * mp_.max_inf_grid_);

  mp_.prob_hit_log_ = logit(mp_.p_hit_);//0.619
  mp_.prob_miss_log_ = logit(mp_.p_miss_);//-0.619
  mp_.lidar_and_depth_clamp_min_log_ = logit(mp_.p_min_);//-1.9924
  mp_.clamp_max_log_ = logit(mp_.p_max_);//2.1972
  mp_.min_occupancy_log_ = logit(mp_.p_occ_);//1.3863
  mp_.lidar_prob_hit_log_ = logit(mp_.lidar_p_hit_);
  mp_.lidar_prob_miss_log_ = logit(mp_.lidar_p_miss_);
  // mp_.lidar_and_depth_clamp_min_log_ = logit(mp_.lidar_p_min_);
  mp_.lidar_clamp_max_log_ = logit(mp_.lidar_p_max_);
  mp_.lidar_min_occupancy_log_ = logit(mp_.lidar_p_occ_);
  mp_.unknown_flag_ = 1e-2;

  cout << "hit: " << mp_.prob_hit_log_ << endl;
  cout << "miss: " << mp_.prob_miss_log_ << endl;
  cout << "min log: " << mp_.lidar_and_depth_clamp_min_log_ << endl;
  cout << "max: " << mp_.clamp_max_log_ << endl;
  cout << "thresh log: " << mp_.min_occupancy_log_ << endl;
  cout << "lidar hit: " << mp_.lidar_prob_hit_log_ << endl;
  cout << "lidar miss: " << mp_.lidar_prob_miss_log_ << endl;
  cout << "lidar min log: " << mp_.lidar_and_depth_clamp_min_log_ << endl;
  cout << "lidar max: " << mp_.lidar_clamp_max_log_ << endl;
  cout << "lidar thresh log: " << mp_.lidar_min_occupancy_log_ << endl;
  cout << "occ inf grid: " << mp_.inf_grid_ << ", bigger inf grid: " << mp_.bigger_inf_grid_
       << ", unknown inf grid: " << mp_.unknown_inf_grid_
       << " (drone_obs_radius=" << mp_.drone_obs_radius_ << ", obstacles_bigger_inflation="
       << mp_.obstacles_bigger_inflation_ << ")"        << ", res: " << mp_.resolution_
       << ", occ spherical neighbors: " << mp_.inf_spherical_neighbor_.size()
       << ", bigger occ spherical neighbors: " << mp_.bigger_inf_spherical_neighbor_.size()
       << ", unk spherical neighbors: " << mp_.unk_inf_spherical_neighbor_.size() << endl;

  // initialize data buffers
  Eigen::Vector3i map_voxel_num3i = 2 * mp_.local_update_range3i_;
  int buffer_size = map_voxel_num3i(0) * map_voxel_num3i(1) * map_voxel_num3i(2);
  int buffer_inf_size = md_.ringbuffer_inf_size3i_(0) * md_.ringbuffer_inf_size3i_(1) * md_.ringbuffer_inf_size3i_(2);
  md_.ringbuffer_origin3i_ = Eigen::Vector3i(0, 0, 0);
  md_.ringbuffer_inf_origin3i_ = Eigen::Vector3i(0, 0, 0);

  md_.occupancy_buffer_ = vector<double>(buffer_size, mp_.lidar_and_depth_clamp_min_log_ - mp_.unknown_flag_);
  md_.occupancy_buffer_inflate_ = vector<uint16_t>(buffer_inf_size, 0);
  md_.occupancy_buffer_bigger_inflate_ = vector<uint16_t>(buffer_inf_size, 0);
  md_.occupancy_buffer_unknown_inflate_ = vector<uint16_t>(buffer_inf_size, 0);

  md_.count_hit_and_miss_ = vector<short>(buffer_size, 0);
  md_.count_hit_ = vector<short>(buffer_size, 0);
  md_.flag_rayend_ = vector<char>(buffer_size, -1);
  md_.flag_traverse_ = vector<char>(buffer_size, -1);
  md_.cache_voxel_ = vector<Eigen::Vector3i>(buffer_size, Eigen::Vector3i(0, 0, 0));

  md_.raycast_num_ = 0;
  md_.proj_points_cnt_ = 0;
  md_.cache_voxel_cnt_ = 0;

  md_.cam2body_ << 0.0, 0.0, 1.0, 0.0,
      -1.0, 0.0, 0.0, 0.0,
      0.0, -1.0, 0.0, 0.0,
      0.0, 0.0, 0.0, 1.0;

  /* init callback */
  depth_sub_.reset(new message_filters::Subscriber<sensor_msgs::Image>(node_, "grid_map/depth", 50));
  extrinsic_sub_ = node_.subscribe<nav_msgs::Odometry>(
      "/vins_estimator/extrinsic", 10, &GridMap::extrinsicCallback, this); //sub

  if (mp_.pose_type_ == POSE_STAMPED)
  {
    pose_sub_.reset(
        new message_filters::Subscriber<geometry_msgs::PoseStamped>(node_, "grid_map/pose", 25));

    sync_image_pose_.reset(new message_filters::Synchronizer<SyncPolicyImagePose>(
        SyncPolicyImagePose(100), *depth_sub_, *pose_sub_));
    sync_image_pose_->registerCallback(boost::bind(&GridMap::depthPoseCallback, this, _1, _2));
  }
  else if (mp_.pose_type_ == ODOMETRY)
  {
    odom_sub_.reset(new message_filters::Subscriber<nav_msgs::Odometry>(node_, "grid_map/odom", 100, ros::TransportHints().tcpNoDelay()));

    sync_image_odom_.reset(new message_filters::Synchronizer<SyncPolicyImageOdom>(
        SyncPolicyImageOdom(100), *depth_sub_, *odom_sub_));
    sync_image_odom_->registerCallback(boost::bind(&GridMap::depthOdomCallback, this, _1, _2));
  }

  // synchronized odometry and point cloud
  cloud_sub_.reset(
      new message_filters::Subscriber<sensor_msgs::PointCloud2>(node_, "grid_map/cloud", 10));
  cloud_odom_sub_.reset(new message_filters::Subscriber<nav_msgs::Odometry>(
      node_, "grid_map/odom", 100, ros::TransportHints().tcpNoDelay()));

  sync_cloud_odom_.reset(new message_filters::Synchronizer<SyncPolicyCloudOdom>(
      SyncPolicyCloudOdom(100), *cloud_sub_, *cloud_odom_sub_));
  sync_cloud_odom_->registerCallback(boost::bind(&GridMap::cloudOdomCallback, this, _1, _2));

  occ_timer_ = node_.createTimer(ros::Duration(0.032), &GridMap::updateOccupancyCallback, this);
  vis_timer_ = node_.createTimer(ros::Duration(0.125), &GridMap::visCallback, this);
  if (mp_.fading_time_ > 0)
    fading_timer_ = node_.createTimer(ros::Duration(0.5), &GridMap::fadingCallback, this);

  map_pub_ = node_.advertise<sensor_msgs::PointCloud2>("grid_map/occupancy", 10);
  map_inf_pub_ = node_.advertise<sensor_msgs::PointCloud2>("grid_map/occupancy_inflate", 10);
  map_bigger_inf_pub_ =
      node_.advertise<sensor_msgs::PointCloud2>("grid_map/occupancy_bigger_inflate", 10);
  map_unk_pub_ = node_.advertise<sensor_msgs::PointCloud2>("grid_map/occupancy_unknown", 10);
  map_unk_inf_pub_ = node_.advertise<sensor_msgs::PointCloud2>("grid_map/occupancy_unknown_inflate", 10);
  near_unknown_box_pub_ = node_.advertise<visualization_msgs::Marker>("grid_map/near_unknown_collision_box", 10);
  map_bound_pub_ = node_.advertise<visualization_msgs::MarkerArray>("grid_map/map_bound", 1);

  md_.occ_need_update_ = false;
  md_.has_first_depth_ = false;
  md_.has_odom_ = false;
  md_.last_occ_update_time_.fromSec(0);

  md_.flag_have_ever_received_depth_ = false;
  md_.flag_depth_odom_timeout_ = false;
  md_.use_lidar_prob_for_update_ = false;

  // Establish ring-buffer bounds before bulk unknown inflation (BufIdx2GlobalIdx needs valid upbound).
  md_.camera_pos_ = Eigen::Vector3d(mp_.init_x_, mp_.init_y_, mp_.init_z_);
  initMapBoundary();
  initUnknownInflateForMap();
  ROS_INFO("[GridMap] Initial unknown inflation init finished.");
}

void GridMap::updateOccupancyCallback(const ros::TimerEvent & /*event*/)
{
  if (!checkDepthOdomNeedupdate())
    return;
  if (map_update_paused_.load(std::memory_order_acquire))
    return;

  /* update occupancy */
  ros::Time t1, t2, t3, t4, t5;
  t1 = ros::Time::now();

  moveRingBuffer();
  t2 = ros::Time::now();

  projectDepthImage();
  t3 = ros::Time::now();

  if (md_.proj_points_cnt_ > 0)
  {
    raycastProcess();
    t4 = ros::Time::now();

    clearAndInflateLocalMap();
    t5 = ros::Time::now();

    if (mp_.show_occ_time_)
    {
      cout << setprecision(7);
      cout << "t2=" << (t2 - t1).toSec() << " t3=" << (t3 - t2).toSec() << " t4=" << (t4 - t3).toSec() << " t5=" << (t5 - t4).toSec() << endl;

      static int updatetimes = 0;
      static double raycasttime = 0;
      static double max_raycasttime = 0;
      static double inflationtime = 0;
      static double max_inflationtime = 0;
      raycasttime += (t4 - t3).toSec();
      max_raycasttime = max(max_raycasttime, (t4 - t3).toSec());
      inflationtime += (t5 - t4).toSec();
      max_inflationtime = max(max_inflationtime, (t5 - t4).toSec());
      ++updatetimes;

      printf("Raycast(ms): cur t = %lf, avg t = %lf, max t = %lf\n", (t4 - t3).toSec() * 1000, raycasttime / updatetimes * 1000, max_raycasttime * 1000);
      printf("Infaltion(ms): cur t = %lf, avg t = %lf, max t = %lf\n", (t5 - t4).toSec() * 1000, inflationtime / updatetimes * 1000, max_inflationtime * 1000);
    }
  }

  // stampFreeInDroneBodyBox();
  md_.occ_need_update_ = false;
}

void GridMap::visCallback(const ros::TimerEvent & /*event*/)
{
  if (!mp_.enable_visualization_ || !mp_.have_initialized_)
    return;

  ros::Time t0 = ros::Time::now();

  Eigen::Vector3d box_min, box_max;
  computeVisualizationBox(box_min, box_max);
  boundBoxByLocalMap(box_min, box_max, md_.ringbuffer_lowbound3d_, md_.ringbuffer_upbound3d_);
  if ((box_max - box_min).minCoeff() <= mp_.resolution_)
  {
    ROS_WARN_THROTTLE(2.0, "[GridMap] Visualization range is too small or outside local map.");
    return;
  }

  pcl::PointCloud<pcl::PointXYZ> cloud;

  if (map_unk_pub_.getNumSubscribers() > 0)
  {
    boxSearch(box_min, box_max, BoxSearchType::UNKNOWN, cloud);
    publishPointCloud(map_unk_pub_, cloud);
  }

  if (map_pub_.getNumSubscribers() > 0)
  {
    boxSearch(box_min, box_max, BoxSearchType::OCC, cloud);
    publishPointCloud(map_pub_, cloud);
  }

  if (map_inf_pub_.getNumSubscribers() > 0)
  {
    boxSearch(box_min, box_max, BoxSearchType::OCC_INF, cloud);
    publishPointCloud(map_inf_pub_, cloud);
  }

  if (map_bigger_inf_pub_.getNumSubscribers() > 0)
  {
    boxSearch(box_min, box_max, BoxSearchType::OCC_BIGGER_INF, cloud);
    publishPointCloud(map_bigger_inf_pub_, cloud);
  }

  if (map_unk_inf_pub_.getNumSubscribers() > 0)
  {
    boxSearch(box_min, box_max, BoxSearchType::UNKNOWN_INF, cloud);
    publishPointCloud(map_unk_inf_pub_, cloud);
  }

  if (map_bound_pub_.getNumSubscribers() > 0)
  {
    publishMapBoundMarkers(box_min, box_max, md_.ringbuffer_lowbound3d_, md_.ringbuffer_upbound3d_);
  }

  ros::Time t1 = ros::Time::now();

  if (mp_.show_occ_time_)
  {
    printf("Visualization(ms):%f\n", (t1 - t0).toSec() * 1000);
  }
}

void GridMap::fadingCallback(const ros::TimerEvent & /*event*/)
{
  if (map_update_paused_.load(std::memory_order_acquire))
    return;

  const double occ_thres = currentOccupancyThreshold();
  const double clamp_max =
      md_.use_lidar_prob_for_update_ ? mp_.lidar_clamp_max_log_ : mp_.clamp_max_log_;
  const double reduce = (clamp_max - occ_thres) / (mp_.fading_time_ * 2); // function called at 2Hz
  const double low_thres = mp_.lidar_and_depth_clamp_min_log_ + reduce;

  ros::Time t0 = ros::Time::now();
  for (size_t i = 0; i < md_.occupancy_buffer_.size(); ++i)
  {
    if (md_.occupancy_buffer_[i] > low_thres)
    {
      bool obs_flag = md_.occupancy_buffer_[i] >= occ_thres;
      md_.occupancy_buffer_[i] -= reduce;
      if (obs_flag && md_.occupancy_buffer_[i] < occ_thres)
      {
        Eigen::Vector3i idx = BufIdx2GlobalIdx(i);
        int inf_buf_idx = globalIdx2InfBufIdx(idx);
        if (md_.occupancy_buffer_inflate_[inf_buf_idx] > GRID_MAP_OBS_FLAG)
        {
          changeInfBuf(false, inf_buf_idx, idx);
        }
        if (md_.occupancy_buffer_bigger_inflate_[inf_buf_idx] > GRID_MAP_OBS_FLAG)
        {
          changeBiggerInfBuf(false, inf_buf_idx, idx);
        }
      }
    }
  }
  ros::Time t1 = ros::Time::now();

  if (mp_.show_occ_time_)
  {
    printf("Fading(ms):%f\n", (t1 - t0).toSec() * 1000);
  }
}

void GridMap::depthPoseCallback(const sensor_msgs::ImageConstPtr &img,
                                const geometry_msgs::PoseStampedConstPtr &pose)
{
  /* get depth image */
  cv_bridge::CvImagePtr cv_ptr;
  cv_ptr = cv_bridge::toCvCopy(img, img->encoding);

  if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1)
  {
    (cv_ptr->image).convertTo(cv_ptr->image, CV_16UC1, mp_.k_depth_scaling_factor_);
  }
  cv_ptr->image.copyTo(md_.depth_image_);

  static bool first_flag = true;
  if (first_flag)
  {
    first_flag = false;
    md_.proj_points_.resize(md_.depth_image_.cols * md_.depth_image_.rows / mp_.skip_pixel_ / mp_.skip_pixel_);
  }

  // std::cout << "depth: " << md_.depth_image_.cols << ", " << md_.depth_image_.rows << std::endl;

  /* get pose */
  md_.camera_pos_(0) = pose->pose.position.x;
  md_.camera_pos_(1) = pose->pose.position.y;
  md_.camera_pos_(2) = pose->pose.position.z;
  md_.camera_r_m_ = Eigen::Quaterniond(pose->pose.orientation.w, pose->pose.orientation.x,
                                       pose->pose.orientation.y, pose->pose.orientation.z)
                        .toRotationMatrix();

  md_.occ_need_update_ = true;
  md_.flag_have_ever_received_depth_ = true;
  md_.use_lidar_prob_for_update_ = false;
}

void GridMap::depthOdomCallback(const sensor_msgs::ImageConstPtr &img,
                                const nav_msgs::OdometryConstPtr &odom)
{

  /* get pose */
  Eigen::Quaterniond body_q = Eigen::Quaterniond(odom->pose.pose.orientation.w,
                                                 odom->pose.pose.orientation.x,
                                                 odom->pose.pose.orientation.y,
                                                 odom->pose.pose.orientation.z);
  Eigen::Matrix3d body_r_m = body_q.toRotationMatrix();
  Eigen::Matrix4d body2world;
  body2world.block<3, 3>(0, 0) = body_r_m;
  body2world(0, 3) = odom->pose.pose.position.x;
  body2world(1, 3) = odom->pose.pose.position.y;
  body2world(2, 3) = odom->pose.pose.position.z;
  body2world(3, 3) = 1.0;

  Eigen::Matrix4d cam_T = body2world * md_.cam2body_;
  md_.camera_pos_(0) = cam_T(0, 3);
  md_.camera_pos_(1) = cam_T(1, 3);
  md_.camera_pos_(2) = cam_T(2, 3);
  md_.camera_r_m_ = cam_T.block<3, 3>(0, 0);

  /* get depth image */
  cv_bridge::CvImagePtr cv_ptr;
  cv_ptr = cv_bridge::toCvCopy(img, img->encoding);
  if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1)
  {
    (cv_ptr->image).convertTo(cv_ptr->image, CV_16UC1, mp_.k_depth_scaling_factor_);
  }
  cv_ptr->image.copyTo(md_.depth_image_);

  static bool first_flag = true;
  if (first_flag)
  {
    first_flag = false;
    md_.proj_points_.resize(md_.depth_image_.cols * md_.depth_image_.rows / mp_.skip_pixel_ / mp_.skip_pixel_);
  }

  md_.occ_need_update_ = true;
  md_.flag_have_ever_received_depth_ = true;
  md_.use_lidar_prob_for_update_ = false;
}

void GridMap::cloudOdomCallback(const sensor_msgs::PointCloud2ConstPtr &msg,
                                const nav_msgs::OdometryConstPtr &odom)
{
  if (md_.flag_have_ever_received_depth_)
    return;

  const bool show_time = mp_.show_occ_time_;
  ros::Time t_cb_start, t0;
  double t_from_ros_msg_ms = 0.0, t_proj_pts_ms = 0.0, t_move_ring_ms = 0.0;
  double t_raycast_ms = 0.0, t_inflate_ms = 0.0;

  if (show_time)
    t_cb_start = ros::Time::now();

  Eigen::Quaterniond body_q = Eigen::Quaterniond(odom->pose.pose.orientation.w,
                                                 odom->pose.pose.orientation.x,
                                                 odom->pose.pose.orientation.y,
                                                 odom->pose.pose.orientation.z);
  Eigen::Matrix3d body_r_m = body_q.toRotationMatrix();
  Eigen::Matrix4d body2world;
  body2world.block<3, 3>(0, 0) = body_r_m;
  body2world(0, 3) = odom->pose.pose.position.x;
  body2world(1, 3) = odom->pose.pose.position.y;
  body2world(2, 3) = odom->pose.pose.position.z;
  body2world(3, 3) = 1.0;

  Eigen::Matrix4d cam_T = body2world * md_.cam2body_;
  md_.camera_pos_(0) = cam_T(0, 3);
  md_.camera_pos_(1) = cam_T(1, 3);
  md_.camera_pos_(2) = cam_T(2, 3);
  md_.camera_r_m_ = cam_T.block<3, 3>(0, 0);
  md_.has_odom_ = true;

  if (show_time)
    t0 = ros::Time::now();
  pcl::PointCloud<pcl::PointXYZ> latest_cloud;
  pcl::fromROSMsg(*msg, latest_cloud);
  if (show_time)
    t_from_ros_msg_ms = (ros::Time::now() - t0).toSec() * 1000.0;

  if (latest_cloud.empty())
    return;
  if (isnan(md_.camera_pos_(0)) || isnan(md_.camera_pos_(1)) || isnan(md_.camera_pos_(2)))
    return;

  if (show_time)
    t0 = ros::Time::now();
  md_.proj_points_cnt_ = 0;
  if (md_.proj_points_.size() < latest_cloud.size())
    md_.proj_points_.resize(latest_cloud.size());

  const double min_dist_sq = mp_.cloud_filter_min_dist_ * mp_.cloud_filter_min_dist_;
  for (const auto &pt : latest_cloud.points)
  {
    if (!std::isfinite(pt.x + pt.y + pt.z))
      continue;
    const Eigen::Vector3d pt_w(pt.x + mp_.init_x_, pt.y + mp_.init_y_, pt.z + mp_.init_z_);
    // Compare in the map frame before inserting hits or casting clearing rays.
    if ((pt_w - md_.camera_pos_).squaredNorm() < min_dist_sq)
      continue;
    md_.proj_points_[md_.proj_points_cnt_++] = pt_w;
  }
  if (show_time)
    t_proj_pts_ms = (ros::Time::now() - t0).toSec() * 1000.0;

  // updateNearUnknownCollisionBox();
  //  stampFreeInDroneBodyBox();
  if (map_update_paused_.load(std::memory_order_acquire))
    return;

  if (show_time)
    t0 = ros::Time::now();
  moveRingBuffer();
  if (show_time)
    t_move_ring_ms = (ros::Time::now() - t0).toSec() * 1000.0;

  md_.use_lidar_prob_for_update_ = true;

  if (show_time)
    t0 = ros::Time::now();
  raycastFromCloud();// TODO by glq
  if (show_time)
    t_raycast_ms = (ros::Time::now() - t0).toSec() * 1000.0;

  if (show_time)
    t0 = ros::Time::now();
  clearAndInflateLocalMap();
  if (show_time)
    t_inflate_ms = (ros::Time::now() - t0).toSec() * 1000.0;

  md_.occ_need_update_ = true;

  if (show_time)
  {
    printf("[GridMap] cloudOdomCallback(ms): fromROSMsg=%.3f, proj_pts=%.3f (n=%d), moveRingBuffer=%.3f, "
           "raycastFromCloud=%.3f, clearAndInflateLocalMap=%.3f, total=%.3f\n",
           t_from_ros_msg_ms, t_proj_pts_ms, md_.proj_points_cnt_, t_move_ring_ms, t_raycast_ms, t_inflate_ms,
           (ros::Time::now() - t_cb_start).toSec() * 1000.0);
  }
}

void GridMap::extrinsicCallback(const nav_msgs::OdometryConstPtr &odom)
{
  Eigen::Quaterniond cam2body_q = Eigen::Quaterniond(odom->pose.pose.orientation.w,
                                                     odom->pose.pose.orientation.x,
                                                     odom->pose.pose.orientation.y,
                                                     odom->pose.pose.orientation.z);
  Eigen::Matrix3d cam2body_r_m = cam2body_q.toRotationMatrix();
  md_.cam2body_.block<3, 3>(0, 0) = cam2body_r_m;
  md_.cam2body_(0, 3) = odom->pose.pose.position.x;
  md_.cam2body_(1, 3) = odom->pose.pose.position.y;
  md_.cam2body_(2, 3) = odom->pose.pose.position.z;
  md_.cam2body_(3, 3) = 1.0;
}

void GridMap::moveRingBuffer()
{
  if (!mp_.have_initialized_)
    initMapBoundary();

  Eigen::Vector3i center_new = pos2GlobalIdx(md_.camera_pos_);
  Eigen::Vector3i ringbuffer_lowbound3i_new = center_new - mp_.local_update_range3i_;
  Eigen::Vector3d ringbuffer_lowbound3d_new = ringbuffer_lowbound3i_new.cast<double>() * mp_.resolution_;
  Eigen::Vector3i ringbuffer_upbound3i_new = center_new + mp_.local_update_range3i_;
  Eigen::Vector3d ringbuffer_upbound3d_new = ringbuffer_upbound3i_new.cast<double>() * mp_.resolution_;
  ringbuffer_upbound3i_new -= Eigen::Vector3i(1, 1, 1);

  const Eigen::Vector3i inf_grid3i(mp_.max_inf_grid_, mp_.max_inf_grid_, mp_.max_inf_grid_);
  const Eigen::Vector3d inf_grid3d = inf_grid3i.array().cast<double>() * mp_.resolution_;
  Eigen::Vector3i ringbuffer_inf_lowbound3i_new = ringbuffer_lowbound3i_new - inf_grid3i;
  Eigen::Vector3d ringbuffer_inf_lowbound3d_new = ringbuffer_lowbound3d_new - inf_grid3d;
  Eigen::Vector3i ringbuffer_inf_upbound3i_new = ringbuffer_upbound3i_new + inf_grid3i;
  Eigen::Vector3d ringbuffer_inf_upbound3d_new = ringbuffer_upbound3d_new + inf_grid3d;

  if (center_new(0) < md_.center_last3i_(0))
    clearBuffer(0, ringbuffer_upbound3i_new(0));
  if (center_new(0) > md_.center_last3i_(0))
    clearBuffer(1, ringbuffer_lowbound3i_new(0));
  if (center_new(1) < md_.center_last3i_(1))
    clearBuffer(2, ringbuffer_upbound3i_new(1));
  if (center_new(1) > md_.center_last3i_(1))
    clearBuffer(3, ringbuffer_lowbound3i_new(1));
  if (center_new(2) < md_.center_last3i_(2))
    clearBuffer(4, ringbuffer_upbound3i_new(2));
  if (center_new(2) > md_.center_last3i_(2))
    clearBuffer(5, ringbuffer_lowbound3i_new(2));

  for (int i = 0; i < 3; ++i)
  {
    while (md_.ringbuffer_origin3i_(i) < md_.ringbuffer_lowbound3i_(i))
    {
      md_.ringbuffer_origin3i_(i) += md_.ringbuffer_size3i_(i);
    }
    while (md_.ringbuffer_origin3i_(i) > md_.ringbuffer_upbound3i_(i))
    {
      md_.ringbuffer_origin3i_(i) -= md_.ringbuffer_size3i_(i);
    }

    while (md_.ringbuffer_inf_origin3i_(i) < md_.ringbuffer_inf_lowbound3i_(i))
    {
      md_.ringbuffer_inf_origin3i_(i) += md_.ringbuffer_inf_size3i_(i);
    }
    while (md_.ringbuffer_inf_origin3i_(i) > md_.ringbuffer_inf_upbound3i_(i))
    {
      md_.ringbuffer_inf_origin3i_(i) -= md_.ringbuffer_inf_size3i_(i);
    }
  }

  md_.center_last3i_ = center_new;
  md_.ringbuffer_lowbound3i_ = ringbuffer_lowbound3i_new;
  md_.ringbuffer_lowbound3d_ = ringbuffer_lowbound3d_new;
  md_.ringbuffer_upbound3i_ = ringbuffer_upbound3i_new;
  md_.ringbuffer_upbound3d_ = ringbuffer_upbound3d_new;
  md_.ringbuffer_inf_lowbound3i_ = ringbuffer_inf_lowbound3i_new;
  md_.ringbuffer_inf_lowbound3d_ = ringbuffer_inf_lowbound3d_new;
  md_.ringbuffer_inf_upbound3i_ = ringbuffer_inf_upbound3i_new;
  md_.ringbuffer_inf_upbound3d_ = ringbuffer_inf_upbound3d_new;
}

void GridMap::projectDepthImage()
{
  md_.proj_points_cnt_ = 0;

  uint16_t *row_ptr;
  int cols = md_.depth_image_.cols;
  int rows = md_.depth_image_.rows;
  int skip_pix = mp_.skip_pixel_;

  double depth;

  Eigen::Matrix3d camera_r = md_.camera_r_m_;

  if (!mp_.use_depth_filter_)
  {
    for (int v = 0; v < rows; v += skip_pix)
    {
      row_ptr = md_.depth_image_.ptr<uint16_t>(v);

      for (int u = 0; u < cols; u += skip_pix)
      {

        Eigen::Vector3d proj_pt;
        depth = (*row_ptr) / mp_.k_depth_scaling_factor_;
        row_ptr = row_ptr + mp_.skip_pixel_;

        if (depth < 0.1)
          continue;

        proj_pt(0) = (u - mp_.cx_) * depth / mp_.fx_;
        proj_pt(1) = (v - mp_.cy_) * depth / mp_.fy_;
        proj_pt(2) = depth;

        proj_pt = camera_r * proj_pt + md_.camera_pos_;

        md_.proj_points_[md_.proj_points_cnt_++] = proj_pt;
      }
    }
  }
  /* use depth filter */
  else
  {

    if (!md_.has_first_depth_)
      md_.has_first_depth_ = true;
    else
    {
      Eigen::Vector3d pt_cur, pt_world, pt_reproj;

      Eigen::Matrix3d last_camera_r_inv;
      last_camera_r_inv = md_.last_camera_r_m_.inverse();
      const double inv_factor = 1.0 / mp_.k_depth_scaling_factor_;

      for (int v = mp_.depth_filter_margin_; v < rows - mp_.depth_filter_margin_; v += mp_.skip_pixel_)
      {
        row_ptr = md_.depth_image_.ptr<uint16_t>(v) + mp_.depth_filter_margin_;

        for (int u = mp_.depth_filter_margin_; u < cols - mp_.depth_filter_margin_;
             u += mp_.skip_pixel_)
        {

          depth = (*row_ptr) * inv_factor;
          row_ptr = row_ptr + mp_.skip_pixel_;

          // filter depth
          // depth += rand_noise_(eng_);
          // if (depth > 0.01) depth += rand_noise2_(eng_);

          if (depth < mp_.depth_filter_mindist_)
          {
            continue;
          }

          // project to world frame
          pt_cur(0) = (u - mp_.cx_) * depth / mp_.fx_;
          pt_cur(1) = (v - mp_.cy_) * depth / mp_.fy_;
          pt_cur(2) = depth;

          pt_world = camera_r * pt_cur + md_.camera_pos_;

          md_.proj_points_[md_.proj_points_cnt_++] = pt_world;

          // check consistency with last image, disabled...
          if (false)
          {
            pt_reproj = last_camera_r_inv * (pt_world - md_.last_camera_pos_);
            double uu = pt_reproj.x() * mp_.fx_ / pt_reproj.z() + mp_.cx_;
            double vv = pt_reproj.y() * mp_.fy_ / pt_reproj.z() + mp_.cy_;

            if (uu >= 0 && uu < cols && vv >= 0 && vv < rows)
            {
              if (fabs(md_.last_depth_image_.at<uint16_t>((int)vv, (int)uu) * inv_factor -
                       pt_reproj.z()) < mp_.depth_filter_tolerance_)
              {
                md_.proj_points_[md_.proj_points_cnt_++] = pt_world;
              }
            }
            else
            {
              md_.proj_points_[md_.proj_points_cnt_++] = pt_world;
            }
          }
        }
      }
    }
  }

  /* maintain camera pose for consistency check */

  md_.last_camera_pos_ = md_.camera_pos_;
  md_.last_camera_r_m_ = md_.camera_r_m_;
  md_.last_depth_image_ = md_.depth_image_;
}

void GridMap::raycastFromCloud()
{
  if (md_.proj_points_cnt_ == 0)
    return;
  md_.cache_voxel_cnt_ = 0;
  ros::Time t1, t2, t3;
  md_.raycast_num_ += 1;
  RayCaster raycaster;
  Eigen::Vector3d ray_pt, pt_w;
  int pts_num = 0;
  t1 = ros::Time::now();
  for (int i = 0; i < md_.proj_points_cnt_; ++i)
  {
    pt_w = md_.proj_points_[i];

    int vox_idx = INVALID_IDX;
    if (!isInBuf(pt_w))
    {
      if (mp_.cloud_enable_raycast_)
      {
        pt_w = closetPointInMap(pt_w, md_.camera_pos_);
        vox_idx = setCacheOccupancy(pt_w, 0);
        pts_num++;
      }
    }
    else
    {
      vox_idx = setCacheOccupancy(pt_w, 1);
      pts_num++;
    }

    if (!mp_.cloud_enable_raycast_)
      continue;

    if (vox_idx != INVALID_IDX)
    {
      if (md_.flag_rayend_[vox_idx] == md_.raycast_num_)
        continue;
      md_.flag_rayend_[vox_idx] = md_.raycast_num_;
    }
    raycaster.setInput(pt_w / mp_.resolution_, md_.camera_pos_ / mp_.resolution_);
    while (raycaster.step(ray_pt))
    {
      Eigen::Vector3d tmp = (ray_pt + Eigen::Vector3d(0.5, 0.5, 0.5)) * mp_.resolution_;
      pts_num++;
      int idx = setCacheOccupancy(tmp, 0); 
      if (idx != INVALID_IDX)
      {
        if (md_.flag_traverse_[idx] == md_.raycast_num_)
          break;
        md_.flag_traverse_[idx] = md_.raycast_num_;
      }
    }
  }
  t2 = ros::Time::now();
  for (int i = 0; i < md_.cache_voxel_cnt_; ++i)
  {
    int buf_id = globalIdx2BufIdx(md_.cache_voxel_[i]);
    double log_update =
        (md_.count_hit_[buf_id] > 0)
            ? mp_.lidar_prob_hit_log_
            : mp_.lidar_prob_miss_log_;

    md_.count_hit_[buf_id] = md_.count_hit_and_miss_[buf_id] = 0;

    double &occ_val = md_.occupancy_buffer_[buf_id];
    if (log_update >= 0 && occ_val >= mp_.lidar_clamp_max_log_)
      continue;
    if (log_update <= 0 && occ_val >= mp_.lidar_and_depth_clamp_min_log_ - 1e-3 &&
        occ_val < mp_.lidar_min_occupancy_log_)
      continue;

    if (occ_val < mp_.lidar_and_depth_clamp_min_log_ - 1e-3)
      occ_val = mp_.lidar_and_depth_clamp_min_log_;

    occ_val = std::min(std::max(occ_val + log_update, mp_.lidar_and_depth_clamp_min_log_), mp_.lidar_clamp_max_log_);
  }
  t3 = ros::Time::now();
    if (mp_.show_occ_time_)
  {
    ROS_WARN("Raycast time: t2-t1=%f, t3-t2=%f, pts_num=%d", (t2 - t1).toSec(), (t3 - t2).toSec(), pts_num);
  }
}

void GridMap::raycastProcess()
{
  md_.cache_voxel_cnt_ = 0;

  ros::Time t1, t2, t3;

  md_.raycast_num_ += 1;

  RayCaster raycaster;
  Eigen::Vector3d ray_pt, pt_w;

  int pts_num = 0;
  t1 = ros::Time::now();
  for (int i = 0; i < md_.proj_points_cnt_; ++i)
  {
    int vox_idx;
    pt_w = md_.proj_points_[i];

    // set flag for projected point

    if (!isInBuf(pt_w))
    {
      pt_w = closetPointInMap(pt_w, md_.camera_pos_);
      pts_num++;
      vox_idx = setCacheOccupancy(pt_w, 0);
    }
    else
    {
      pts_num++;
      vox_idx = setCacheOccupancy(pt_w, 1);
    }

    // raycasting between camera center and point

    if (vox_idx != INVALID_IDX)
    {
      if (md_.flag_rayend_[vox_idx] == md_.raycast_num_)
      {
        continue;
      }
      else
      {
        md_.flag_rayend_[vox_idx] = md_.raycast_num_;
      }
    }

    raycaster.setInput(pt_w / mp_.resolution_, md_.camera_pos_ / mp_.resolution_);

    while (raycaster.step(ray_pt))
    {
      Eigen::Vector3d tmp = (ray_pt + Eigen::Vector3d(0.5, 0.5, 0.5)) * mp_.resolution_;

      pts_num++;
      vox_idx = setCacheOccupancy(tmp, 0);

      if (vox_idx != INVALID_IDX)
      {
        if (md_.flag_traverse_[vox_idx] == md_.raycast_num_)
        {
          break;
        }
        else
        {
          md_.flag_traverse_[vox_idx] = md_.raycast_num_;
        }
      }
    }
  }

  t2 = ros::Time::now();

  for (int i = 0; i < md_.cache_voxel_cnt_; ++i)
  {

    int idx_ctns = globalIdx2BufIdx(md_.cache_voxel_[i]);

    double log_odds_update =
        md_.count_hit_[idx_ctns] >= md_.count_hit_and_miss_[idx_ctns] - md_.count_hit_[idx_ctns] ? mp_.prob_hit_log_ : mp_.prob_miss_log_;

    md_.count_hit_[idx_ctns] = md_.count_hit_and_miss_[idx_ctns] = 0;

    double &occ_val = md_.occupancy_buffer_[idx_ctns];
    if (log_odds_update >= 0 && occ_val >= mp_.clamp_max_log_)
      continue;
    if (log_odds_update <= 0 && occ_val >= mp_.lidar_and_depth_clamp_min_log_ - 1e-3 &&
        occ_val < mp_.min_occupancy_log_)
      continue;

    if (occ_val < mp_.lidar_and_depth_clamp_min_log_ - 1e-3)
      occ_val = mp_.min_occupancy_log_;

    occ_val =
        std::min(std::max(occ_val + log_odds_update, mp_.lidar_and_depth_clamp_min_log_), mp_.clamp_max_log_);
  }

  t3 = ros::Time::now();

  if (mp_.show_occ_time_)
  {
    ROS_WARN("Raycast time: t2-t1=%f, t3-t2=%f, pts_num=%d", (t2 - t1).toSec(), (t3 - t2).toSec(), pts_num);
  }
}

void GridMap::clearAndInflateLocalMap()
{
  // Raw occupancy and inflation must use the same threshold. Otherwise a LiDAR
  // voxel can remain visible as occupied after its inflation source is removed.
  const double occ_thres = currentOccupancyThreshold();
  for (int i = 0; i < md_.cache_voxel_cnt_; ++i)
  {
    Eigen::Vector3i idx = md_.cache_voxel_[i];
    int buf_id = globalIdx2BufIdx(idx);
    int inf_buf_id = globalIdx2InfBufIdx(idx);
    const bool is_unknown = isUnknownAtBufIdx(buf_id);

    if (md_.occupancy_buffer_inflate_[inf_buf_id] < GRID_MAP_OBS_FLAG && md_.occupancy_buffer_[buf_id] >= occ_thres)
    {
      changeInfBuf(true, inf_buf_id, idx);
    }

    if (md_.occupancy_buffer_inflate_[inf_buf_id] >= GRID_MAP_OBS_FLAG && md_.occupancy_buffer_[buf_id] < occ_thres)
    {
      changeInfBuf(false, inf_buf_id, idx);
    }

    if (md_.occupancy_buffer_bigger_inflate_[inf_buf_id] < GRID_MAP_OBS_FLAG && md_.occupancy_buffer_[buf_id] >= occ_thres)
    {
      changeBiggerInfBuf(true, inf_buf_id, idx);
    }

    if (md_.occupancy_buffer_bigger_inflate_[inf_buf_id] >= GRID_MAP_OBS_FLAG && md_.occupancy_buffer_[buf_id] < occ_thres)
    {
      changeBiggerInfBuf(false, inf_buf_id, idx);
    }

    if (md_.occupancy_buffer_unknown_inflate_[inf_buf_id] < GRID_MAP_UNK_FLAG && is_unknown)
    {
      changeUnknownInfBuf(true, inf_buf_id, idx);
    }

    if (md_.occupancy_buffer_unknown_inflate_[inf_buf_id] >= GRID_MAP_UNK_FLAG && !is_unknown &&
        isInInfBuf(idx))
    {
      changeUnknownInfBuf(false, inf_buf_id, idx);
    }
  }
}

void GridMap::initSearchSphericalNeighbors(const double max_dis)
{
  const int max_step = static_cast<int>(std::ceil(max_dis / mp_.resolution_));
  mp_.search_spherical_neighbor_.clear();
  for (int dx = -max_step; dx <= max_step; ++dx)
    for (int dy = -max_step; dy <= max_step; ++dy)
      for (int dz = -max_step; dz <= max_step; ++dz)
      {
        if (dx * dx + dy * dy + dz * dz <= max_step * max_step)
          mp_.search_spherical_neighbor_.emplace_back(dx, dy, dz);
      }
  std::sort(mp_.search_spherical_neighbor_.begin(), mp_.search_spherical_neighbor_.end(),
            [](const Eigen::Vector3i &a, const Eigen::Vector3i &b) {
              return a.squaredNorm() < b.squaredNorm();
            });
  ROS_INFO("[GridMap] Search spherical neighbors: %lu (max_dist=%.2f, max_step=%d)",
           mp_.search_spherical_neighbor_.size(), max_dis, max_step);
}

bool GridMap::getNearestInflateFreePoint(const Eigen::Vector3d &start_pos, Eigen::Vector3d &nearest_pt,
                                        const double max_dis)
{
  const Eigen::Vector3i start_id = pos2GlobalIdx(start_pos);
  nearest_pt.setConstant(std::numeric_limits<double>::quiet_NaN());

  for (const Eigen::Vector3i &nei : mp_.search_spherical_neighbor_)
  {
    const Eigen::Vector3i q_id = start_id + nei;
    const Eigen::Vector3d q_pos = globalIdx2Pos(q_id);
    if ((q_pos - start_pos).norm() > max_dis)
      return false;

    if (!isInInfBuf(q_pos))
      continue;
    // Reject virtual wall (-1), obstacle inflation, unknown inflation, and raw unknown.
    if (getInflateOccupancyWithAllUnknownInfBigger(q_pos) != 0)
      continue;
    if (isUnknown(q_pos))
      continue;

    nearest_pt = q_pos;
    return true;
  }
  return false;
}

bool GridMap::getNearestBiggerInflateFreePoint(const Eigen::Vector3d &start_pos,
                                               Eigen::Vector3d &nearest_pt,
                                               const double max_dis)
{
  nearest_pt.setConstant(std::numeric_limits<double>::quiet_NaN());
  if (max_dis < 0.0)
    return false;

  const Eigen::Vector3i start_id = pos2GlobalIdx(start_pos);
  const int max_step = static_cast<int>(std::ceil(max_dis / mp_.resolution_));
  const double max_sq_dis = max_dis * max_dis;
  double nearest_sq_dis = std::numeric_limits<double>::infinity();

  // Compare the actual distance to each voxel center. Sorting only by index
  // offset is not sufficient when start_pos is not itself a voxel center.
  for (int dx = -max_step; dx <= max_step; ++dx)
    for (int dy = -max_step; dy <= max_step; ++dy)
      for (int dz = -max_step; dz <= max_step; ++dz)
      {
        const Eigen::Vector3i q_id = start_id + Eigen::Vector3i(dx, dy, dz);
        if (!isInInfBuf(q_id))
          continue;

        const Eigen::Vector3d q_pos = globalIdx2Pos(q_id);
        const double sq_dis = (q_pos - start_pos).squaredNorm();
        if (sq_dis > max_sq_dis + 1e-9 || sq_dis >= nearest_sq_dis)
          continue;

        // Only accept known free space. Besides obstacle BiggerInflate and
        // virtual walls, reject raw unknown cells and their inflation area.
        if (getInflateOccupancyWithAllUnknownInfBigger(q_pos) != 0 || isUnknown(q_pos))
          continue;

        nearest_sq_dis = sq_dis;
        nearest_pt = q_pos;
      }

  return std::isfinite(nearest_sq_dis);
}

void GridMap::initSphericalInfNeighbors()
{
  auto build_neighbors = [](const int inf_step, std::vector<Eigen::Vector3i> &neighbors) {
    neighbors.clear();
    for (int dx = -inf_step; dx <= inf_step; ++dx)
      for (int dy = -inf_step; dy <= inf_step; ++dy)
        for (int dz = -inf_step; dz <= inf_step; ++dz)
        {
          if (inf_step == 1 || dx * dx + dy * dy + dz * dz <= inf_step * inf_step)
            neighbors.emplace_back(dx, dy, dz);
        }
    std::sort(neighbors.begin(), neighbors.end(),
              [](const Eigen::Vector3i &a, const Eigen::Vector3i &b) {
                return a.squaredNorm() < b.squaredNorm();
              });
  };

  build_neighbors(mp_.inf_grid_, mp_.inf_spherical_neighbor_);
  build_neighbors(mp_.bigger_inf_grid_, mp_.bigger_inf_spherical_neighbor_);
  build_neighbors(mp_.unknown_inf_grid_, mp_.unk_inf_spherical_neighbor_);
}

void GridMap::initUnknownInflateForMap()
{
  for (size_t i = 0; i < md_.occupancy_buffer_.size(); ++i)
  {
    if (!isUnknownAtBufIdx(static_cast<int>(i)))
      continue;
    const Eigen::Vector3i idx = BufIdx2GlobalIdx(i);
    if (!isInInfBuf(idx))
      continue;
    const int inf_buf_id = globalIdx2InfBufIdx(idx);
    if (md_.occupancy_buffer_unknown_inflate_[inf_buf_id] < GRID_MAP_UNK_FLAG)
      changeUnknownInfBuf(true, inf_buf_id, idx);
  }
}

void GridMap::initMapBoundary()
{
  mp_.have_initialized_ = true;

  md_.center_last3i_ = pos2GlobalIdx(md_.camera_pos_);

  md_.ringbuffer_lowbound3i_ = md_.center_last3i_ - mp_.local_update_range3i_;
  md_.ringbuffer_lowbound3d_ = md_.ringbuffer_lowbound3i_.cast<double>() * mp_.resolution_;
  md_.ringbuffer_upbound3i_ = md_.center_last3i_ + mp_.local_update_range3i_;
  md_.ringbuffer_upbound3d_ = md_.ringbuffer_upbound3i_.cast<double>() * mp_.resolution_;
  md_.ringbuffer_upbound3i_ -= Eigen::Vector3i(1, 1, 1);

  const Eigen::Vector3i inf_grid3i(mp_.max_inf_grid_, mp_.max_inf_grid_, mp_.max_inf_grid_);
  const Eigen::Vector3d inf_grid3d = inf_grid3i.array().cast<double>() * mp_.resolution_;
  md_.ringbuffer_inf_lowbound3i_ = md_.ringbuffer_lowbound3i_ - inf_grid3i;
  md_.ringbuffer_inf_lowbound3d_ = md_.ringbuffer_lowbound3d_ - inf_grid3d;
  md_.ringbuffer_inf_upbound3i_ = md_.ringbuffer_upbound3i_ + inf_grid3i;
  md_.ringbuffer_inf_upbound3d_ = md_.ringbuffer_upbound3d_ + inf_grid3d;

  // cout << "md_.ringbuffer_lowbound3i_=" << md_.ringbuffer_lowbound3i_.transpose() << " md_.ringbuffer_lowbound3d_=" << md_.ringbuffer_lowbound3d_.transpose() << " md_.ringbuffer_upbound3i_=" << md_.ringbuffer_upbound3i_.transpose() << " md_.ringbuffer_upbound3d_=" << md_.ringbuffer_upbound3d_.transpose() << endl;

  for (int i = 0; i < 3; ++i)
  {
    while (md_.ringbuffer_origin3i_(i) < md_.ringbuffer_lowbound3i_(i))
    {
      md_.ringbuffer_origin3i_(i) += md_.ringbuffer_size3i_(i);
    }
    while (md_.ringbuffer_origin3i_(i) > md_.ringbuffer_upbound3i_(i))
    {
      md_.ringbuffer_origin3i_(i) -= md_.ringbuffer_size3i_(i);
    }

    while (md_.ringbuffer_inf_origin3i_(i) < md_.ringbuffer_inf_lowbound3i_(i))
    {
      md_.ringbuffer_inf_origin3i_(i) += md_.ringbuffer_inf_size3i_(i);
    }
    while (md_.ringbuffer_inf_origin3i_(i) > md_.ringbuffer_inf_upbound3i_(i))
    {
      md_.ringbuffer_inf_origin3i_(i) -= md_.ringbuffer_inf_size3i_(i);
    }
  }

#if GRID_MAP_NEW_PLATFORM_TEST
  testIndexingCost();
#endif
}

void GridMap::clearBuffer(char casein, int bound)
{
  for (int x = (casein == 0 ? bound : md_.ringbuffer_lowbound3i_(0)); x <= (casein == 1 ? bound : md_.ringbuffer_upbound3i_(0)); ++x)
    for (int y = (casein == 2 ? bound : md_.ringbuffer_lowbound3i_(1)); y <= (casein == 3 ? bound : md_.ringbuffer_upbound3i_(1)); ++y)
      for (int z = (casein == 4 ? bound : md_.ringbuffer_lowbound3i_(2)); z <= (casein == 5 ? bound : md_.ringbuffer_upbound3i_(2)); ++z)
      {
        Eigen::Vector3i id_global(x, y, z);
        int id_buf = globalIdx2BufIdx(id_global);
        int id_buf_inf = globalIdx2InfBufIdx(id_global);
        Eigen::Vector3i id_global_inf_clr((casein == 0 ? x + mp_.inf_grid_ : (casein == 1 ? x - mp_.inf_grid_ : x)),
                                          (casein == 2 ? y + mp_.inf_grid_ : (casein == 3 ? y - mp_.inf_grid_ : y)),
                                          (casein == 4 ? z + mp_.inf_grid_ : (casein == 5 ? z - mp_.inf_grid_ : z)));
        // int id_buf_inf_clr = globalIdx2InfBufIdx(id_global_inf_clr);

        // md_.occupancy_buffer_inflate_[id_buf_inf_clr] = 0;
        md_.count_hit_[id_buf] = 0;
        md_.count_hit_and_miss_[id_buf] = 0;
        md_.flag_traverse_[id_buf] = md_.raycast_num_;
        md_.flag_rayend_[id_buf] = md_.raycast_num_;
        md_.occupancy_buffer_[id_buf] = mp_.lidar_and_depth_clamp_min_log_ - mp_.unknown_flag_;

        if (md_.occupancy_buffer_inflate_[id_buf_inf] > GRID_MAP_OBS_FLAG)
        {
          changeInfBuf(false, id_buf_inf, id_global);
        }

        if (md_.occupancy_buffer_bigger_inflate_[id_buf_inf] > GRID_MAP_OBS_FLAG)
        {
          changeBiggerInfBuf(false, id_buf_inf, id_global);
        }

        if (md_.occupancy_buffer_unknown_inflate_[id_buf_inf] < GRID_MAP_UNK_FLAG)
        {
          changeUnknownInfBuf(true, id_buf_inf, id_global);
        }
      }

#if GRID_MAP_NEW_PLATFORM_TEST
  for (int x = (casein == 0 ? bound : md_.ringbuffer_lowbound3i_(0)); x <= (casein == 1 ? bound : md_.ringbuffer_upbound3i_(0)); ++x)
    for (int y = (casein == 2 ? bound : md_.ringbuffer_lowbound3i_(1)); y <= (casein == 3 ? bound : md_.ringbuffer_upbound3i_(1)); ++y)
      for (int z = (casein == 4 ? bound : md_.ringbuffer_lowbound3i_(2)); z <= (casein == 5 ? bound : md_.ringbuffer_upbound3i_(2)); ++z)
      {
        Eigen::Vector3i id_global_inf_clr((casein == 0 ? x + mp_.inf_grid_ : (casein == 1 ? x - mp_.inf_grid_ : x)),
                                          (casein == 2 ? y + mp_.inf_grid_ : (casein == 3 ? y - mp_.inf_grid_ : y)),
                                          (casein == 4 ? z + mp_.inf_grid_ : (casein == 5 ? z - mp_.inf_grid_ : z)));
        int id_buf_inf_clr = globalIdx2InfBufIdx(id_global_inf_clr);
        if (md_.occupancy_buffer_inflate_[id_buf_inf_clr] != 0)
        {
          ROS_ERROR("Here should be 0!!! md_.occupancy_buffer_inflate_[id_buf_inf_clr]=%d", md_.occupancy_buffer_inflate_[id_buf_inf_clr]);
        }
      }
#endif
}

Eigen::Vector3d GridMap::closetPointInMap(const Eigen::Vector3d &pt, const Eigen::Vector3d &camera_pt)
{
  Eigen::Vector3d diff = pt - camera_pt;
  Eigen::Vector3d max_tc = md_.ringbuffer_upbound3d_ - camera_pt;
  Eigen::Vector3d min_tc = md_.ringbuffer_lowbound3d_ - camera_pt;

  double min_t = 1000000;

  for (int i = 0; i < 3; ++i)
  {
    if (fabs(diff[i]) > 0)
    {

      double t1 = max_tc[i] / diff[i];
      if (t1 > 0 && t1 < min_t)
        min_t = t1;

      double t2 = min_tc[i] / diff[i];
      if (t2 > 0 && t2 < min_t)
        min_t = t2;
    }
  }

  return camera_pt + (min_t - 1e-3) * diff;
}

bool GridMap::checkDepthOdomNeedupdate()
{
  if (md_.use_lidar_prob_for_update_)
  {
    // ROS_INFO("use_lidar_prob_for_update_=%d", md_.use_lidar_prob_for_update_);
    return false;
  }
  if (md_.last_occ_update_time_.toSec() < 1.0)
  {
    md_.last_occ_update_time_ = ros::Time::now();
  }
  if (!md_.occ_need_update_)
  {
    if (md_.flag_have_ever_received_depth_ && (ros::Time::now() - md_.last_occ_update_time_).toSec() > mp_.odom_depth_timeout_)
    {
      ROS_ERROR("odom or depth lost! ros::Time::now()=%f, md_.last_occ_update_time_=%f, mp_.odom_depth_timeout_=%f",
                ros::Time::now().toSec(), md_.last_occ_update_time_.toSec(), mp_.odom_depth_timeout_);
      md_.flag_depth_odom_timeout_ = true;
    }
    return false;
  }
  md_.last_occ_update_time_ = ros::Time::now();

  return true;
}

void GridMap::computeVisualizationBox(Eigen::Vector3d &box_min, Eigen::Vector3d &box_max)
{
  const Eigen::Vector3d center = globalIdx2Pos(md_.center_last3i_);
  box_max = center + mp_.visualization_range3d_ * 0.5;
  box_min = center - mp_.visualization_range3d_ * 0.5;
}

void GridMap::boundBoxByLocalMap(Eigen::Vector3d &box_min, Eigen::Vector3d &box_max,
                                 const Eigen::Vector3d &map_low, const Eigen::Vector3d &map_up)
{
  if ((box_max - box_min).minCoeff() <= 0.0)
    return;

  for (int i = 0; i < 3; ++i)
  {
    box_min(i) = std::max(box_min(i), map_low(i));
    box_max(i) = std::min(box_max(i), map_up(i));
  }

  if (mp_.enable_virtual_wall_)
  {
    box_min(2) = std::max(box_min(2), mp_.virtual_ground_);
    box_max(2) = std::min(box_max(2), mp_.virtual_ceil_);
  }
}

void GridMap::boxSearch(const Eigen::Vector3d &box_min, const Eigen::Vector3d &box_max,
                        const BoxSearchType type, pcl::PointCloud<pcl::PointXYZ> &cloud)
{
  cloud.clear();
  if ((box_max - box_min).minCoeff() <= mp_.resolution_)
    return;

  const bool use_inf_buf = (type == BoxSearchType::OCC_INF || type == BoxSearchType::OCC_BIGGER_INF ||
                            type == BoxSearchType::UNKNOWN_INF);

  Eigen::Vector3i id_min = pos2GlobalIdx(box_min);
  Eigen::Vector3i id_max = pos2GlobalIdx(box_max);

  for (int i = id_min.x(); i <= id_max.x(); ++i)
    for (int j = id_min.y(); j <= id_max.y(); ++j)
      for (int k = id_min.z(); k <= id_max.z(); ++k)
      {
        const Eigen::Vector3i id(i, j, k);
        if (use_inf_buf)
        {
          if (!isInInfBuf(id))
            continue;
        }
        else if (!isInBuf(id))
        {
          continue;
        }

        bool matched = false;
        switch (type)
        {
        case BoxSearchType::OCC:
          matched = md_.occupancy_buffer_[globalIdx2BufIdx(id)] >= currentOccupancyThreshold();
          break;
        case BoxSearchType::OCC_INF:
          matched = md_.occupancy_buffer_inflate_[globalIdx2InfBufIdx(id)] > 0;
          break;
        case BoxSearchType::OCC_BIGGER_INF:
          matched = md_.occupancy_buffer_bigger_inflate_[globalIdx2InfBufIdx(id)] > 0;
          break;
        case BoxSearchType::UNKNOWN:
          matched = isUnknown(id);
          break;
        case BoxSearchType::UNKNOWN_INF:
          matched = md_.occupancy_buffer_unknown_inflate_[globalIdx2InfBufIdx(id)] > 0;
          break;
        }

        if (!matched)
          continue;

        const Eigen::Vector3d pos = globalIdx2Pos(id);
        cloud.push_back(pcl::PointXYZ(static_cast<float>(pos.x()), static_cast<float>(pos.y()),
                                      static_cast<float>(pos.z())));
      }
}

void GridMap::publishPointCloud(ros::Publisher &pub, const pcl::PointCloud<pcl::PointXYZ> &cloud)
{
  if (pub.getNumSubscribers() <= 0)
    return;

  sensor_msgs::PointCloud2 cloud_msg;
  pcl::toROSMsg(cloud, cloud_msg);
  cloud_msg.header.stamp = ros::Time::now();
  cloud_msg.header.frame_id = mp_.frame_id_;
  pub.publish(cloud_msg);
}

namespace
{
void addBoundingBoxMarker(visualization_msgs::MarkerArray &mkr_arr, const Eigen::Vector3d &box_min,
                          const Eigen::Vector3d &box_max, const std::string &ns, const std::array<float, 4> &rgba,
                          const std::string &frame_id, const double line_width = 0.08)
{
  const Eigen::Vector3d center = (box_min + box_max) * 0.5;
  const Eigen::Vector3d half = (box_max - box_min) * 0.5;

  geometry_msgs::Point p[8];
  p[0].x = center.x() - half.x();
  p[0].y = center.y() + half.y();
  p[0].z = center.z() + half.z();
  p[1].x = center.x() - half.x();
  p[1].y = center.y() - half.y();
  p[1].z = center.z() + half.z();
  p[2].x = center.x() - half.x();
  p[2].y = center.y() - half.y();
  p[2].z = center.z() - half.z();
  p[3].x = center.x() - half.x();
  p[3].y = center.y() + half.y();
  p[3].z = center.z() - half.z();
  p[4].x = center.x() + half.x();
  p[4].y = center.y() + half.y();
  p[4].z = center.z() - half.z();
  p[5].x = center.x() + half.x();
  p[5].y = center.y() - half.y();
  p[5].z = center.z() - half.z();
  p[6].x = center.x() + half.x();
  p[6].y = center.y() - half.y();
  p[6].z = center.z() + half.z();
  p[7].x = center.x() + half.x();
  p[7].y = center.y() + half.y();
  p[7].z = center.z() + half.z();

  visualization_msgs::Marker line_strip;
  line_strip.header.stamp = ros::Time::now();
  line_strip.header.frame_id = frame_id;
  line_strip.ns = ns;
  line_strip.id = static_cast<int>(mkr_arr.markers.size());
  line_strip.type = visualization_msgs::Marker::LINE_STRIP;
  line_strip.action = visualization_msgs::Marker::ADD;
  line_strip.pose.orientation.w = 1.0;
  line_strip.scale.x = line_width;
  line_strip.color.r = rgba[0];
  line_strip.color.g = rgba[1];
  line_strip.color.b = rgba[2];
  line_strip.color.a = rgba[3];

  const int order[14] = {0, 1, 2, 3, 0, 7, 4, 5, 6, 1, 5, 4, 7, 6};
  for (const int idx : order)
    line_strip.points.push_back(p[idx]);
  mkr_arr.markers.push_back(line_strip);
}
} // namespace

void GridMap::publishMapBoundMarkers(const Eigen::Vector3d &vis_box_min, const Eigen::Vector3d &vis_box_max,
                                     const Eigen::Vector3d &local_map_min,
                                     const Eigen::Vector3d &local_map_max)
{
  visualization_msgs::MarkerArray mkr_arr;
  addBoundingBoxMarker(mkr_arr, vis_box_min, vis_box_max, "Visualization Range", {0.6f, 0.0f, 0.8f, 0.9f},
                       mp_.frame_id_);
  addBoundingBoxMarker(mkr_arr, local_map_min, local_map_max, "Local Map Range", {1.0f, 0.5f, 0.0f, 0.8f},
                       mp_.frame_id_);
  map_bound_pub_.publish(mkr_arr);
}

void GridMap::publishMap()
{
  if (map_pub_.getNumSubscribers() <= 0)
    return;

  Eigen::Vector3d box_min, box_max;
  computeVisualizationBox(box_min, box_max);
  boundBoxByLocalMap(box_min, box_max, md_.ringbuffer_lowbound3d_, md_.ringbuffer_upbound3d_);
  pcl::PointCloud<pcl::PointXYZ> cloud;
  boxSearch(box_min, box_max, BoxSearchType::OCC, cloud);
  publishPointCloud(map_pub_, cloud);
}

void GridMap::publishMapInflate()
{
  if (map_inf_pub_.getNumSubscribers() <= 0)
    return;

  Eigen::Vector3d box_min, box_max;
  computeVisualizationBox(box_min, box_max);
  boundBoxByLocalMap(box_min, box_max, md_.ringbuffer_inf_lowbound3d_, md_.ringbuffer_inf_upbound3d_);
  pcl::PointCloud<pcl::PointXYZ> cloud;
  boxSearch(box_min, box_max, BoxSearchType::OCC_INF, cloud);
  publishPointCloud(map_inf_pub_, cloud);
}

void GridMap::publishMapBiggerInflate()
{
  if (map_bigger_inf_pub_.getNumSubscribers() <= 0)
    return;

  Eigen::Vector3d box_min, box_max;
  computeVisualizationBox(box_min, box_max);
  boundBoxByLocalMap(box_min, box_max, md_.ringbuffer_inf_lowbound3d_, md_.ringbuffer_inf_upbound3d_);
  pcl::PointCloud<pcl::PointXYZ> cloud;
  boxSearch(box_min, box_max, BoxSearchType::OCC_BIGGER_INF, cloud);
  publishPointCloud(map_bigger_inf_pub_, cloud);
}

void GridMap::publishMapUnknown()
{
  if (map_unk_pub_.getNumSubscribers() <= 0)
    return;

  Eigen::Vector3d box_min, box_max;
  computeVisualizationBox(box_min, box_max);
  boundBoxByLocalMap(box_min, box_max, md_.ringbuffer_lowbound3d_, md_.ringbuffer_upbound3d_);
  pcl::PointCloud<pcl::PointXYZ> cloud;
  boxSearch(box_min, box_max, BoxSearchType::UNKNOWN, cloud);
  publishPointCloud(map_unk_pub_, cloud);
}

void GridMap::publishMapUnknownInflate()
{
  if (map_unk_inf_pub_.getNumSubscribers() <= 0)
    return;

  Eigen::Vector3d box_min, box_max;
  computeVisualizationBox(box_min, box_max);
  boundBoxByLocalMap(box_min, box_max, md_.ringbuffer_inf_lowbound3d_, md_.ringbuffer_inf_upbound3d_);
  pcl::PointCloud<pcl::PointXYZ> cloud;
  boxSearch(box_min, box_max, BoxSearchType::UNKNOWN_INF, cloud);
  publishPointCloud(map_unk_inf_pub_, cloud);
}

// void GridMap::publishNearUnknownCollisionBox()
// {
//   if (near_unknown_box_pub_.getNumSubscribers() <= 0)
//     return;

//   const double half = mp_.near_unknown_collision_active_size_ * 0.5;
//   const Eigen::Vector3d c = md_.camera_pos_;
//   const Eigen::Vector3d v0(c(0) - half, c(1) - half, c(2) - half);
//   const Eigen::Vector3d v1(c(0) + half, c(1) - half, c(2) - half);
//   const Eigen::Vector3d v2(c(0) + half, c(1) + half, c(2) - half);
//   const Eigen::Vector3d v3(c(0) - half, c(1) + half, c(2) - half);
//   const Eigen::Vector3d v4(c(0) - half, c(1) - half, c(2) + half);
//   const Eigen::Vector3d v5(c(0) + half, c(1) - half, c(2) + half);
//   const Eigen::Vector3d v6(c(0) + half, c(1) + half, c(2) + half);
//   const Eigen::Vector3d v7(c(0) - half, c(1) + half, c(2) + half);

//   auto add_pt = [](geometry_msgs::Point &p, const Eigen::Vector3d &q) {
//     p.x = q(0);
//     p.y = q(1);
//     p.z = q(2);
//   };

//   visualization_msgs::Marker line;
//   line.header.frame_id = mp_.frame_id_;
//   line.header.stamp = ros::Time::now();
//   line.ns = "near_unknown_collision_box";
//   line.id = 0;
//   line.type = visualization_msgs::Marker::LINE_LIST;
//   line.action = visualization_msgs::Marker::ADD;
//   line.scale.x = 0.05;
//   line.color.r = 0.0f;
//   line.color.g = 1.0f;
//   line.color.b = 1.0f;
//   line.color.a = 0.9f;
//   line.pose.orientation.w = 1.0;
//   line.points.reserve(24);

//   const Eigen::Vector3d verts[8] = {v0, v1, v2, v3, v4, v5, v6, v7};
//   const int edges[12][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6}, {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
//   for (const auto &e : edges)
//   {
//     geometry_msgs::Point p1, p2;
//     add_pt(p1, verts[e[0]]);
//     add_pt(p2, verts[e[1]]);
//     line.points.push_back(p1);
//     line.points.push_back(p2);
//   }

//   near_unknown_box_pub_.publish(line);
// }

// void GridMap::setNearUnknownCollisionBoxAtEnd(const Eigen::Vector3d &end_pt)
// {
//   std::lock_guard<std::mutex> lock(near_unknown_collision_box_mtx_);

//   const double dist = (end_pt - md_.camera_pos_).norm();
//   double size = dist - mp_.resolution_;
//   size = std::max(mp_.resolution_, size);
//   size = std::min(size, mp_.near_unknown_collision_box_size_max_);
//   mp_.near_unknown_collision_exchange_size_ = size;

//   ROS_INFO("[GridMap] Near-unknown collision box pending: edge=%.2fm (dist_to_end=%.2fm, max=%.2fm)",
//            size, dist, mp_.near_unknown_collision_box_size_max_);
// }

// void GridMap::updateNearUnknownCollisionBox()
// {
//   std::lock_guard<std::mutex> lock(near_unknown_collision_box_mtx_);
//   mp_.near_unknown_collision_active_size_ = mp_.near_unknown_collision_exchange_size_;
// }

// void GridMap::resetNearUnknownCollisionBox()
// {
//   std::lock_guard<std::mutex> lock(near_unknown_collision_box_mtx_);
//   mp_.near_unknown_collision_active_size_ = mp_.near_unknown_collision_box_size_max_;
//   mp_.near_unknown_collision_exchange_size_ = mp_.near_unknown_collision_box_size_max_;
// }

void GridMap::stampFreeInDroneBodyBox()
{
  if (mp_.drone_body_box_size_ <= 1e-3 || !md_.has_odom_ || !mp_.have_initialized_)
    return;

  const double half = mp_.drone_obs_radius_ * 0.5;
  const int half_vox = std::max(1, static_cast<int>(std::ceil(half * mp_.resolution_inv_)));
  const Eigen::Vector3i center = pos2GlobalIdx(md_.camera_pos_);

  for (int dx = -half_vox; dx <= half_vox; ++dx)
    for (int dy = -half_vox; dy <= half_vox; ++dy)
      for (int dz = -half_vox; dz <= half_vox; ++dz)
      {
        const Eigen::Vector3i id = center + Eigen::Vector3i(dx, dy, dz);
        if (!isInBuf(id))
          continue;
        const int buf_id = globalIdx2BufIdx(id);
        const int inf_buf_id = globalIdx2InfBufIdx(id);
        if (md_.occupancy_buffer_unknown_inflate_[inf_buf_id] >= GRID_MAP_UNK_FLAG)
          changeUnknownInfBuf(false, inf_buf_id, id);
        if (md_.occupancy_buffer_[buf_id] < mp_.lidar_and_depth_clamp_min_log_ - 1e-3)
          md_.occupancy_buffer_[buf_id] = mp_.lidar_and_depth_clamp_min_log_;
      }
}

void GridMap::clearUnknownInflateInBox(const Eigen::Vector3d &center)
{
  if (mp_.drone_obs_radius_ <= 1e-3)
    return;

  map_update_paused_.store(true, std::memory_order_release);
  const double box_edge_length = 4.0 * mp_.drone_obs_radius_;
  std::lock_guard<std::mutex> lock(map_update_mtx_);

  if (!mp_.have_initialized_)
  {
    map_update_paused_.store(false, std::memory_order_release);
    return;
  }

  const double half = box_edge_length * 0.5;
  const int half_vox = std::max(1, static_cast<int>(std::ceil(half * mp_.resolution_inv_)));
  const Eigen::Vector3i center_idx = pos2GlobalIdx(center);
  int cleared_unknown_cnt = 0;
  int cleared_inf_src_cnt = 0;

  for (int dx = -half_vox; dx <= half_vox; ++dx)
    for (int dy = -half_vox; dy <= half_vox; ++dy)
      for (int dz = -half_vox; dz <= half_vox; ++dz)
      {
        const Eigen::Vector3i id = center_idx + Eigen::Vector3i(dx, dy, dz);
        if (!isInBuf(id))
          continue;

        const int buf_id = globalIdx2BufIdx(id);
        const int inf_buf_id = globalIdx2InfBufIdx(id);
        const bool was_unknown = isUnknownAtBufIdx(buf_id);

        // Only remove unknown-inflation source for cells still marked unknown, same as
        // clearAndInflateLocalMap semantics — avoids double-decrement on already-free voxels.
        if (was_unknown && md_.occupancy_buffer_unknown_inflate_[inf_buf_id] >= GRID_MAP_UNK_FLAG)
        {
          changeUnknownInfBuf(false, inf_buf_id, id);
          ++cleared_inf_src_cnt;
        }

        if (was_unknown)
        {
          md_.occupancy_buffer_[buf_id] = mp_.lidar_and_depth_clamp_min_log_;
          ++cleared_unknown_cnt;
        }
      }

  ROS_INFO("[GridMap] Cleared unknown+inf in box edge=%.2fm (2*drone_obs_radius) at (%.2f, %.2f, %.2f), "
           "unknown=%d, inf_src=%d",
           box_edge_length, center.x(), center.y(), center.z(), cleared_unknown_cnt, cleared_inf_src_cnt);
  map_update_paused_.store(false, std::memory_order_release);
}

void GridMap::testIndexingCost()
{
  if (!mp_.have_initialized_)
    return;

  ros::Time t0 = ros::Time::now();
  double a = 0;
  int b = 0;
  for (int i = 0; i < 10; ++i)
    for (int x = md_.ringbuffer_lowbound3i_(0); x <= md_.ringbuffer_upbound3i_(0); ++x)
      for (int y = md_.ringbuffer_lowbound3i_(1); y <= md_.ringbuffer_upbound3i_(1); ++y)
        for (int z = md_.ringbuffer_lowbound3i_(2); z <= md_.ringbuffer_upbound3i_(2); ++z)
        {
          b += x + y + z;
        }
  ros::Time t1 = ros::Time::now();

  for (int i = 0; i < 10; ++i)
    for (int x = md_.ringbuffer_lowbound3i_(0); x <= md_.ringbuffer_upbound3i_(0); ++x)
      for (int y = md_.ringbuffer_lowbound3i_(1); y <= md_.ringbuffer_upbound3i_(1); ++y)
        for (int z = md_.ringbuffer_lowbound3i_(2); z <= md_.ringbuffer_upbound3i_(2); ++z)
        {
          int id_buf_inf_clr = globalIdx2InfBufIdx(Eigen::Vector3i(x, y, z)); // 8396us = 7970
          b += id_buf_inf_clr;
          b += x + y + z;
        }
  ros::Time t2 = ros::Time::now();

  for (int i = 0; i < 10; ++i)
    for (int x = md_.ringbuffer_lowbound3i_(0); x <= md_.ringbuffer_upbound3i_(0); ++x)
      for (int y = md_.ringbuffer_lowbound3i_(1); y <= md_.ringbuffer_upbound3i_(1); ++y)
        for (int z = md_.ringbuffer_lowbound3i_(2); z <= md_.ringbuffer_upbound3i_(2); ++z)
        {
          Eigen::Vector3d pos = globalIdx2Pos(Eigen::Vector3i(x, y, z)); // 6553us = 6127
          a += pos.sum();
          b += x + y + z;
        }
  ros::Time t3 = ros::Time::now();

  for (int i = 0; i < 10; ++i)
    for (double xd = md_.ringbuffer_lowbound3d_(0); xd <= md_.ringbuffer_upbound3d_(0); xd += mp_.resolution_)
      for (double yd = md_.ringbuffer_lowbound3d_(1); yd <= md_.ringbuffer_upbound3d_(1); yd += mp_.resolution_)
        for (double zd = md_.ringbuffer_lowbound3d_(2); zd <= md_.ringbuffer_upbound3d_(2); zd += mp_.resolution_)
        {
          a += xd + yd + zd;
        }
  ros::Time t4 = ros::Time::now();

  for (int i = 0; i < 10; ++i)
    for (double xd = md_.ringbuffer_lowbound3d_(0); xd <= md_.ringbuffer_upbound3d_(0); xd += mp_.resolution_)
      for (double yd = md_.ringbuffer_lowbound3d_(1); yd <= md_.ringbuffer_upbound3d_(1); yd += mp_.resolution_)
        for (double zd = md_.ringbuffer_lowbound3d_(2); zd <= md_.ringbuffer_upbound3d_(2); zd += mp_.resolution_)
        {
          Eigen::Vector3i idx = pos2GlobalIdx(Eigen::Vector3d(xd, yd, zd)); // 7088us = 478us
          a += xd + yd + zd;
          b += idx.sum();
        }
  ros::Time t5 = ros::Time::now();

  for (int i = 0; i < 10; ++i)
    for (double xd = md_.ringbuffer_lowbound3d_(0); xd <= md_.ringbuffer_upbound3d_(0); xd += mp_.resolution_)
      for (double yd = md_.ringbuffer_lowbound3d_(1); yd <= md_.ringbuffer_upbound3d_(1); yd += mp_.resolution_)
        for (double zd = md_.ringbuffer_lowbound3d_(2); zd <= md_.ringbuffer_upbound3d_(2); zd += mp_.resolution_)
        {
          int id_buf_inf_clr = globalIdx2InfBufIdx(pos2GlobalIdx(Eigen::Vector3d(xd, yd, zd)));
          a += xd + yd + zd;
          b += id_buf_inf_clr;
        }
  ros::Time t6 = ros::Time::now();

  for (int i = 0; i < 10; ++i)
    for (size_t i = 0; i < md_.occupancy_buffer_.size(); ++i)
    {
      b += i;
    }
  ros::Time t7 = ros::Time::now();

  for (int i = 0; i < 10; ++i)
    for (size_t i = 0; i < md_.occupancy_buffer_.size(); ++i)
    {
      Eigen::Vector3i idx = BufIdx2GlobalIdx(i); // 36939
      b += i;
      b += idx.sum();
    }
  ros::Time t8 = ros::Time::now();

  int n = md_.occupancy_buffer_.size() * 10;

  cout << "a=" << a << " b=" << b << endl;
  printf("iter=%d, t1-t0=%f, t2-t1=%f, t3-t2=%f, t4-t3=%f, t5-t4=%f, t6-t5=%f, t7-t6=%f, t8-t7=%f\n", n, (t1 - t0).toSec(), (t2 - t1).toSec(), (t3 - t2).toSec(), (t4 - t3).toSec(), (t5 - t4).toSec(), (t6 - t5).toSec(), (t7 - t6).toSec(), (t8 - t7).toSec());
  printf("globalIdx2InfBufIdx():%fns(1.88), globalIdx2Pos():%fns(0.70), pos2GlobalIdx():%fns(1.11), globalIdx2InfBufIdx(pos2GlobalIdx()):%fns(3.56), BufIdx2GlobalIdx():%fns(10.05)\n",
         ((t2 - t1) - (t1 - t0)).toSec() * 1e9 / n, ((t3 - t2) - (t1 - t0)).toSec() * 1e9 / n, ((t5 - t4) - (t4 - t3)).toSec() * 1e9 / n, ((t6 - t5) - (t4 - t3)).toSec() * 1e9 / n, ((t8 - t7) - (t7 - t6)).toSec() * 1e9 / n);
}
