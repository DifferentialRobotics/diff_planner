#include <gtest/gtest.h>
#include <plan_manage/diff_replan_fsm.h>
#include <limits>

namespace diff_planner
{
class YawInPlaceFSMTest : public ::testing::Test
{
protected:
  DiffReplanFSM fsm;
  void SetUp() override
  {
    ros::Time::setNow(ros::Time(100));
    ros::NodeHandle nh("~");
    fsm.planner_manager_.reset(new DiffPlannerManager);
    fsm.planner_manager_->pp_.max_yaw_rate_ = 1.0;
    fsm.planner_manager_->pp_.terminal_yaw_tolerance_ = 0.05;
    fsm.planner_manager_->pp_.executable_endpoint_tolerance_ = 0.05;
    fsm.planner_manager_->pp_.drone_id = 0;
    fsm.exec_state_ = DiffReplanFSM::WAIT_TARGET;
    fsm.target_type_ = DiffReplanFSM::MANUAL_TARGET;
    fsm.mapping_only_ = false;
    fsm.mandatory_stop_ = false;
    fsm.have_target_ = fsm.have_trigger_ = fsm.have_new_target_ = fsm.have_odom_ = false;
    fsm.replan_fail_count_ = 0;
    fsm.heartbeat_pub_ = nh.advertise<std_msgs::Empty>("heartbeat", 10);
    fsm.fsm_state_pub_ = nh.advertise<std_msgs::UInt8>("state", 10);
    fsm.data_disp_pub_ = nh.advertise<traj_utils::DataDisp>("display", 10);
    fsm.yaw_in_place_cmd_pub_ = nh.advertise<traj_utils::YawInPlace>("yaw_command", 10);
    fsm.yaw_in_place_status_pub_ = nh.advertise<traj_utils::YawInPlaceStatus>("yaw_status", 10);
    fsm.yaw_in_place_service_ = nh.advertiseService(
        "yaw_request", &DiffReplanFSM::yawInPlaceCallback, &fsm);
  }
  void odom(double yaw = 0.0, double rate = 0.0, double speed = 0.0)
  {
    nav_msgs::OdometryPtr msg(new nav_msgs::Odometry);
    msg->pose.pose.position.x = 1.0;
    msg->pose.pose.position.y = 2.0;
    msg->pose.pose.position.z = 3.0;
    msg->pose.pose.orientation.z = std::sin(yaw / 2);
    msg->pose.pose.orientation.w = std::cos(yaw / 2);
    msg->twist.twist.linear.x = speed;
    msg->twist.twist.angular.z = rate;
    fsm.odometryCallback(msg);
  }
  YawInPlace::Response request(double yaw, double rate = 0.0)
  {
    YawInPlace::Request req;
    YawInPlace::Response res;
    req.target_yaw = yaw;
    req.max_yaw_rate = rate;
    EXPECT_TRUE(fsm.yawInPlaceCallback(req, res));
    return res;
  }
  YawInPlace::Response roundtrip(double yaw)
  {
    ros::NodeHandle nh("~");
    ros::ServiceClient client = nh.serviceClient<YawInPlace>("yaw_request");
    YawInPlace call;
    call.request.target_yaw = yaw;
    call.request.max_yaw_rate = 0.5;
    ros::AsyncSpinner spinner(1);
    spinner.start();
    EXPECT_TRUE(client.call(call));
    spinner.stop();
    return call.response;
  }
  void tick(double dt, double yaw, double rate = 0.0, bool fresh = true)
  {
    ros::Time::setNow(ros::Time::now() + ros::Duration(dt));
    if (fresh) odom(yaw, rate);
    fsm.execFSMCallback(ros::TimerEvent());
  }
  bool turning() { return fsm.exec_state_ == DiffReplanFSM::YAW_IN_PLACE; }
  bool waiting() { return fsm.exec_state_ == DiffReplanFSM::WAIT_TARGET; }
  bool cancelled() { return fsm.yaw_in_place_cmd_.cancel; }
  void busy() { fsm.exec_state_ = DiffReplanFSM::EXEC_TRAJ; }
  void mapping() { fsm.mapping_only_ = true; }
  void mandatoryStop() { fsm.mandatoryStopCallback(std_msgs::Empty()); }
  void finalApproach(const Eigen::Vector3d &goal, double timeout)
  {
    poly_traj::CoefficientMat c = poly_traj::CoefficientMat::Zero();
    c.col(5) = goal;
    poly_traj::Trajectory traj;
    traj.emplace_back(0.839, c);
    fsm.planner_manager_->traj_.setLocalTraj(traj, {}, 99.4, -1, timeout);
    fsm.planner_manager_->keep_last_traj_ = true;
    fsm.exec_state_ = DiffReplanFSM::REPLAN_TRAJ;
    fsm.have_target_ = true;
    fsm.final_goal_ = goal;
  }
  bool nearby(const Eigen::Vector3d &goal, double yaw)
  {
    fsm.final_yaw_valid_ = true;
    fsm.final_yaw_ = yaw;
    return fsm.handleNearbyGoal(goal);
  }
  void invalidateApproach() { fsm.planner_manager_->keep_last_traj_ = false; }
  bool automatic(double target)
  {
    poly_traj::CoefficientMat c = poly_traj::CoefficientMat::Zero();
    c.col(5) << 4.0, 5.0, 6.0;
    auto &data = fsm.planner_manager_->traj_.local_traj;
    data.traj.emplace_back(1.0, c);
    data.duration = 1.0;
    fsm.have_target_ = fsm.have_trigger_ = true;
    return fsm.startYawInPlace(target, 1.0, true);
  }
  geometry_msgs::Point hold() { return fsm.yaw_in_place_cmd_.hold_position; }
};

TEST_F(YawInPlaceFSMTest, SamePushedGoalOnlyKeepsLiveCompleteFinalApproach)
{
  const Eigen::Vector3d goal(4.9, -0.7, 0.7);
  finalApproach(goal, 0.839);
  EXPECT_TRUE(nearby(goal, -0.005));
  EXPECT_FALSE(turning());
  EXPECT_FALSE(nearby(goal + Eigen::Vector3d(0.2, 0, 0), -0.005));
  invalidateApproach();
  EXPECT_FALSE(nearby(goal, -0.005));
  finalApproach(goal, 0.7);
  EXPECT_FALSE(nearby(goal, -0.005));
  finalApproach(goal, 0.839);
  ros::Time::setNow(ros::Time(101));
  EXPECT_FALSE(nearby(goal, -0.005));
}

TEST_F(YawInPlaceFSMTest, NearbyPushedGoalAtRestUsesYawOnly)
{
  odom();
  EXPECT_FALSE(nearby(Eigen::Vector3d(1.2, 2, 3), 0.4));
  EXPECT_TRUE(nearby(Eigen::Vector3d(1.003, 2, 3), 0.4));
  EXPECT_TRUE(turning());
  EXPECT_DOUBLE_EQ(hold().x, 1.0);
}

TEST_F(YawInPlaceFSMTest, PublicServiceAcceptsRequestOverRosTransport)
{
  odom();
  EXPECT_TRUE(roundtrip(0.4).accepted);
  EXPECT_TRUE(turning());
}

TEST_F(YawInPlaceFSMTest, RejectsMissingMovingInvalidAndBusyRequests)
{
  EXPECT_FALSE(request(0.3).accepted);
  odom(0., 0., 1.0);
  EXPECT_FALSE(request(0.3).accepted);
  odom();
  EXPECT_FALSE(request(std::numeric_limits<double>::quiet_NaN()).accepted);
  EXPECT_FALSE(request(0.3, -0.1).accepted);
  EXPECT_FALSE(request(0.3, 2.).accepted);
  busy();
  EXPECT_FALSE(request(0.3).accepted);
}

TEST_F(YawInPlaceFSMTest, DefaultRateFirstRequestAndAlreadyAlignedReplacement)
{
  odom();
  ASSERT_TRUE(request(0.4).accepted);
  EXPECT_TRUE(turning());
  EXPECT_DOUBLE_EQ(hold().x, 1.0);
  tick(0.2, 0.1);
  ASSERT_TRUE(request(0.1).accepted);
  tick(0.01, 0.1);
  EXPECT_TRUE(waiting());
  EXPECT_TRUE(cancelled());
}

TEST_F(YawInPlaceFSMTest, WaitsForReferenceTimeAndAngularSettling)
{
  odom();
  ASSERT_TRUE(request(0.4).accepted);
  tick(0.2, 0.4);
  EXPECT_TRUE(turning()); // Odom alone cannot finish a still-moving reference.
  tick(0.3, 0.4, 0.2);
  EXPECT_TRUE(turning());
  tick(0.1, 0.4);
  EXPECT_TRUE(waiting());
  EXPECT_TRUE(cancelled());
}

TEST_F(YawInPlaceFSMTest, TimeoutAndStaleOdomCancelServer)
{
  odom();
  ASSERT_TRUE(request(0.4).accepted);
  tick(2.5, 0.0);
  EXPECT_TRUE(waiting());
  EXPECT_TRUE(cancelled());
  ASSERT_TRUE(request(0.4).accepted);
  tick(0.6, 0.0, 0.0, false);
  EXPECT_TRUE(waiting());
  EXPECT_TRUE(cancelled());
}

TEST_F(YawInPlaceFSMTest, AutomaticFinishHoldsEndpointAndRejectsExternalInterruption)
{
  odom();
  ASSERT_TRUE(automatic(0.4));
  EXPECT_DOUBLE_EQ(hold().x, 4.0);
  EXPECT_FALSE(request(0.3).accepted);
  tick(0.5, 0.4);
  EXPECT_TRUE(waiting());
  EXPECT_TRUE(cancelled());
}

TEST_F(YawInPlaceFSMTest, MandatoryStopCancelsYawAndMappingDisallowsRequests)
{
  odom();
  ASSERT_TRUE(request(0.4).accepted);
  mandatoryStop();
  EXPECT_TRUE(cancelled());
  EXPECT_FALSE(request(0.2).accepted);
}

TEST_F(YawInPlaceFSMTest, MappingDisallowsRequests)
{
  odom();
  mapping();
  EXPECT_FALSE(request(0.2).accepted);
}
} // namespace diff_planner

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  ros::init(argc, argv, "yaw_fsm_test");
  return RUN_ALL_TESTS();
}
