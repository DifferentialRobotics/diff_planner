# Internal planner-to-server command. External callers use the YawInPlace service.
# All angles are in radians in the world frame; rate must be finite and positive.
float64 target_yaw
float64 max_yaw_rate
# Used to initialize a stationary reference, including before the first trajectory.
geometry_msgs/Point hold_position
float64 start_yaw
# Stop yaw reference motion and hold its current position/yaw.
bool cancel
