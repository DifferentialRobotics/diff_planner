# 原地转 yaw 接口

原地旋转和到达位置后的 yaw 补转共用 `YAW_IN_PLACE` 状态。服务器以 100 Hz
生成沿最短弧、受最大角速度限制的 yaw 参考，同时保持位置参考不变，线速度、
线加速度和 jerk 均为零。这里限制的是参考 yaw 的速度，实际运动由飞控跟踪。

## 外部调用

使用现有 launch 文件时，drone 0 的接口为：

- Service：`/drone_0_planning/yaw_in_place`
- 类型：`diff_planner/YawInPlace`
- 状态 topic：`/drone_0_planning/yaw_in_place_status`
- 状态类型：`traj_utils/YawInPlaceStatus`

多机将 `0` 替换为对应的 `drone_id`。直接启动节点时，接口位于节点私有命名空间下的
`planning/yaw_in_place` 和 `planning/yaw_in_place_status`，可用 ROS remap 调整。

请求只有两个字段：

| 字段 | 单位 | 约定 |
| --- | --- | --- |
| `target_yaw` | rad | world 系绝对 yaw，内部归一化到 ±π，沿最短角度弧旋转 |
| `max_yaw_rate` | rad/s | `0` 使用 `manager/max_yaw_rate`；正数不得超过该上限 |

响应中的 `accepted` 仅表示请求已被规划器受理，`message` 给出原因；最终结果以状态 topic
为准。一次受理后无需持续调用 service。成功和失败状态会保留，供后加入的订阅者读取。

受理条件：规划器处于 `WAIT_TARGET` 且没有待执行位置任务，或正在执行外部请求的纯转；
`mapping_only=false`；没有 mandatory stop；odom 有效且最近 0.5 秒内更新，线速度不超过
`fsm/yaw_in_place_stop_speed`（默认 0.15 m/s）。飞行任务及其自动补转期间返回 busy。
纯转可以在首次位置轨迹之前使用，此时固定位置取受理时的 odom 位置。

新的外部纯转请求替换之前的外部纯转请求；新的位置目标或 mandatory stop 会取消纯转。
状态 topic 表示当前/最近一次纯转任务，不提供多客户端请求队列；调用方应串行提交并等待结果。
不要直接发布内部 `planning/yaw_in_place_cmd` topic，它用于 FSM 和服务器之间的执行控制。

```bash
# 转到 world 系 yaw=90°，最大角速度 0.5 rad/s
rosservice call /drone_0_planning/yaw_in_place \
  "{target_yaw: 1.57079632679, max_yaw_rate: 0.5}"

# 查看受理后的执行结果
rostopic echo /drone_0_planning/yaw_in_place_status
```

Python：

```python
import rospy
from diff_planner.srv import YawInPlace

rospy.wait_for_service('/drone_0_planning/yaw_in_place')
turn = rospy.ServiceProxy('/drone_0_planning/yaw_in_place', YawInPlace)
result = turn(target_yaw=1.57079632679, max_yaw_rate=0.5)
if not result.accepted:
    rospy.logwarn(result.message)
```

状态码定义在消息中：

| state | 常量 | 含义 |
| --- | --- | --- |
| 0 | `IDLE` | 尚未启动纯转任务 |
| 1 | `TURNING` | 正在旋转/等待 odom 稳定 |
| 2 | `SUCCEEDED` | 参考预计时间已到，odom yaw 误差和角速度均满足阈值 |
| 3 | `TIMED_OUT` | 超过预计时间加稳定等待时间，或 odom 超时；已取消旋转参考 |
| 4 | `PREEMPTED` | 被新纯转、新位置目标、急停等中断；已取消旧旋转参考 |

`target_yaw` 为本次目标，`yaw_error` 为 `target_yaw - odom_yaw` 的最短有符号角度差，单位 rad。
内部补转同样发布这些状态。新的请求会从 `TURNING` 开始覆盖上一次终态。

## 自动补转

`/goal` 的有效非零四元数指定终点 yaw；无效/全零四元数保持原有自动航向行为。
普通飞行期间 yaw 规划遵守 `manager/max_yaw_rate`，当位置轨迹时间不足时只转到可达角度，
剩余目标 yaw 仍由 FSM 保存。最终位置轨迹必须完整可执行，实际位置位于
`manager/touch_goal_dist` 内、线速度已稳定，才允许进入原地补转。执行前缀被截断的轨迹不会
被视作最终到达。最终位置轨迹的锁存依据位置可执行性，允许 yaw 留待原地补齐。

完成纯转需要同时满足：

1. 从启动起经过 `abs(shortest_yaw_error) / max_yaw_rate` 的预计参考时间；
2. odom yaw 误差不超过 `manager/terminal_yaw_tolerance`（默认 0.05 rad）；
3. odom yaw 角速度不超过 3°/s，且 odom 仍有效。

超过预计时间加 `fsm/yaw_in_place_settle_timeout`（默认 2 秒）后返回 `TIMED_OUT`，并停止
yaw 参考推进。正常完成后沿用原有导航任务完成及预设航点下一轮准备逻辑。

服务器收到新的有效位置轨迹时会退出纯转。执行中的位置轨迹优先于纯转命令，0.5 秒内
没有规划器心跳则停止旋转并保持最后一次位置/yaw 参考。服务器在纯转期间限制单步 `dt`
不超过 0.05 秒，避免调度延迟造成参考角度大幅跳变。

## 编译和验证

在 `diff-planner-edu` 工作空间中执行：

```bash
source /opt/ros/noetic/setup.bash
catkin_make --pkg traj_utils diff_planner -j2
catkin_make run_tests_diff_planner -j2
catkin_test_results build/test_results/diff_planner
source devel/setup.bash
```

新增消息/service 后，调用端也需要 source 更新后的工作空间环境。
测试覆盖 yaw 规划限速、时间不足时保留残余 yaw、跨 ±π 最短弧、FSM 的受理/完成/超时/急停，
以及真实 `traj_server` 的定点输出、重复指令、取消、位置轨迹抢占和心跳丢失。
