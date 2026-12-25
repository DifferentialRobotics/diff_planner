# traj_server 心跳失效修复与崩溃诊断

## 修复行为

原实现存在两个独立问题：无轨迹分支先于心跳检查，会继续使用 yaw 消息中的历史位置；超时分支没有 return，同一周期仍可能发布轨迹指令。

现在所有输出分支都先检查心跳。使用 SteadyTime 计算 0.5 秒超时，WallTimer 驱动检查，避免 ROS 仿真时间暂停掩盖失联。超时清空轨迹、偏航、到点状态及计时器，并立即返回，不再发布 PositionCommand。失联期间收到的轨迹和偏航也被拒绝；恢复心跳本身不会恢复旧指令，必须收到新指令。

px4ctrl 的 CMD_CTRL 在命令超时且遥控模式、里程计条件有效时调用 set_hov_with_odom() 进入 AUTO_HOVER。这个交接还需要等待 px4ctrl 的 msg_timeout/cmd，不能视为瞬间制动。未修改 user_command、正常偏航模式和落地前释放指令的逻辑。

## closed 能否直接替换

不能直接替换，但可以经过接口统一后共用实现。closed 源码位于 closed/src/diff_planner；此前仅检查 install 二进制得出的“只有二进制”判断已纠正。

closed 的 PolyTraj 包含 traj_order、yaw_order、coef_yaw、yaw_duration 和 traj_timeout；open 使用 order 和位置多项式，没有这些字段，当前 ROS 消息不兼容。

closed 的原地转向由 FSM 通过 YawInPlace service 受理，检查里程计新鲜度和静止速度，通过内部 planning/yaw_in_place_cmd 驱动 server。外部纯转固定点取当前 odom，自动补转固定点取轨迹终点，完成和超时由 FSM 根据 odom 判断。它并不直接订阅旧 /planning/yaw 接口。

共用 server 需要统一轨迹消息及飞行中 yaw 来源，并迁移 FSM 的纯转管理及消息/service；若保持 user_command 不变，还需兼容 /planning/yaw，将导航目标 yaw 与显式纯转区分，不能盲目把所有旧消息转换为纯转请求。普通导航附带的历史 position 不应作为纯转保持点。

closed 的失联分支会持续发布最后参考点，而本次 open 修复会释放到 px4ctrl AUTO_HOVER；合并时必须明确并统一失效策略，保留已修复的单调时钟检查和旧命令清理。当前仅完成源码评估，未实施两版合并。

## 崩溃诊断

在 diff_planner_node 和 traj_server 的 main 开始安装 backward::SignalHandling，覆盖进程内 FSM、规划管理、优化和地图调用栈。backward.hpp 原样复制自 /home/glq/SUPER-master/src/SUPER/super_planner/include/utils/header/backward.hpp，保留原许可。没有改变 user_command 或 px4ctrl。

构建依赖 libdw-dev；目标保留 -g、帧指针和 -rdynamic。启动时将 RLIMIT_CORE 软限制提升至硬限制；硬限制为零时输出提示，不更改全机 sysctl。实际 core 保存位置由部署机器的 kernel.core_pattern 决定。当前开发机使用 apport 管道，不能保证工作目录出现 core 文件。

部署前检查：

```bash
ulimit -Sc
ulimit -Hc
cat /proc/sys/kernel/core_pattern
```

在硬限制允许时，可在启动 roslaunch 的同一个 shell 中执行 `ulimit -c unlimited`。systemd 服务则需要设置 `LimitCORE=infinity`。崩溃堆栈写入 stderr，应保留 ROS 节点日志；保留与故障时完全对应的未剥离可执行文件、共享库和源码，供 GDB 读取 core。

```bash
gdb /path/to/diff_planner_node /path/to/core
# GDB 内执行：thread apply all bt full
```

规划计算卡住但进程未退出，不会自动产生崩溃信号。地面隔离复现时可用以下方式保留活进程快照（附加调试器会暂停进程，不能在飞行中操作）：

```bash
gcore -o /tmp/diff_planner_hang <PID>
gdb /path/to/diff_planner_node /tmp/diff_planner_hang.<PID>
```

第 82 次重规划具体卡在哪里仍未确定，本次修复的是失联后的错误输出路径。

## 验证

隔离 catkin workspace 构建 diff_planner_node、traj_server 及其依赖。隔离 ROS master 中运行 test/heartbeat_regression.py：覆盖正常原地转向、轨迹覆盖 A 点旧位置、轨迹执行期间心跳丢失、失联期间拒绝指令、心跳恢复不重放、恢复后新偏航/新轨迹、仅偏航状态心跳丢失。该测试必须在不连接飞机的独立 master 上运行。

独立 C++ 冒烟程序调用相同 crash_diagnostics 后触发 SIGABRT，检查源码行号堆栈及信号退出；测试子进程禁用 core 文件，以免开发机生成无用转储。真实 core 文件落盘仍需在部署机器按其 core_pattern 验证。未进行实机飞行验证。
