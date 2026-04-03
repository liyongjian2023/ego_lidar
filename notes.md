# ego_lidar_ws 代码架构笔记

## 1. 工作区总览

这个工作区是一个基于 ROS1 `catkin` 的无人机系统，核心目标是把传感器输入、状态估计、在线规划、轨迹执行、飞控控制和仿真工具串成一套完整链路。

从目录结构上看，代码大致分成几块：

- `faster-lio/`
  - 激光惯导里程计与点云建图
- `livox_ros_driver/`、`livox_ros_driver2/`
  - Livox 雷达驱动
- `ekf_pose/`
  - IMU 与外部里程计融合
- `planner/`
  - 环境建模、路径搜索、轨迹优化、规划状态机、多机桥接
- `traj_actor/`
  - 轨迹执行与 PX4 控制接口
- `uav_simulator/`
  - 仿真器、局部感知、地图生成、可视化工具、公共消息

一句话理解整套系统：

`传感器/驱动 -> 状态估计 -> 规划 -> 轨迹采样 -> 控制器 -> 飞控/仿真器`

---

## 2. 主运行链路

### 2.1 实机主链路

当前代码里的实机主链路可以概括为：

`livox_ros_driver2 -> faster_lio -> ekf_pose -> ego_planner -> traj_server -> px4ctrl -> PX4`

对应的关键文件有：

- [mapping_with_driver.launch](/home/hw/projects/ego_lidar_ws/src/faster-lio/launch/mapping_with_driver.launch)
- [advanced_param_exp.xml](/home/hw/projects/ego_lidar_ws/src/planner/plan_manage/launch/advanced_param_exp.xml)
- [run_in_exp.launch](/home/hw/projects/ego_lidar_ws/src/planner/plan_manage/launch/run_in_exp.launch)
- [run_ctrl.launch](/home/hw/projects/ego_lidar_ws/src/traj_actor/px4ctrl/launch/run_ctrl.launch)

主链路中的真实数据流是：

1. 雷达驱动发布点云和 IMU
2. `faster_lio` 输出点云配准结果和激光里程计
3. `ekf_pose` 将 IMU 与里程计融合成 `/ekf/ekf_odom`
4. `ego_planner` 基于 `/ekf/ekf_odom` 和 `/cloud_registered` 做局部规划
5. `traj_server` 把规划轨迹采样成控制参考
6. `px4ctrl` 把控制参考转成 PX4 可以接收的姿态控制命令

### 2.2 仿真主链路

仿真链路主要由以下模块组成：

`地图/环境 -> position_cmd -> so3_control -> so3_quadrotor_simulator`

或者更完整地写成：

`mockamap/map_generator/local_sensing -> ego_planner -> traj_server -> so3_control -> so3_quadrotor_simulator`

对应关键文件：

- [simulator_example.launch](/home/hw/projects/ego_lidar_ws/src/uav_simulator/so3_quadrotor_simulator/launch/simulator_example.launch)
- [so3_control_nodelet.cpp](/home/hw/projects/ego_lidar_ws/src/uav_simulator/so3_control/src/so3_control_nodelet.cpp)
- [quadrotor_simulator_so3.cpp](/home/hw/projects/ego_lidar_ws/src/uav_simulator/so3_quadrotor_simulator/src/quadrotor_simulator_so3.cpp)

### 2.3 旁路模块

除了主链路，系统里还有几条旁路：

- 多机桥接链：`swarm_bridge`
- 可视化/交互链：`rviz_plugins`、`odom_visualization`
- 局部感知链：`map_generator`、`local_sensing`、`drone_detect`
- Unity 联调链：`ros_tcp_endpoint`

---

## 3. 模块划分

### 3.1 传感器驱动与状态估计模块

#### 1. `livox_ros_driver` / `livox_ros_driver2`

职责：

- 接入 Livox 雷达
- 发布点云和 IMU 数据

说明：

- `livox_ros_driver` 是旧版驱动
- `livox_ros_driver2` 是新版驱动
- 仓库里两者并存，但当前主 launch 更偏向使用 `livox_ros_driver2`

注意：

- `faster_lio` 的源码仍直接包含旧版 `livox_ros_driver/CustomMsg.h`
- 这意味着“源码依赖旧消息定义，但 launch 拉起新版驱动”的现象同时存在

#### 2. `faster_lio`

职责：

- 激光惯导里程计
- 点云去畸变、配准、建图
- 输出点云和里程计

关键源码：

- [laser_mapping.cc](/home/hw/projects/ego_lidar_ws/src/faster-lio/src/laser_mapping.cc)

#### 3. `ekf_pose`

职责：

- 将 IMU 与 VIO/LIO/mocap/标签里程计等来源融合
- 输出更稳定的 `ekf_odom`

特点：

- 有多个入口版本
- 适配不同传感器组合和时序同步策略

---

### 3.2 规划模块

规划模块主要集中在 `planner/` 目录下，内部又分为四层：

#### 1. 环境建模层：`plan_env`

职责：

- 维护局部占据地图
- 融合点云或深度图
- 发布占据图和膨胀图

关键源码：

- [grid_map.cpp](/home/hw/projects/ego_lidar_ws/src/planner/plan_env/src/grid_map.cpp)

#### 2. 路径搜索层：`path_searching`

职责：

- 做离散搜索
- 典型实现是 A* 风格的路径搜索

关键源码：

- [dyn_a_star.cpp](/home/hw/projects/ego_lidar_ws/src/planner/path_searching/src/dyn_a_star.cpp)

#### 3. 轨迹优化层：`traj_opt`

职责：

- 将离散路径和边界条件变成平滑可飞轨迹
- 处理障碍物、动力学约束、多机间距等优化约束

关键源码：

- [poly_traj_optimizer.cpp](/home/hw/projects/ego_lidar_ws/src/planner/traj_opt/src/poly_traj_optimizer.cpp)

#### 4. 规划调度层：`plan_manage`

职责：

- 统一调度地图、搜索、优化模块
- 管理规划状态机
- 发布轨迹给执行层

关键源码：

- [ego_planner_node.cpp](/home/hw/projects/ego_lidar_ws/src/planner/plan_manage/src/ego_planner_node.cpp)
- [ego_replan_fsm.cpp](/home/hw/projects/ego_lidar_ws/src/planner/plan_manage/src/ego_replan_fsm.cpp)
- [planner_manager.cpp](/home/hw/projects/ego_lidar_ws/src/planner/plan_manage/src/planner_manager.cpp)

---

### 3.3 执行与控制模块

#### 1. `planner/plan_manage` 内置 `traj_server`

职责：

- 接收规划器输出的整条轨迹
- 按当前时间采样轨迹
- 生成时刻级别的 `PositionCommand`

关键源码：

- [traj_server.cpp](/home/hw/projects/ego_lidar_ws/src/planner/plan_manage/src/traj_server.cpp)

#### 2. `px4ctrl`

职责：

- 接收 `PositionCommand`
- 结合 odom、IMU、RC、PX4 状态
- 输出 PX4 offboard 所需的姿态控制量

关键源码：

- [px4ctrl_node.cpp](/home/hw/projects/ego_lidar_ws/src/traj_actor/px4ctrl/src/px4ctrl_node.cpp)
- [PX4CtrlFSM.h](/home/hw/projects/ego_lidar_ws/src/traj_actor/px4ctrl/src/PX4CtrlFSM.h)

#### 3. `traj_actor/traj_server`

职责：

- 提供另一套轨迹执行适配器
- 将 `PolynomialTrajectory` 采样成 `PositionCommand`

说明：

- 它和 `plan_manage` 里的 `traj_server` 名字相同
- 但输入消息类型不同
- 更像旧执行链或独立执行链

#### 4. `so3_control`

职责：

- 仿真控制器
- 消费 `PositionCommand`
- 输出 `SO3Command`

#### 5. `so3_quadrotor_simulator`

职责：

- 仿真四旋翼动力学
- 接收 `SO3Command`
- 输出仿真 odom、IMU、电机状态

---

### 3.4 仿真、感知与工具模块

#### 1. `map_generator`

职责：

- 根据无人机当前位置生成局部/全局点云地图

#### 2. `local_sensing`

职责：

- 从地图和位姿渲染局部深度、彩色深度和局部感知点云

#### 3. `mockamap`

职责：

- 生成随机地图、迷宫地图或噪声地图

#### 4. `drone_detect`

职责：

- 基于深度图和其他无人机 odom 估计相对位姿误差

#### 5. `swarm_bridge`

职责：

- 多机 odom、轨迹、目标点、摇杆消息桥接

#### 6. `odom_visualization`

职责：

- 将 odom 可视化为路径、速度、协方差、模型等

#### 7. `rviz_plugins`

职责：

- RViz 中发目标点、交互式输入规划目标

#### 8. `Unity_utils`

职责：

- 通过 TCP 将 ROS 与 Unity 联调

---

## 4. 核心话题与消息

下面只列主链路和最常用模块的核心接口。

### 4.1 `faster_lio`

输入：

- `/livox/lidar`
  - 默认值，类型取决于雷达类型
  - Livox 场景下通常是 `livox_ros_driver::CustomMsg`
- `/livox/imu`
  - `sensor_msgs/Imu`

输出：

- `/cloud_registered`
  - `sensor_msgs/PointCloud2`
  - 世界系下配准点云
- `/cloud_registered_body`
  - `sensor_msgs/PointCloud2`
  - 机体系点云
- `/cloud_registered_effect_world`
  - `sensor_msgs/PointCloud2`
  - 有效点云
- `/Odometry_faster_lio`
  - `nav_msgs/Odometry`
  - LIO 输出里程计
- `/path`
  - `nav_msgs/Path`

---

### 4.2 `ekf_pose`

实机链典型输入：

- `/mavros/imu/data`
  - `sensor_msgs/Imu`
- `/Odometry_faster_lio`
  - `nav_msgs/Odometry`

输出：

- `/ekf/ekf_odom`
  - `nav_msgs/Odometry`
- `cam_ekf_odom`
  - `nav_msgs/Odometry`

---

### 4.3 `ego_planner`

代码内相对输入：

- `odom_world`
  - `nav_msgs/Odometry`
- `grid_map/odom`
  - `nav_msgs/Odometry`
- `grid_map/cloud`
  - `sensor_msgs/PointCloud2`
- `grid_map/depth`
  - `sensor_msgs/Image`
- `grid_map/pose`
  - `geometry_msgs/PoseStamped` 或 `nav_msgs/Odometry`
- `/goal_with_id`
  - `quadrotor_msgs/GoalSet`
- `/traj_start_trigger`
  - `geometry_msgs/PoseStamped`
- `planning/broadcast_traj_recv`
  - `traj_utils/MINCOTraj`

在当前实机 launch 中实际接线为：

- `~odom_world -> /ekf/ekf_odom`
- `~grid_map/odom -> /ekf/ekf_odom`
- `~grid_map/cloud -> /cloud_registered`
- `~planning/trajectory -> /drone_0_planning/trajectory`
- `~planning/data_display -> /drone_0_planning/data_display`
- `~planning/broadcast_traj_send -> /broadcast_traj_from_planner`
- `~planning/broadcast_traj_recv -> /broadcast_traj_to_planner`

输出：

- `/drone_0_planning/trajectory`
  - `traj_utils/PolyTraj`
- `/broadcast_traj_from_planner`
  - `traj_utils/MINCOTraj`
- `/drone_0_planning/data_display`
  - `traj_utils/DataDisp`
- `planning/heartbeat`
  - `std_msgs/Empty`
- `/ground_height_measurement`
  - `std_msgs/Float64`

---

### 4.4 `plan_env/GridMap`

输入：

- `grid_map/odom`
  - `nav_msgs/Odometry`
- `grid_map/cloud`
  - `sensor_msgs/PointCloud2`

或者：

- `grid_map/depth`
  - `sensor_msgs/Image`
- `grid_map/pose`
  - `geometry_msgs/PoseStamped`

输出：

- `grid_map/occupancy`
  - `sensor_msgs/PointCloud2`
- `grid_map/occupancy_inflate`
  - `sensor_msgs/PointCloud2`

---

### 4.5 `traj_server`（规划链内）

输入：

- `planning/trajectory`
  - `traj_utils/PolyTraj`
- `heartbeat`
  - `std_msgs/Empty`

在当前主 launch 中实际接线：

- `~planning/trajectory -> /drone_0_planning/trajectory`
- `~heartbeat -> /drone_0_ego_planner_node/planning/heartbeat`

输出：

- `/setpoints_cmd`
  - 本质消息为 `quadrotor_msgs/PositionCommand`
  - 代码内默认发布 `/position_cmd`，在 launch 中被 remap 为 `/setpoints_cmd`

---

### 4.6 `px4ctrl`

输入：

- `/ekf/ekf_odom`
  - `nav_msgs/Odometry`
- `/setpoints_cmd`
  - `quadrotor_msgs/PositionCommand`
- `/mavros/imu/data`
  - `sensor_msgs/Imu`
- `/mavros/state`
  - `mavros_msgs/State`
- `/mavros/extended_state`
  - `mavros_msgs/ExtendedState`
- `/mavros/rc/in`
  - `mavros_msgs/RCIn`
- `/mavros/battery`
  - `sensor_msgs/BatteryState`
- `takeoff_land`
  - `quadrotor_msgs/TakeoffLand`

输出：

- `/mavros/setpoint_raw/attitude`
  - `mavros_msgs/AttitudeTarget`
- `/traj_start_trigger`
  - `geometry_msgs/PoseStamped`
- `/debugPx4ctrl`
  - `quadrotor_msgs/Px4ctrlDebug`

---

### 4.7 `so3_control`

输入：

- `odom`
  - `nav_msgs/Odometry`
- `position_cmd`
  - `quadrotor_msgs/PositionCommand`
- `imu`
  - `sensor_msgs/Imu`
- `enable_motors`
  - `std_msgs/Bool`
- `corrections`
  - `quadrotor_msgs/Corrections`

输出：

- `so3_cmd`
  - `quadrotor_msgs/SO3Command`

---

### 4.8 `so3_quadrotor_simulator`

输入：

- `cmd`
  - 仿真 launch 中被 remap 为 `/so3_cmd`
- `force_disturbance`
- `moment_disturbance`

输出：

- `odom`
  - `nav_msgs/Odometry`
- `imu`
  - `sensor_msgs/Imu`
- `des_rpm`
  - `quadrotor_msgs/Motor`
- `real_rpm`
  - `quadrotor_msgs/Motor`
- `sim_quad_status`
  - `quadrotor_msgs/QuadStatus`

---

### 4.9 `swarm_bridge`

核心输入输出：

- `my_odom -> /others_odom`
  - `nav_msgs/Odometry`
- `/broadcast_traj_from_planner <-> /broadcast_traj_to_planner`
  - `traj_utils/MINCOTraj`
- `/goal_user2brig -> /goal_brig2plner`
  - `quadrotor_msgs/GoalSet`
- `/joystick_from_users -> /joystick_from_bridge`
  - `sensor_msgs/Joy`

---

## 5. 规划层详解

规划层并不是一个单节点，而是一个“状态机 + 地图 + 搜索 + 优化”的组合。

### 5.1 规划层内部结构

#### 1. `EGOReplanFSM`

位于 [ego_replan_fsm.cpp](/home/hw/projects/ego_lidar_ws/src/planner/plan_manage/src/ego_replan_fsm.cpp)。

职责：

- 接收目标点、里程计、多机广播轨迹
- 判断当前处于哪个规划状态
- 决定何时规划、何时重规划、何时紧急停车

状态机包括：

- `INIT`
- `WAIT_TARGET`
- `SEQUENTIAL_START`
- `GEN_NEW_TRAJ`
- `REPLAN_TRAJ`
- `EXEC_TRAJ`
- `EMERGENCY_STOP`

状态机含义：

- `INIT`
  - 等待 odom 就绪
- `WAIT_TARGET`
  - 等待规划目标
- `SEQUENTIAL_START`
  - 多机顺序启动，或者单机第一次规划
- `GEN_NEW_TRAJ`
  - 重新从全局目标生成新轨迹
- `REPLAN_TRAJ`
  - 基于当前局部轨迹做重规划
- `EXEC_TRAJ`
  - 正在执行当前轨迹
- `EMERGENCY_STOP`
  - 发现风险后进入紧急停车流程

#### 2. `EGOPlannerManager`

位于 [planner_manager.cpp](/home/hw/projects/ego_lidar_ws/src/planner/plan_manage/src/planner_manager.cpp)。

职责：

- 初始化 `GridMap`
- 初始化 `PolyTrajOptimizer`
- 调用不同规划模块完成一次规划

它是规划层真正的组装器。

#### 3. `GridMap`

职责：

- 根据点云或深度图生成局部占据地图
- 膨胀障碍物
- 为搜索和优化提供碰撞检查环境

#### 4. `AStar` / `PolyTrajOptimizer`

职责：

- `AStar` 负责离散路径搜索
- `PolyTrajOptimizer` 负责生成平滑轨迹并检查障碍物、动力学和多机约束

### 5.2 规划层输入输出逻辑

规划层输入主要是：

- 当前状态：`odom_world`
- 局部环境：点云或深度图
- 用户目标：`GoalSet` 或 `traj_start_trigger`
- 多机邻居轨迹：`MINCOTraj`

规划层输出主要是：

- 本机局部轨迹：`PolyTraj`
- 多机广播轨迹：`MINCOTraj`
- 心跳：`planning/heartbeat`

规划层本身不直接生成飞控控制量。

### 5.3 规划层最重要的设计点

最重要的一点是：规划层输出的是“轨迹描述”，不是控制命令。

这意味着它只负责回答一个问题：

“未来几秒钟，飞机应该沿着哪条平滑轨迹飞行？”

而不是：

“当前这个控制周期应该给飞控多大姿态角、多大角速度或多大推力。”

这也是后面 `PolyTraj` 和 `PositionCommand` 的本质区别。

---

## 6. 执行层详解

执行层负责把“轨迹”变成“控制量”。

执行层通常分成两步：

1. 轨迹采样
2. 控制器求解

### 6.1 第一步：`traj_server` 做轨迹采样

`traj_server` 不做规划，它只做一件事：

把整条 `PolyTraj` 按当前时间 `t` 采样成单时刻的参考状态。

采样结果包括：

- 位置
- 速度
- 加速度
- jerk
- yaw
- yaw_dot

然后它把这些结果打包成 `quadrotor_msgs/PositionCommand`。

也就是说：

- `PolyTraj` 是整条数学曲线
- `PositionCommand` 是当前时刻的参考点

此外，`traj_server` 还订阅 `heartbeat`。如果规划器心跳丢失，它会停止正常轨迹推进，转为保持当前位置的安全输出。

### 6.2 第二步：控制器把 `PositionCommand` 变成飞控命令

#### 实机执行：`px4ctrl`

`px4ctrl` 的输入不只是 `PositionCommand`，还必须综合：

- 当前 odom
- IMU
- PX4 连接状态
- 遥控器输入
- 电池
- 起降命令

它内部有自己的有限状态机：

- `MANUAL_CTRL`
- `AUTO_HOVER`
- `CMD_CTRL`
- `AUTO_TAKEOFF`
- `AUTO_LAND`

执行逻辑大致是：

1. 判断是否允许外部控制接管
2. 如果允许，则读取 `PositionCommand`
3. 结合 odom 和 IMU 求解控制量
4. 输出到 `/mavros/setpoint_raw/attitude`

所以 `px4ctrl` 真正承担的是：

- 轨迹跟踪控制器
- PX4 offboard 接口层
- 安全状态机

#### 仿真执行：`so3_control`

在仿真链中，不需要通过 PX4，因此执行链会换成：

`PositionCommand -> so3_control -> SO3Command -> simulator`

这里：

- `PositionCommand` 仍然是轨迹采样输出
- `so3_control` 负责把它变成姿态/力控制命令
- `SO3Command` 再喂给仿真器

### 6.3 执行层最重要的设计点

执行层负责回答的问题是：

“现在这一时刻，应该给控制器什么参考，控制器再输出什么姿态/推力控制量，才能跟踪规划轨迹？”

所以执行层天然比规划层更实时、更细粒度，也更依赖 odom、IMU 和控制状态。

---

## 7. `PolyTraj` 与 `PositionCommand`

这是理解整个系统最关键的一组消息。

### 7.1 `PolyTraj` 是什么

定义见 [PolyTraj.msg](/home/hw/projects/ego_lidar_ws/src/planner/traj_utils/msg/PolyTraj.msg)。

字段包括：

- `drone_id`
- `traj_id`
- `start_time`
- `order`
- `coef_x`
- `coef_y`
- `coef_z`
- `duration`

含义：

- 它描述的是一整条分段多项式轨迹
- 每段轨迹在 x/y/z 三个方向都有系数
- `duration` 给出每一段持续时间

它回答的问题是：

“未来一段时间，整条轨迹长什么样？”

### 7.2 `PositionCommand` 是什么

定义见 [PositionCommand.msg](/home/hw/projects/ego_lidar_ws/src/uav_simulator/Utils/quadrotor_msgs/msg/PositionCommand.msg)。

字段包括：

- `position`
- `velocity`
- `acceleration`
- `jerk`
- `yaw_dir`
- `yaw_dir_dot`
- `yaw`
- `yaw_dot`
- `kx`
- `kv`
- `trajectory_id`
- `trajectory_flag`

含义：

- 它描述的是当前时刻的参考状态
- 是控制器实际用来跟踪的输入

它回答的问题是：

“现在这一刻，飞机应该在哪、速度多少、加速度多少、机头朝哪？”

### 7.3 两者关系

关系可以写成：

`PolyTraj --按时间采样--> PositionCommand --控制器求解--> 姿态/推力命令`

或者更完整一点：

`ego_planner -> PolyTraj -> traj_server -> PositionCommand -> px4ctrl/so3_control -> PX4/仿真器`

### 7.4 一句话区分

- `PolyTraj` 是整条轨迹的数学表达
- `PositionCommand` 是当前时刻的跟踪参考

---

## 8. `PolyTraj -> PositionCommand -> PX4` 细化流程

这一节补充说明两件事：

1. `traj_server` 如何把 `PolyTraj` 转成 `PositionCommand`
2. `px4ctrl` 收到 `PositionCommand` 后如何处理，并最终向 PX4 发送什么

### 8.1 `traj_server` 如何把 `PolyTraj` 变成 `PositionCommand`

关键源码：

- [traj_server.cpp](/home/hw/projects/ego_lidar_ws/src/planner/plan_manage/src/traj_server.cpp)

#### 第一步：重建内部轨迹对象

在 `polyTrajCallback()` 中，`traj_server` 会先检查：

- `order == 5`
- `duration.size() * (order + 1) == coef_x.size()`

这说明当前实现只支持 5 阶分段多项式，每一段每个轴都有 6 个系数。

随后它会做如下操作：

- 把 `coef_x / coef_y / coef_z` 按段拆开
- 每一段组装成一个 `3x6` 的 `CoefficientMat`
- 再结合 `duration` 构造 `poly_traj::Trajectory`

也就是说，`PolyTraj.msg` 中只是“轨迹参数”，真正执行时先被还原成 C++ 内部轨迹对象。

同时还会记录：

- `start_time_`
- `traj_duration_`
- `traj_id_`
- `receive_traj_ = true`

#### 第二步：100Hz 定时采样

`traj_server` 在 `main()` 中创建了一个 `0.01s` 的 timer，因此它是以大约 100Hz 的频率工作。

在每次 `cmdCallback()` 中，会先计算当前轨迹时间：

`t_cur = ros::Time::now() - start_time_`

然后从内部轨迹对象中采样：

- `traj_->getPos(t_cur)`
- `traj_->getVel(t_cur)`
- `traj_->getAcc(t_cur)`
- `traj_->getJer(t_cur)`

这些采样结果分别填入：

- `PositionCommand.position`
- `PositionCommand.velocity`
- `PositionCommand.acceleration`
- `PositionCommand.jerk`

所以 `traj_server` 本质上就是“轨迹按时展开器”。

#### 第三步：yaw 由 `traj_server` 自己生成

`PolyTraj` 本身不带 yaw，所以 `traj_server` 会自己生成朝向：

- 取未来 `time_forward_` 时刻的位置
- 用“未来位置 - 当前位置”得到前向方向向量
- 再用 `atan2(dir.y, dir.x)` 生成 yaw

代码里还做了一层 yaw 变化率和角加速度限幅，避免机头方向突变。

因此当前系统的 yaw 不是规划器显式优化出来的，而是执行前根据轨迹切线方向临时生成的。

#### 第四步：组装并发布 `PositionCommand`

`publish_cmd()` 最终填充的字段包括：

- `header`
- `trajectory_flag = READY`
- `trajectory_id`
- `position`
- `velocity`
- `acceleration`
- `jerk`
- `yaw`
- `yaw_dot`

然后发布到 `/position_cmd`，在主 launch 中被 remap 成 `/setpoints_cmd`。

#### 第五步：heartbeat 超时保护

`traj_server` 同时订阅 `heartbeat`。

如果超过 `0.5s` 没有收到规划器心跳，它会：

- 停止继续跟随原轨迹
- 发布当前位置悬停命令
- 速度、加速度、jerk 全部清零
- yaw 保持当前值

这是一层执行前的安全退化逻辑。

### 8.2 `px4ctrl` 收到 `PositionCommand` 后如何处理

关键源码：

- [px4ctrl_node.cpp](/home/hw/projects/ego_lidar_ws/src/traj_actor/px4ctrl/src/px4ctrl_node.cpp)
- [PX4CtrlFSM.cpp](/home/hw/projects/ego_lidar_ws/src/traj_actor/px4ctrl/src/PX4CtrlFSM.cpp)
- [input.cpp](/home/hw/projects/ego_lidar_ws/src/traj_actor/px4ctrl/src/input.cpp)
- [controller.cpp](/home/hw/projects/ego_lidar_ws/src/traj_actor/px4ctrl/src/controller.cpp)

#### 第一步：将消息字段解析为内部命令缓存

`PositionCommand` 被 `Command_Data_t::feed()` 接收后，当前实现只读取以下字段：

- `position`
- `velocity`
- `acceleration`
- `jerk`
- `yaw`
- `yaw_dot`

并保存到内部变量：

- `cmd_data.p`
- `cmd_data.v`
- `cmd_data.a`
- `cmd_data.j`
- `cmd_data.yaw`
- `cmd_data.yaw_rate`

注意：

- 当前实现没有使用 `yaw_dir`
- 当前实现没有使用 `yaw_dir_dot`
- 当前实现没有使用消息里的 `kx` / `kv`
- 当前实现也没有使用 `trajectory_flag` 做控制分支

#### 第二步：先过状态机，再决定是否使用该命令

`px4ctrl` 的主入口不是“回调里直接控”，而是周期性执行 `PX4CtrlFSM::process()`。

其核心状态机有：

- `MANUAL_CTRL`
- `AUTO_HOVER`
- `CMD_CTRL`
- `AUTO_TAKEOFF`
- `AUTO_LAND`

`PositionCommand` 只有在以下条件同时满足时才真正生效：

- 当前已经进入 `AUTO_HOVER`
- 遥控器允许 `command mode`
- `cmd_is_received(now_time)` 为真
- PX4 当前模式已经是 `OFFBOARD`

满足这些条件后，状态机会进入 `CMD_CTRL`，并通过 `get_cmd_des()` 将 `cmd_data` 转成 `Desired_State_t des`。

如果：

- 遥控器退出 command mode
- odom 超时
- 命令超时

状态机会退回 `AUTO_HOVER` 或 `MANUAL_CTRL`。

因此 `px4ctrl` 并不是无条件执行上层发来的命令，而是有一层严格的接管门控。

#### 第三步：控制器根据配置选择控制算法

在状态机决定好 `des` 之后，`px4ctrl` 会根据参数 `pose_solver` 选择控制算法：

- `0 -> update_alg0()`
- `1 -> update_alg1()`
- `2 -> update_alg2()`

当前默认配置文件 [ctrl_param_fpv.yaml](/home/hw/projects/ego_lidar_ws/src/traj_actor/px4ctrl/config/ctrl_param_fpv.yaml) 中：

- `pose_solver: 0`
- `use_bodyrate_ctrl: false`

因此默认实际使用的是：

- `Controller::update_alg0()`
- 姿态控制模式，而不是 bodyrate 模式

#### 第四步：控制器内部在做什么

以默认的 `update_alg0()` 为例，内部流程是：

1. 用当前位置和速度误差计算反馈加速度  
   调用 `computePIDErrorAcc()`，这里使用的是控制器内部参数 `Kp` 和 `Kv`

2. 将反馈加速度和参考加速度 `des.a` 合成总期望加速度

3. 调用 `minimumSingularityFlatWithDrag()`  
   根据：
   - `des.v`
   - `des.a`
   - `des.j`
   - `des.yaw`
   - `des.yaw_rate`

   求解：
   - 期望姿态
   - 前馈角速度
   - 对应推力方向

4. 用 `computeFeedBackControlBodyrates()` 再根据姿态误差叠加一层反馈角速度

5. 用 `computeDesiredCollectiveThrustSignal()` 将总期望加速度映射成归一化推力/油门量

也就是说，`PositionCommand` 在 `px4ctrl` 中不是被直接转发，而是被转换成：

- 期望姿态
- 期望角速度
- 期望推力

#### 第五步：最终发给 PX4 的是什么

`px4ctrl` 最终发给 PX4 的并不是位置命令，也不是 `PositionCommand` 本身，而是 MAVROS 的：

- `mavros_msgs::AttitudeTarget`

发布 topic 是：

- `/mavros/setpoint_raw/attitude`

分两种模式：

##### 模式 A：姿态控制模式

当 `use_bodyrate_ctrl == false` 时，调用 `publish_attitude_ctrl()`，发送：

- `orientation.x/y/z/w`
- `thrust`

并忽略 roll/pitch/yaw rate。

这就是当前默认模式。

##### 模式 B：角速度控制模式

当 `use_bodyrate_ctrl == true` 时，调用 `publish_bodyrate_ctrl()`，发送：

- `body_rate.x/y/z`
- `thrust`

并忽略姿态四元数。

### 8.3 一句话总结这一整条执行链

`PolyTraj` 是整条轨迹的参数化表达。  
`traj_server` 把它按时间展开，变成当前时刻的 `PositionCommand`。  
`px4ctrl` 再把 `PositionCommand` 经过状态机和控制律，转换成 `mavros_msgs::AttitudeTarget`，最终发给 PX4。

如果要更细一点，可以写成：

`PolyTraj -> poly_traj::Trajectory -> 100Hz采样 -> PositionCommand -> Desired_State_t -> 姿态/推力求解 -> AttitudeTarget -> PX4`

---

## 9. 常见重叠点与风险

### 9.1 两代 Livox 驱动并存

问题：

- `livox_ros_driver`
- `livox_ros_driver2`

两套驱动同时存在，而且当前代码里存在：

- 源码依赖旧版消息
- launch 启动新版驱动

这会让“真实主路径”不够统一。

### 9.2 两个 `traj_server`

存在两份同名模块：

- `planner/plan_manage/src/traj_server.cpp`
- `traj_actor/traj_server/src/traj_server.cpp`

两者的主要区别是：

- 前者吃 `traj_utils/PolyTraj`
- 后者吃 `quadrotor_msgs/PolynomialTrajectory`

因此在阅读或扩展执行链时，必须先确认当前系统实际使用的是哪一个。

### 9.3 `uav_simulator/` 目录职责过宽

这个目录里同时放了：

- 仿真器
- 地图生成
- 公共消息
- RViz 插件
- 工具包

目录语义比较宽，后续维护时容易把“仿真逻辑”和“通用基础设施”混在一起。

---

## 10. 阅读代码建议

如果要继续深入，建议按下面顺序阅读：

1. [mapping_with_driver.launch](/home/hw/projects/ego_lidar_ws/src/faster-lio/launch/mapping_with_driver.launch)
2. [run_in_exp.launch](/home/hw/projects/ego_lidar_ws/src/planner/plan_manage/launch/run_in_exp.launch)
3. [advanced_param_exp.xml](/home/hw/projects/ego_lidar_ws/src/planner/plan_manage/launch/advanced_param_exp.xml)
4. [ego_replan_fsm.cpp](/home/hw/projects/ego_lidar_ws/src/planner/plan_manage/src/ego_replan_fsm.cpp)
5. [planner_manager.cpp](/home/hw/projects/ego_lidar_ws/src/planner/plan_manage/src/planner_manager.cpp)
6. [traj_server.cpp](/home/hw/projects/ego_lidar_ws/src/planner/plan_manage/src/traj_server.cpp)
7. [px4ctrl_node.cpp](/home/hw/projects/ego_lidar_ws/src/traj_actor/px4ctrl/src/px4ctrl_node.cpp)
8. [PX4CtrlFSM.h](/home/hw/projects/ego_lidar_ws/src/traj_actor/px4ctrl/src/PX4CtrlFSM.h)

如果只想抓主线，重点看：

- 里程计从哪里来
- 规划器吃什么输入
- 轨迹如何被采样
- 控制器最后向 PX4 发什么
