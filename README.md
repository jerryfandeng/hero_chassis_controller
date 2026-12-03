# hero_chassis_controller

RoboMaster 英雄机器人麦克纳姆轮底盘的控制器，按 `ros_control` 插件实现，通过
`pluginlib` 注册为 `controller_interface::ControllerBase`，只依赖 `EffortJointInterface`。
本包由 `gdut-dynamic-x/rm_template` 改造而来。

## 包的架构与依赖
### 分层

| 分层 | 职责（一句话） | 关键类型 | 依赖 |
| ---- | -------------- | -------- | ---- |
| **接口层** | 取 4 个关节句柄，读状态、写力矩 | `EffortJointInterface` / `JointHandle` | `controller_interface`、`hardware_interface` |
| **解算层** | 底盘速度 ↔ 四轮转速| `setWheelTargets()` / `computeChassisVelocity()` | 无（只处理 `double`） |
| **闭环层** | 每轮一个 PID，把转速误差变成力矩 | `struct Wheel` + `control_toolbox::Pid` | `control_toolbox` |
| **估计层** | 由实际轮速积分位姿，发 `/odom` 与 TF | `OdometryPublisher` | `nav_msgs`、`tf` |

设计依据：只有接口层碰硬件（持有 JointHandle）；解算、闭环、估计三层只处理 double 数值，不持有任何句柄。

### 数据流

1. `cmdVelCallback()` 收 `/cmd_vel`；
2. `update()` 里逆运动学把底盘速度解成四轮目标转速；
3. 4 个 PID 各自算力矩，`setCommand()` 经接口层写出；
4. 同一拍读回**实际**轮速，正运动学 + 积分得到位姿，发 `/odom` 与 `odom → base_link`。

## 实现

每个轮子一个独立的 `control_toolbox::Pid` 做速度环：误差 = 目标转速 − 实测转速，
输出力矩写入 `EffortJointInterface`。四个轮子的句柄、PID 与目标速度封装在
`struct Wheel` 中，共四个实例，互不共享状态。

`/cmd_vel` 的速度指令参考系可通过 `config/controllers.yaml` 的
`cmd_vel_in_world` 切换：

- `false`（默认）：底盘坐标系模式，指令直接经逆运动学执行。
- `true`：全局坐标系（odom 系）模式。

### 速度控制

`update()` 每个周期读 `/cmd_vel`（`geometry_msgs/Twist`）最近一次的目标速度， 经麦克纳姆轮逆运动学换算成四个轮子的目标角速度，再由各自的 `control_toolbox::Pid`追到实测转速并输出力矩。

#### 逆运动学公式

- ω_LF = (vx − vy − K·ω_z) / r
- ω_RF = (vx + vy + K·ω_z) / r
- ω_LB = (vx + vy − K·ω_z) / r
- ω_RB = (vx − vy + K·ω_z) / r

### 里程计

新增 `OdometryPublisher` 类（`include/hero_chassis_controller/odometry_publisher.h`
+ `src/odometry_publisher.cpp`），编译进同一个 `libhero_chassis_controller.so`，
  由 `HeroChassisController::update()` 驱动，不是独立节点。

由四个轮子的**实际转速**（`joint.getVelocity()`）经正运动学算出底盘速度：
- vx = r/4 · ( w_lf + w_rf + w_lb + w_rb)
- vy = r/4 · (-w_lf + w_rf + w_lb - w_rb)
- wz = r/4K · (-w_lf + w_rf - w_lb + w_rb)

以 `nav_msgs/Odometry` 发布到 `/odom`，`frame_id = "odom"`、
  `child_frame_id = "base_link"`，`pose` 填 odom 系位姿、`twist` 填 base_link 系速度

用 tf::TransformBroadcaster（tf1）广播 odom → base_link 坐标变换

### 测试

`src/cmd_vel_demo_node.cpp` 是 `/cmd_vel` 话题的发布者，用于发布底盘运动消息
（`geometry_msgs/Twist` 下的 x、y 方向线速度和绕 z 轴的角速度），测试底盘运动。
它以 10 Hz 依次发送前进、左右平移、正反转自转六种运动，每种 3 秒。

## 依赖

- ROS Noetic（Ubuntu 20.04）
- `control_toolbox`、`controller_interface`、`hardware_interface`、`pluginlib`
- `rm_description_for_task` —— 机器人描述与 `hero.launch`
- `rm_gazebo` —— 仿真侧 RobotHW（`librm_robot_hw_sim.so`）

## 构建
```bash
cd ~/catkin_ws/src
git clone https://github.com/jerryfandeng/hero_chassis_controller.git
source /opt/ros/noetic/setup.bash
cd .. && catkin build hero_chassis_controller
```
