# cpp 功能代码归档 / C++ Code Archive

> 只读速查副本，**事实源在 `gazebo_sim/` 与 `real_car/` 各 ROS2 包内**。修改请改包内源码，这里只做归档速查。

## `gazebo/`（仿真）

来自 `gazebo_sim/bme_gazebo_basics/src/`，小车运动示例（差速 / 麦克纳姆轮）：

- `draw_circle.cpp` / `draw_circle_mecanum.cpp` — 画圆
- `draw_square.cpp` / `draw_square_mecanum.cpp` — 画方
- `draw_triangle.cpp` / `draw_triangle_mecanum.cpp` — 画三角

## `real/`（实车）

- `car_base/` — 底盘驱动：发布 `/odom`、`/imu/data_raw`、`/joint_states`、`/PowerVoltage`，订阅 `/cmd_vel` 与机械臂/蜂鸣器状态
  - `src/car_base.cpp`、`src/Quaternion_Solution.cpp`（四元数解算）
- `car_nav2/src/send_goal.cpp` — nav2 目标点发送
- `car_slam/car_gmapping/` — 2D 激光建图（gmapping 封装）
