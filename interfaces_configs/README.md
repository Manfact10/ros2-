# 接口与配置归档 / Interfaces & Configs

> 只读归档副本，**事实源在 `real_car/` 各 ROS2 包内**。修改请改包内文件，这里只做速查。

## 消息接口（`messages/`）

来自 `car_msg` 与 `car_base` 包：

| 文件 | 类型 | 说明 |
| --- | --- | --- |
| `Beep.msg` | msg | 蜂鸣器控制 |
| `Data.msg` | msg | 通用数据 |
| `PoseWithRollAndColor.msg` | msg | 位姿（含翻滚角）+ 颜色 |
| `PoseWithRollAndColorArray.msg` | msg | 位姿数组 |
| `Supersonic.msg` | msg | 超声波 |
| `Position.msg` | msg | 位置（car_base） |
| `GetCurrentPose.srv` | srv | 查询当前位姿 |
| `GetJoints.srv` | srv | 查询关节状态 |
| `MoveArm.srv` | srv | 机械臂运动 |
| `SetSteer.srv` | srv | 设置转向 |

## 底盘接口（`car_base`，来自源码）

| 方向 | 话题 | 类型 |
| --- | --- | --- |
| 发布 | `/odom` | `nav_msgs/Odometry` |
| 发布 | `/imu/data_raw` | `sensor_msgs/Imu` |
| 发布 | `/joint_states` | `sensor_msgs/JointState` |
| 发布 | `/PowerVoltage` | `std_msgs/Float32` |
| 订阅 | `/cmd_vel` | `geometry_msgs/Twist` |

## 导航配置（`nav2/`）

来自 `real_car/car_nav2`：

- `launch/`：bringup、navigation、localization、save_map 等 launch 文件
- `param/`：`car_Akm.yaml`（阿克曼）、`car_dwb.yaml` / `car_teb.yaml`（DWB / TEB 局部规划器）
- `map/`：建图结果 `car.pgm` + `car.yaml`

## URDF 模型（`urdf/`）

来自 `real_car/car_urdf`：

- `yeahbot_c2.urdf` / `yeahbot_c21_pi.urdf` / `yeahbot_c30_pi.urdf`
- mesh 文件较大，未复制到归档，仍在 `real_car/car_urdf/meshes/`
