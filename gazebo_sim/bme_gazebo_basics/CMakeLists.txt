cmake_minimum_required(VERSION 3.8)
project(bme_gazebo_basics)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

# C++ 可执行文件：draw_square_cpp
add_executable(draw_square_cpp src/draw_square.cpp)
ament_target_dependencies(draw_square_cpp
  rclcpp
  geometry_msgs
  nav_msgs
)

# C++ 可执行文件：draw_circle_cpp（以起点为圆心画圆，径向误差<=5%）
add_executable(draw_circle_cpp src/draw_circle.cpp)
ament_target_dependencies(draw_circle_cpp
  rclcpp
  geometry_msgs
  nav_msgs
)

# C++ 可执行文件：draw_square_mecanum_cpp（麦克纳姆轮前进+平移+后退+平移走正方形，无旋转）
add_executable(draw_square_mecanum_cpp src/draw_square_mecanum.cpp)
ament_target_dependencies(draw_square_mecanum_cpp
  rclcpp
  geometry_msgs
  nav_msgs
)

# C++ 可执行文件：draw_triangle_cpp（等腰三角形顶角120°，从顶点出发左转逆时针）
add_executable(draw_triangle_cpp src/draw_triangle.cpp)
ament_target_dependencies(draw_triangle_cpp
  rclcpp
  geometry_msgs
  nav_msgs
)

# C++ 可执行文件：draw_triangle_mecanum_cpp（等腰三角形，麦克纳姆轮无旋转版）
add_executable(draw_triangle_mecanum_cpp src/draw_triangle_mecanum.cpp)
ament_target_dependencies(draw_triangle_mecanum_cpp
  rclcpp
  geometry_msgs
  nav_msgs
)

# C++ 可执行文件：draw_circle_mecanum_cpp（以起点为圆心画圆，麦克纳姆轮无旋转版，径向误差<=5%）
add_executable(draw_circle_mecanum_cpp src/draw_circle_mecanum.cpp)
ament_target_dependencies(draw_circle_mecanum_cpp
  rclcpp
  geometry_msgs
  nav_msgs
)

install(DIRECTORY
  launch
  worlds
  rviz
  urdf
  meshes
  DESTINATION share/${PROJECT_NAME}
)

# 安装 Python 脚本
install(PROGRAMS
  scripts/draw_square.py
  DESTINATION lib/${PROJECT_NAME}
)

# 安装 C++ 可执行文件
install(TARGETS
  draw_square_cpp
  draw_circle_cpp
  draw_square_mecanum_cpp
  draw_triangle_cpp
  draw_triangle_mecanum_cpp
  draw_circle_mecanum_cpp
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()