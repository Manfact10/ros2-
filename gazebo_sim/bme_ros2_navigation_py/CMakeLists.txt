cmake_minimum_required(VERSION 3.8)
project(bme_ros2_navigation_py)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

# 安装 Python 脚本到 lib 目录，使每个脚本可通过 ros2 run 调用
install(PROGRAMS
  scripts/follow_waypoints.py
  scripts/send_initialpose.py
  scripts/slam_toolbox_load_map.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
