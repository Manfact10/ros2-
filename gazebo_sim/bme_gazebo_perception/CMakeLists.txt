cmake_minimum_required(VERSION 3.8)
project(bme_gazebo_perception)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# Install data directories (URDF, launch, worlds, meshes, rviz)
install(DIRECTORY
  launch
  worlds
  rviz
  urdf
  meshes
  DESTINATION share/${PROJECT_NAME}
)

# Install Python OpenCV node as an executable
install(PROGRAMS
  scripts/chase_the_ball.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME chase_the_ball
)

ament_package()
