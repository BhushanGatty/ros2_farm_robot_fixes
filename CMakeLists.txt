cmake_minimum_required(VERSION 3.8)
project(my_robot_bringup)

find_package(ament_cmake REQUIRED)

# Install launch files
install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# Install config files (controller YAML, bridge YAML)
install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

# Install world SDF files (strawberry_farm.sdf lives here)
install(
  DIRECTORY worlds/
  DESTINATION share/${PROJECT_NAME}/worlds
)

# Install Python demo scripts so they are on the ROS 2 PATH.
# After colcon build, run with:  ros2 run my_robot_bringup farm_demo
install(
  PROGRAMS scripts/farm_demo.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME farm_demo          # drop the .py extension for ros2 run
)

ament_package()
