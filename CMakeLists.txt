cmake_minimum_required(VERSION 3.8)
project(block_pusher)

find_package(ament_cmake REQUIRED)

# Install Python scripts
install(PROGRAMS
  scripts/push_planner.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install directories
install(DIRECTORY
  launch
  urdf
  worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
