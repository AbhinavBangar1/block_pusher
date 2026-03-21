cmake_minimum_required(VERSION 3.8)
project(block_pusher)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Install Python package (makes it importable)
ament_python_install_package(${PROJECT_NAME})

# Install Python scripts to lib/ (creates the libexec entry)
install(PROGRAMS
  block_pusher/push_planner.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME push_planner
)

# Install launch, worlds, urdf directories
install(DIRECTORY
  launch
  worlds
  urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
