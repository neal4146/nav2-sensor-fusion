cmake_minimum_required(VERSION 3.8)
project(fusion_bot_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch config worlds rviz
  DESTINATION share/${PROJECT_NAME}
)

# gps_denial_node.py is a plain script, not an ament_python package -
# installing straight to lib/<pkg>/ (rather than adding
# ament_cmake_python for one file) is enough for `ros2 run`/launch's
# Node(executable=...) to find it by name.
install(PROGRAMS
  scripts/gps_denial_node.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
