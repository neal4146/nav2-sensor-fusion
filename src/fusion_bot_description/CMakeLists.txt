cmake_minimum_required(VERSION 3.8)
project(fusion_bot_description)

find_package(ament_cmake REQUIRED)

# ROS2 idiom: packages are found at runtime through the "ament index" and the
# install/ tree, NOT the source tree. Anything a launch file needs to open must
# be explicitly installed into share/<package_name>/. Forgetting this is the
# single most common "package not found / file not found" error for newcomers --
# the file exists in src/ but was never copied to install/.
install(
  DIRECTORY urdf meshes rviz launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
