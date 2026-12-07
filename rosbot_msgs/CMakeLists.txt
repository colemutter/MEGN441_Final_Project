cmake_minimum_required(VERSION 3.8)
project(rosbot_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ArmPosition.msg"
  "srv/ArmPosition.srv"
  "msg/ObjectPosition.msg"
  "msg/BlockDetection.msg"
  "srv/BlockPosition.srv"
  "action/Pickup.action"
  "srv/IK.srv"
  "srv/FK.srv"
  "srv/ArmPose.srv"
  "action/MoveArm.action"
  "action/Gripper.action"
  "action/LookForBlocks.action"
  "action/Motion.action"
  DEPENDENCIES std_msgs
  DEPENDENCIES geometry_msgs
  # TODO
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
