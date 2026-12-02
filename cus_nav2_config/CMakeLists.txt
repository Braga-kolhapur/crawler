cmake_minimum_required(VERSION 3.8)
project(cus_nav2_config)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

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

install(
  DIRECTORY launch maps params paths
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/ros2_plan_publisher
    scripts/coverage_path_follower
    scripts/cus_pose_compute
    scripts/cus_pure_pursuit
    scripts/odom_pose_publisher
    scripts/odom_test
    scripts/roomba_motor_controller
    scripts/zone_sequencer
    scripts/amcl_recovery
    scripts/obstacle_rerouter
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
