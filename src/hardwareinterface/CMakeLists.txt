cmake_minimum_required(VERSION 3.8)
project(hardwareinterface)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(vehiclecontrol REQUIRED)
find_package(wheelspeed REQUIRED)

add_executable(dbw_interface_node scripts/dbw_interface_node.cpp)
ament_target_dependencies(dbw_interface_node rclcpp vehiclecontrol wheelspeed)

install(
  TARGETS
    dbw_interface_node # Add your executable name here
  DESTINATION lib/${PROJECT_NAME}
)


# Install Python scripts
install(PROGRAMS
  scripts/radar_node.py
  scripts/throttlecan.py
  scripts/steering.py

  #scripts/velocity_publisher_node.py
  #scripts/imu_publisher.py
  

  scripts/dbw_interface_node.cpp
  DESTINATION lib/${PROJECT_NAME}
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
