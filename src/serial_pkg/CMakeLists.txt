cmake_minimum_required(VERSION 3.8)
project(serial_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(msg_interfaces REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

add_executable(serial_raw_node src/SerialSub.cpp)
ament_target_dependencies(serial_raw_node 
  rclcpp 
  std_msgs
  msg_interfaces
)
add_executable(serial_Rlc_node src/loadcell.cpp)
ament_target_dependencies(serial_Rlc_node 
  rclcpp 
  std_msgs
  msg_interfaces
)
add_executable(serial_driver_node src/Driver.cpp)
ament_target_dependencies(serial_driver_node 
  rclcpp 
  std_msgs
  msg_interfaces
)

install(TARGETS 
        serial_raw_node
        serial_Rlc_node 
        serial_driver_node
        DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
        launch
        DESTINATION share/${PROJECT_NAME}/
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
