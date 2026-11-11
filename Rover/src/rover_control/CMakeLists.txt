cmake_minimum_required(VERSION 3.16)
project(rover_control)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)

# Shared resources are grouped by purpose at the workspace root.
get_filename_component(ROVER_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(CONTROL_TEST_DIR "${ROVER_ROOT}/tests/rover_control")

add_executable(command_gateway cpp/command_gateway.cpp)
target_include_directories(command_gateway PRIVATE cpp)
target_compile_options(command_gateway PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(command_gateway rclcpp geometry_msgs rcl_interfaces)
install(TARGETS command_gateway DESTINATION lib/${PROJECT_NAME})
# The source folder is named python/, but ROS/Python imports it as rover_control.
ament_python_install_package(${PROJECT_NAME} PACKAGE_DIR python)
install(PROGRAMS "${ROVER_ROOT}/scripts/rover_control/command_source"
  "${ROVER_ROOT}/scripts/rover_control/cnc_console"
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY "${ROVER_ROOT}/launch/rover_control/"
  DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY "${ROVER_ROOT}/config/rover_control/"
  DESTINATION share/${PROJECT_NAME}/config)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_motion "${CONTROL_TEST_DIR}/test_motion.cpp")
  target_include_directories(test_motion PRIVATE cpp)
  # ament maps python/ to the import name rover_control in this build directory.
  set(CONTROL_PYTHON_PATH "${CMAKE_CURRENT_BINARY_DIR}/ament_cmake_python/${PROJECT_NAME}")
  ament_add_pytest_test(test_inputs "${CONTROL_TEST_DIR}/test_inputs.py"
    APPEND_ENV PYTHONPATH=${CONTROL_PYTHON_PATH})
  ament_add_pytest_test(test_ros "${CONTROL_TEST_DIR}/test_ros.py" TIMEOUT 150
    APPEND_ENV PYTHONPATH=${CONTROL_PYTHON_PATH}
    ENV GATEWAY_EXECUTABLE=$<TARGET_FILE:command_gateway>)
endif()
ament_package()
