cmake_minimum_required(VERSION 3.16)
project(rover_navigation)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME} PACKAGE_DIR python)
get_filename_component(ROVER_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
install(DIRECTORY "${ROVER_ROOT}/config/navigation/"
  DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY "${ROVER_ROOT}/launch/navigation/"
  DESTINATION share/${PROJECT_NAME}/launch)
install(PROGRAMS python/authority_ros.py DESTINATION lib/${PROJECT_NAME} RENAME command_selector)
install(PROGRAMS python/autonomous_ros.py DESTINATION lib/${PROJECT_NAME} RENAME autonomous_selector)
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  set(NAVIGATION_PYTHON_PATH "${CMAKE_CURRENT_BINARY_DIR}/ament_cmake_python/${PROJECT_NAME}")
  foreach(name reference reference_ros route route_ros tracking authority authority_ros executive spin_clock)
    ament_add_pytest_test(test_${name} "${ROVER_ROOT}/tests/navigation/test_${name}.py"
      APPEND_ENV PYTHONPATH=${NAVIGATION_PYTHON_PATH})
  endforeach()
  ament_add_pytest_test(test_tracking_ros "${ROVER_ROOT}/tests/navigation/test_tracking_ros.py"
    TIMEOUT 260 APPEND_ENV PYTHONPATH=${NAVIGATION_PYTHON_PATH})
  ament_add_pytest_test(test_authority_integration "${ROVER_ROOT}/tests/navigation/test_authority_integration.py"
    TIMEOUT 260 APPEND_ENV PYTHONPATH=${NAVIGATION_PYTHON_PATH})
  set_tests_properties(test_tracking_ros test_authority_integration PROPERTIES RESOURCE_LOCK navigation_domain_218)
endif()
ament_package()
