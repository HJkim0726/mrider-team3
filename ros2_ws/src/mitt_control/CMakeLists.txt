cmake_minimum_required(VERSION 3.8)
project(mitt_control)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

# The node imports its core module from its own directory.
install(PROGRAMS
  scripts/marker_steering.py
  DESTINATION lib/${PROJECT_NAME}
)
install(FILES
  scripts/marker_steering_core.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_marker_steering_core test/test_marker_steering_core.py)
endif()

ament_package()
