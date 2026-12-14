cmake_minimum_required(VERSION 3.8)
project(mitt_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(mitt_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

add_library(mitt_hardware SHARED
  src/bridge.cpp
  src/mitt_system.cpp
)
target_compile_features(mitt_hardware PUBLIC cxx_std_17)
target_include_directories(mitt_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(mitt_hardware PUBLIC
  hardware_interface
  mitt_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

pluginlib_export_plugin_description_file(hardware_interface mitt_hardware.xml)

install(TARGETS mitt_hardware
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(functional_mitt_hardware_bridge
    test/test_bridge.cpp
    src/bridge.cpp
  )
  target_compile_features(functional_mitt_hardware_bridge PRIVATE cxx_std_17)
  target_include_directories(functional_mitt_hardware_bridge PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  hardware_interface
  mitt_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

ament_package()
