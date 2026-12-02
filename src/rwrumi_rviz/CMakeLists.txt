cmake_minimum_required(VERSION 3.8)
project(rwrumi_rviz)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(pluginlib REQUIRED)
find_package(std_srvs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

set(CMAKE_AUTOMOC ON)
add_library(${PROJECT_NAME} SHARED
  src/control_panel.cpp
  include/rwrumi_rviz/control_panel.hpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME} rclcpp rviz_common pluginlib std_srvs diagnostic_msgs)
target_link_libraries(${PROJECT_NAME} Qt5::Widgets)
if(APPLE)
  # Drop libraries nothing uses from the load list. Without it, the message packages' Python
  # libraries (rosidl_generator_py) are linked in and dlopen fails inside RViz (no Python symbols);
  # conda's own builds (e.g. rviz_default_plugins) use the same flag.
  target_link_options(${PROJECT_NAME} PRIVATE "LINKER:-dead_strip_dylibs")
endif()

pluginlib_export_plugin_description_file(rviz_common plugins_description.xml)

install(TARGETS ${PROJECT_NAME} ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_package()
