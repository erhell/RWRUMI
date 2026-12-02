cmake_minimum_required(VERSION 3.8)
project(rwrumi_interfaces)

# CMake 4's FindPython does not find the conda/RoboStack Python on its own, and the Python
# message generator needs it. Point it at the active environment's interpreter.
if(NOT DEFINED Python_EXECUTABLE AND DEFINED ENV{CONDA_PREFIX})
  set(Python_EXECUTABLE "$ENV{CONDA_PREFIX}/bin/python3")
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/GloveRaw.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
