cmake_minimum_required(VERSION 3.16)
project(asv_fsm LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(BUILD_TESTING "Build unit tests" ON)
option(BUILD_ROS2_NODE "Build ROS 2 Jazzy node wrapper when ament_cmake/rclcpp are available" ON)

# 1. Pure C++17 Core FSM Library (Zero ROS dependency — compiles on Windows, Linux, Jetson)
add_library(asv_fsm_core STATIC
  src/mission_fsm.cpp
  src/buoy_gate_fsm.cpp
  src/sub_mission_fsm.cpp
  src/command_mux.cpp
  src/asv_fsm_coordinator.cpp
)

target_include_directories(asv_fsm_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

if(MSVC)
  target_compile_options(asv_fsm_core PRIVATE /W4 /WX)
else()
  target_compile_options(asv_fsm_core PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

# 2. Unit Tests (Standalone CTest)
if(BUILD_TESTING)
  enable_testing()
  add_executable(test_asv_fsm tests/test_asv_fsm.cpp)
  target_link_libraries(test_asv_fsm PRIVATE asv_fsm_core)
  if(MSVC)
    target_compile_options(test_asv_fsm PRIVATE /W4 /WX)
  else()
    target_compile_options(test_asv_fsm PRIVATE -Wall -Wextra -Wpedantic -Werror)
  endif()
  add_test(NAME asv_fsm_unit_tests COMMAND test_asv_fsm)
endif()

# 3. Optional ROS 2 Jazzy Node Wrapper (automatically enabled under colcon build on Jetson/Docker)
if(BUILD_ROS2_NODE)
  find_package(ament_cmake QUIET)
  find_package(rclcpp QUIET)
  if(ament_cmake_FOUND AND rclcpp_FOUND)
    find_package(std_msgs REQUIRED)
    find_package(std_srvs REQUIRED)
    find_package(geometry_msgs REQUIRED)
    find_package(sensor_msgs REQUIRED)
    find_package(mavros_msgs QUIET)

    add_executable(asv_fsm_node ros2/asv_fsm_node.cpp)
    target_link_libraries(asv_fsm_node asv_fsm_core)
    if(mavros_msgs_FOUND)
      target_compile_definitions(asv_fsm_node PRIVATE HAVE_MAVROS_MSGS)
      ament_target_dependencies(asv_fsm_node
        rclcpp std_msgs std_srvs geometry_msgs sensor_msgs mavros_msgs)
    else()
      ament_target_dependencies(asv_fsm_node
        rclcpp std_msgs std_srvs geometry_msgs sensor_msgs)
    endif()

    install(TARGETS asv_fsm_core asv_fsm_node
      ARCHIVE DESTINATION lib
      LIBRARY DESTINATION lib
      RUNTIME DESTINATION lib/${PROJECT_NAME})
    install(DIRECTORY include/ DESTINATION include)
    install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
    ament_package()
  else()
    message(STATUS "ament_cmake/rclcpp not found — building standalone C++17 asv_fsm_core & unit tests.")
  endif()
endif()
