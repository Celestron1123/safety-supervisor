cmake_minimum_required(VERSION 3.8)
project(safety_supervisor)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_library(safety_logic src/safety_logic.cpp)
target_compile_features(safety_logic PUBLIC cxx_std_17)
target_include_directories(safety_logic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(safety_logic geometry_msgs sensor_msgs)

add_executable(safety_supervisor_node
  src/main.cpp
  src/safety_supervisor.cpp)
target_compile_features(safety_supervisor_node PUBLIC cxx_std_17)
target_include_directories(safety_supervisor_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(safety_supervisor_node safety_logic)
ament_target_dependencies(safety_supervisor_node
  geometry_msgs
  rcl_interfaces
  rclcpp
  sensor_msgs
  std_msgs
  std_srvs)

install(TARGETS safety_logic safety_supervisor_node
  EXPORT export_safety_supervisor
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_safety_logic test/test_safety_logic.cpp)
  target_link_libraries(test_safety_logic safety_logic)
  ament_target_dependencies(test_safety_logic geometry_msgs sensor_msgs)
endif()

ament_export_targets(export_safety_supervisor HAS_LIBRARY_TARGET)
ament_export_dependencies(geometry_msgs sensor_msgs)
ament_package()
