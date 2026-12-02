cmake_minimum_required(VERSION 3.10)
project(mosh_b_hardware)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

# 1.
add_library(mbp_protocol STATIC src/mbp_protocol.cpp)
set_target_properties(mbp_protocol PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(mbp_protocol PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# 2.
add_library(serial_port STATIC src/serial_port.cpp)
set_target_properties(serial_port PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(serial_port PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# 3.
add_library(mosh_b_hardware SHARED src/mosh_b_system.cpp)
target_link_libraries(mosh_b_hardware PUBLIC
  mbp_protocol serial_port
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle)
pluginlib_export_plugin_description_file(hardware_interface mosh_b_hardware.xml)
option(MOSH_B_FORCE_CLASSIC_API "Use export_*_interfaces() instead of interface handles" OFF)
if(MOSH_B_FORCE_CLASSIC_API)
  target_compile_definitions(mosh_b_hardware PRIVATE MOSH_B_HANDLE_API=0)
endif()

# 4. mbp_cli: open the port, handshake, print 20 state lines.
add_executable(mbp_cli tools/mbp_cli.cpp)
target_link_libraries(mbp_cli mbp_protocol serial_port)

install(TARGETS mosh_b_hardware mbp_protocol serial_port
  EXPORT export_mosh_b_hardware
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS mbp_cli RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(nlohmann_json REQUIRED)
  ament_add_gtest(test_mbp_protocol test/test_mbp_protocol.cpp)
  target_link_libraries(test_mbp_protocol mbp_protocol nlohmann_json::nlohmann_json)
  target_compile_definitions(test_mbp_protocol PRIVATE
    MBP_TEST_VECTORS="${CMAKE_CURRENT_SOURCE_DIR}/test/mbp_test_vectors.json")
endif()

ament_export_targets(export_mosh_b_hardware HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)
ament_package()
