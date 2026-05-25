cmake_minimum_required(VERSION 3.8)
project(rv2_external_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ── dependencies ──────────────────────────────────────────────────────────────
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rv2_interfaces REQUIRED)
find_package(rv2_control_signal_transport REQUIRED)

# ── IDClient (pre-built shared library bundled in src/) ───────────────────────
set(IDCLIENT_DIR "${CMAKE_CURRENT_SOURCE_DIR}/src")

# ── external_controller (composable node) ─────────────────────────────────────
add_library(external_controller_component SHARED
  src/external_controller_node.cpp
)
target_include_directories(external_controller_component PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
)
target_link_libraries(external_controller_component
  ${IDCLIENT_DIR}/libIDClient.so
)
ament_target_dependencies(external_controller_component
  rclcpp
  rclcpp_components
  sensor_msgs
  std_msgs
  rv2_interfaces
  rv2_control_signal_transport
)
rclcpp_components_register_node(external_controller_component
  PLUGIN "ExternalControllerNode"
  EXECUTABLE external_controller
)
install(TARGETS external_controller_component external_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# Install the pre-built IDClient shared library so the executable can find it at runtime.
install(FILES src/libIDClient.so DESTINATION lib)

# ── launch & config ───────────────────────────────────────────────────────────
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
