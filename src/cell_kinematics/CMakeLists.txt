cmake_minimum_required(VERSION 3.8)
project(cell_kinematics)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Manipulability.msg"
  DEPENDENCIES std_msgs
)

# The maths deliberately depends on nothing but the standard library, so the
# same sources compile and the same tests run with no ROS installed at all.
add_library(ur_kinematics
  src/ur_kinematics.cpp
  src/metrics.cpp
)
target_include_directories(ur_kinematics PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(ur_kinematics PUBLIC cxx_std_17)

add_executable(manipulability_node src/manipulability_node.cpp)
target_link_libraries(manipulability_node ur_kinematics)
ament_target_dependencies(manipulability_node rclcpp sensor_msgs std_msgs)

# Link the node against the message types generated above, in this same package.
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(manipulability_node "${cpp_typesupport_target}")

install(TARGETS ur_kinematics
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS manipulability_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ur_kinematics test/test_ur_kinematics.cpp)
  target_link_libraries(test_ur_kinematics ur_kinematics)
endif()

ament_export_include_directories(include)
ament_export_libraries(ur_kinematics)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
