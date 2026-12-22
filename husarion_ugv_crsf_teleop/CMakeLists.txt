cmake_minimum_required(VERSION 3.10.2)
project(husarion_ugv_crsf_teleop)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(PACKAGE_DEPENDENCIES
    geometry_msgs
    husarion_ugv_crsf_interfaces
    rcl_interfaces
    rclcpp
    rclcpp_components
    sensor_msgs
    std_msgs
    std_srvs)

find_package(ament_cmake REQUIRED)
foreach(DEPENDENCY IN ITEMS ${PACKAGE_DEPENDENCIES})
  find_package(${DEPENDENCY} REQUIRED)
endforeach()

include_directories(include)

# CRSF protocol and serial port, kept free of ROS dependencies
add_library(crsf STATIC src/crsf.cpp src/serial_port.cpp)
set_target_properties(crsf PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(crsf_teleop_component SHARED src/crsf_teleop_node.cpp)
target_link_libraries(crsf_teleop_component crsf)
ament_target_dependencies(crsf_teleop_component ${PACKAGE_DEPENDENCIES})

rclcpp_components_register_nodes(crsf_teleop_component
                                 "husarion_ugv_crsf_teleop::CrsfTeleopNode")

add_executable(crsf_teleop_node src/main.cpp)
target_link_libraries(crsf_teleop_node crsf_teleop_component)
ament_target_dependencies(crsf_teleop_node rclcpp)

install(
  TARGETS crsf_teleop_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS crsf_teleop_node DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(${PROJECT_NAME}_test_crsf test/test_crsf.cpp)
  target_link_libraries(${PROJECT_NAME}_test_crsf crsf)

  ament_add_gtest(${PROJECT_NAME}_test_crsf_teleop_node
                  test/test_crsf_teleop_node.cpp)
  target_link_libraries(${PROJECT_NAME}_test_crsf_teleop_node
                        crsf_teleop_component)
endif()

ament_package()
