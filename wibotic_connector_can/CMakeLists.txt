cmake_minimum_required(VERSION 3.20)
project(wibotic_connector_can)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_srvs REQUIRED)
find_package(wibotic_msgs REQUIRED)

generate_parameter_library(wibotic_connector_can_parameters
                           src/wibotic_connector_can_parameters.yaml)

add_library(uavcan_codec STATIC src/uavcan_codec.cpp)
target_include_directories(
  uavcan_codec PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                      $<INSTALL_INTERFACE:include>)
set_target_properties(uavcan_codec PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(wibotic_can_driver_node STATIC src/socket_can.cpp
                                           src/wibotic_can_driver_node.cpp)
target_link_libraries(
  wibotic_can_driver_node
  PUBLIC uavcan_codec wibotic_connector_can_parameters
         diagnostic_updater::diagnostic_updater rclcpp::rclcpp
         ${std_srvs_TARGETS} ${wibotic_msgs_TARGETS})

add_executable(wibotic_connector_can src/main.cpp)
target_link_libraries(wibotic_connector_can wibotic_can_driver_node)

install(TARGETS wibotic_connector_can DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  set(TEST_ENV ROS_DOMAIN_ID=89 ROS_LOCALHOST_ONLY=1)

  ament_add_gtest(${PROJECT_NAME}_test_uavcan_codec test/test_uavcan_codec.cpp)
  target_link_libraries(${PROJECT_NAME}_test_uavcan_codec uavcan_codec)

  ament_add_gtest(
    ${PROJECT_NAME}_test_wibotic_can_driver_node
    test/test_wibotic_can_driver_node.cpp ENV ${TEST_ENV} TIMEOUT 120)
  target_link_libraries(${PROJECT_NAME}_test_wibotic_can_driver_node
                        wibotic_can_driver_node)
endif()

ament_package()
