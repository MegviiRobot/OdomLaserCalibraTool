cmake_minimum_required(VERSION 3.5)
project(laser_odom_calibration)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Eigen3 REQUIRED)

set(CSM_SRC
  src/csm/laser_data.cpp
  src/csm/math_utils.cpp
  src/csm/math_utils_gsl.cpp
  src/csm/utils.cpp
  src/csm/logging.cpp
  src/csm/sm_options.cpp
  src/csm/orientation.cpp
  src/csm/clustering.cpp
)

set(EGSL_SRC
  src/egsl/egsl.cpp
  src/egsl/egsl_conversions.cpp
  src/egsl/egsl_misc.cpp
  src/egsl/egsl_ops.cpp
)

set(GPC_SRC
  src/gpc/gpc.cpp
  src/gpc/gpc_utils.cpp
)

set(ICP_SRC
  src/icp/icp.cpp
  src/icp/icp_corr_dumb.cpp
  src/icp/icp_corr_tricks.cpp
  src/icp/icp_covariance.cpp
  src/icp/icp_debug.cpp
  src/icp/icp_loop.cpp
  src/icp/icp_outliers.cpp
)

set(OPTIONS_SRC
  src/options/options.cpp
  src/options/options_interface.cpp
)

add_library(csm_eigen
  ${CSM_SRC}
  ${EGSL_SRC}
  ${GPC_SRC}
  ${ICP_SRC}
  ${OPTIONS_SRC}
)
target_include_directories(csm_eigen PUBLIC include ${EIGEN3_INCLUDE_DIRS})

if("$ENV{ROS_VERSION}" STREQUAL "1")
  find_package(catkin REQUIRED COMPONENTS
    roscpp
    sensor_msgs
    nav_msgs
    geometry_msgs
    rosbag
  )

  catkin_package(
    INCLUDE_DIRS include
    LIBRARIES csm_eigen
    CATKIN_DEPENDS roscpp sensor_msgs nav_msgs geometry_msgs rosbag
    DEPENDS EIGEN3
  )

  add_executable(io_test
    src/io_test.cpp
    src/io.cpp
    src/utils.cpp
    src/scan_match.cpp
    src/synchronizer.cpp
    src/solver.cpp
  )
  target_include_directories(io_test PRIVATE ${catkin_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS})
  target_link_libraries(io_test csm_eigen ${catkin_LIBRARIES})

  install(TARGETS csm_eigen io_test
    ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  )
  install(DIRECTORY include/
    DESTINATION ${CATKIN_GLOBAL_INCLUDE_DESTINATION}
  )
  install(DIRECTORY launch/
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
  )
elseif("$ENV{ROS_VERSION}" STREQUAL "2")
  find_package(ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(rosbag2_cpp REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)

  add_executable(io_test
    src/io_test.cpp
    src/io.cpp
    src/utils.cpp
    src/scan_match.cpp
    src/synchronizer.cpp
    src/solver.cpp
  )
  target_compile_definitions(io_test PRIVATE LASER_ODOM_CALIBRATION_ROS2)
  target_include_directories(io_test PRIVATE ${EIGEN3_INCLUDE_DIRS})
  target_link_libraries(io_test csm_eigen)
  ament_target_dependencies(io_test
    rclcpp
    rosbag2_cpp
    sensor_msgs
    nav_msgs
    geometry_msgs
  )

  install(TARGETS csm_eigen io_test
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
  install(DIRECTORY include/
    DESTINATION include
  )
  install(DIRECTORY launch/
    DESTINATION share/${PROJECT_NAME}/launch
  )

  ament_export_include_directories(include)
  ament_export_libraries(csm_eigen)
  ament_export_dependencies(Eigen3 rclcpp rosbag2_cpp sensor_msgs nav_msgs geometry_msgs)
  ament_package()
else()
  message(FATAL_ERROR "ROS_VERSION must be set to 1 or 2 in a sourced ROS environment.")
endif()
