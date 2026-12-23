cmake_minimum_required(VERSION 3.16)
project(yh_livo LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(catkin REQUIRED COMPONENTS
  roscpp rosbag sensor_msgs geometry_msgs nav_msgs visualization_msgs std_msgs
  tf2_ros tf2_geometry_msgs pcl_ros pcl_conversions cv_bridge image_transport
  livox_ros_driver2 vikit_common btc_desc std_srvs message_generation)
add_message_files(FILES LocalizationStatus.msg LocalizationProgress.msg)
generate_messages(DEPENDENCIES std_msgs)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(PCL 1.10 REQUIRED COMPONENTS common io filters kdtree)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../kiss_matcher/kiss_matcher/CMakeLists.txt")
  # The vendored sources include the descriptor and candidate-search fixes.
  # Track them in the same build graph as the node and its regression tests.
  find_package(TBB REQUIRED CONFIG)
  set(USE_SYSTEM_TBB ON)
  set(KISS_MATCHER_OFFLINE ON)
  add_subdirectory(../kiss_matcher/kiss_matcher kiss_matcher EXCLUDE_FROM_ALL)
  set_target_properties(kiss_matcher_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
else()
  find_package(kiss_matcher REQUIRED CONFIG)
endif()
find_package(small_gicp REQUIRED CONFIG)
find_package(yaml-cpp REQUIRED)
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc imgcodecs calib3d highgui ccalib video features2d)
find_package(Sophus 1.22.10 REQUIRED CONFIG)
find_package(Ceres 2.1.0 EXACT REQUIRED)
get_target_property(Eigen3_INCLUDE_DIRS Eigen3::Eigen INTERFACE_INCLUDE_DIRECTORIES)
get_target_property(Sophus_INCLUDE_DIRS Sophus::Sophus INTERFACE_INCLUDE_DIRECTORIES)
find_package(OpenMP REQUIRED)
find_package(Threads REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(Boost REQUIRED COMPONENTS thread)
find_package(velodyne_pointcloud QUIET)
find_package(mimalloc QUIET)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES vio lio pre imu_proc laser_mapping utils saif sa_vio localization
  CATKIN_DEPENDS roscpp rosbag sensor_msgs geometry_msgs nav_msgs visualization_msgs
    std_msgs tf2_ros tf2_geometry_msgs pcl_ros pcl_conversions cv_bridge
    image_transport livox_ros_driver2 vikit_common btc_desc std_srvs message_runtime
  DEPENDS Eigen3 PCL OpenCV Sophus)

include_directories(include ${catkin_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})
add_definitions(${PCL_DEFINITIONS})
add_compile_definitions(ROOT_DIR="${CMAKE_CURRENT_SOURCE_DIR}/")
# Keep the Eigen/PCL alignment ABI used by Ubuntu binary packages (no -march=native).
include(ProcessorCount)
ProcessorCount(YH_LIVO_CPU_COUNT)
if(YH_LIVO_CPU_COUNT GREATER 4)
  set(YH_LIVO_CPU_COUNT 4)
endif()
if(YH_LIVO_CPU_COUNT GREATER 1)
  add_compile_definitions(MP_EN MP_PROC_NUM=${YH_LIVO_CPU_COUNT})
else()
  add_compile_definitions(MP_PROC_NUM=1)
endif()

include(cmake/Libraries.cmake)
include(cmake/Executables.cmake)
if(CATKIN_ENABLE_TESTING)
  include(cmake/Tests.cmake)
endif()

install(TARGETS
  fastlivo_mapping rectify_mei_bag offline_mapping build_map_index
  ncd_loop_graph ncd_btc_replay ncd_graph_study ncd_motion_match
  utils saif lio vio pre imu_proc sa_vio laser_mapping localization
  loop_geometry loop_closure offline_mapping_core
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY include/ DESTINATION ${CATKIN_GLOBAL_INCLUDE_DESTINATION})
install(DIRECTORY config launch rviz_cfg DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(PROGRAMS tools/offline/refine_gyro_heading.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(FILES tools/offline/imu_velocity.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
