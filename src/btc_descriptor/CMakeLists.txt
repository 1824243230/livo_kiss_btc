cmake_minimum_required(VERSION 3.16)
project(btc_desc LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(catkin REQUIRED COMPONENTS roscpp sensor_msgs geometry_msgs
  visualization_msgs pcl_conversions pcl_ros cv_bridge)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(PCL 1.10 REQUIRED COMPONENTS common io filters kdtree)
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc imgcodecs highgui)
find_package(Ceres 2.1.0 EXACT REQUIRED)
get_target_property(Eigen3_INCLUDE_DIRS Eigen3::Eigen INTERFACE_INCLUDE_DIRECTORIES)
set(Ceres_LIBRARIES Ceres::ceres)
catkin_package(INCLUDE_DIRS include LIBRARIES btc_core
  CATKIN_DEPENDS roscpp sensor_msgs geometry_msgs visualization_msgs pcl_conversions cv_bridge
  DEPENDS Eigen3 PCL OpenCV Ceres)
add_library(btc_core src/btc.cpp)
target_include_directories(btc_core PUBLIC include ${catkin_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(btc_core PUBLIC Eigen3::Eigen Ceres::ceres ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${OpenCV_LIBRARIES})
add_library(btc_example_utils src/utils.cpp)
target_include_directories(btc_example_utils PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} include ${catkin_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})
target_link_libraries(btc_example_utils PUBLIC btc_core)
add_executable(btc_place_recognition example/place_recognition.cpp)
target_include_directories(btc_place_recognition PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(btc_place_recognition PRIVATE btc_core btc_example_utils)
install(TARGETS btc_core btc_example_utils btc_place_recognition
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY include/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(DIRECTORY config launch rviz_cfg DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
