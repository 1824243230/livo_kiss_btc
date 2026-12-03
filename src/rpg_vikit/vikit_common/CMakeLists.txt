cmake_minimum_required(VERSION 3.10)
project(vikit_common)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(catkin REQUIRED COMPONENTS roscpp)
find_package(OpenCV 4 REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Sophus 1.22.10 REQUIRED CONFIG)
get_target_property(Eigen3_INCLUDE_DIRS Eigen3::Eigen INTERFACE_INCLUDE_DIRECTORIES)
get_target_property(Sophus_INCLUDE_DIRS Sophus::Sophus INTERFACE_INCLUDE_DIRECTORIES)
catkin_package(INCLUDE_DIRS include LIBRARIES vikit_common CATKIN_DEPENDS roscpp DEPENDS OpenCV Eigen3 Sophus)
add_library(vikit_common SHARED
  src/atan_camera.cpp src/omni_camera.cpp src/math_utils.cpp src/vision.cpp
  src/performance_monitor.cpp src/robust_cost.cpp src/user_input_thread.cpp
  src/pinhole_camera.cpp src/equidistant_camera.cpp src/polynomial_camera.cpp
  src/homography.cpp src/img_align.cpp)
target_include_directories(vikit_common PUBLIC include ${catkin_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(vikit_common PUBLIC ${OpenCV_LIBRARIES} ${catkin_LIBRARIES} Eigen3::Eigen Sophus::Sophus)
install(TARGETS vikit_common LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})
install(DIRECTORY include/ DESTINATION ${CATKIN_GLOBAL_INCLUDE_DESTINATION})
