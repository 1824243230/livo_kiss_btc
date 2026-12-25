add_library(utils src/common/utils.cpp)
add_library(saif src/frontend/saif.cpp src/frontend/corridor_geometry.cpp src/frontend/corridor_structure.cpp src/frontend/corridor_intensity.cpp src/frontend/recovery_window.cpp src/frontend/recovery_geometry.cpp)
add_library(lio src/frontend/voxel_map.cpp src/frontend/sparse_plane_match.cpp)
add_library(vio src/frontend/vio.cpp src/frontend/frame.cpp src/frontend/visual_point.cpp)
add_library(pre src/frontend/preprocess.cpp)
add_library(imu_proc src/frontend/IMU_Processing.cpp)
add_library(sa_vio src/frontend/sa_vio.cpp src/frontend/recovery_visual.cpp)

add_library(localization
  src/localization/map_evidence.cpp
  src/localization/hypothesis_manager.cpp
  src/localization/localization_map.cpp
  src/localization/localization_manager.cpp
  src/localization/kiss_relocalizer.cpp
  src/localization/gravity_search.cpp
  src/localization/btc_place_index.cpp)
target_link_libraries(localization PUBLIC Eigen3::Eigen ${PCL_LIBRARIES} Threads::Threads opencv_core
  PRIVATE btc_core OpenSSL::Crypto opencv_features2d opencv_calib3d opencv_imgproc OpenMP::OpenMP_CXX kiss_matcher::kiss_matcher_core small_gicp::small_gicp yaml-cpp TBB::tbb)
set_target_properties(localization PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)

add_library(loop_geometry
  src/loop/loop_geometry.cpp
  src/loop/loop_registration.cpp
  src/loop/loop_weight.cpp
  src/loop/inertial_refinement.cpp)
target_link_libraries(loop_geometry PUBLIC Eigen3::Eigen Ceres::ceres ${PCL_LIBRARIES})
add_library(loop_closure
  src/loop/loop_closure.cpp
  src/loop/loop_map_export.cpp)
target_link_libraries(loop_closure PUBLIC loop_geometry btc_core ${catkin_LIBRARIES} Threads::Threads PRIVATE localization)

add_library(laser_mapping
  src/mapper/corridor_mapping.cpp
  src/mapper/LIVMapperRecovery.cpp
  src/mapper/LIVMapperCorridor.cpp
  src/mapper/LIVMapper.cpp
  src/mapper/LIVMapperLocalization.cpp
  src/mapper/LIVMapperLoop.cpp)
target_link_libraries(saif PUBLIC Eigen3::Eigen)
foreach(target lio vio pre imu_proc sa_vio laser_mapping)
  target_link_libraries(${target} PUBLIC ${roscpp_LIBRARIES} ${rosbag_LIBRARIES}
    ${tf2_ros_LIBRARIES} ${cv_bridge_LIBRARIES} ${image_transport_LIBRARIES}
    ${vikit_common_LIBRARIES} ${PCL_LIBRARIES}
    ${OpenCV_LIBRARIES} Eigen3::Eigen Sophus::Sophus OpenMP::OpenMP_CXX Threads::Threads)
  add_dependencies(${target} ${catkin_EXPORTED_TARGETS} ${${PROJECT_NAME}_EXPORTED_TARGETS})
endforeach()
target_link_libraries(lio PUBLIC utils saif)
target_link_libraries(vio PUBLIC lio)
target_link_libraries(pre PUBLIC utils)
target_link_libraries(imu_proc PUBLIC utils)
target_link_libraries(sa_vio PUBLIC saif)
target_link_libraries(laser_mapping PUBLIC vio lio sa_vio pre imu_proc localization loop_closure ${Boost_LIBRARIES})
target_link_libraries(laser_mapping PRIVATE OpenSSL::Crypto)

add_library(offline_mapping_core
  src/offline/offline_mapping.cpp
  src/offline/offline_recording.cpp
  src/offline/offline_factors.cpp
  src/offline/offline_association.cpp
  src/offline/offline_export.cpp)
target_link_libraries(offline_mapping_core PUBLIC Eigen3::Eigen PRIVATE
  ${catkin_LIBRARIES} ${OpenCV_LIBRARIES} OpenSSL::Crypto yaml-cpp Ceres::ceres localization)
