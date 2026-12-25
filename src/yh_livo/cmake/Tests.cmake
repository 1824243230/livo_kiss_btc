set(LOCALIZATION_FIXTURES ${CMAKE_CURRENT_BINARY_DIR}/localization_fixtures)
add_custom_target(localization_test_fixtures
  COMMAND ${PYTHON_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/generate_localization_fixtures.py
    --output ${LOCALIZATION_FIXTURES} --verify-existing)

# C++ tests and isolated ROS integration tests.
if(TARGET decode_velodyne_bag AND EXISTS "${velodyne_pointcloud_DIR}/../params/VLP16db.yaml")
  add_test(NAME velodyne_range_test COMMAND ${PYTHON_EXECUTABLE} -B
    ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_velodyne_range.py
    $<TARGET_FILE:decode_velodyne_bag> ${velodyne_pointcloud_DIR}/../params/VLP16db.yaml)
  set_tests_properties(velodyne_range_test PROPERTIES LABELS "frontend" TIMEOUT 30)
endif()
add_executable(scan_closest_test tests/scan_closest_test.cpp)
target_link_libraries(scan_closest_test PRIVATE ${PCL_LIBRARIES})
add_test(NAME scan_closest_test COMMAND scan_closest_test)
set_tests_properties(scan_closest_test PROPERTIES LABELS "frontend")

foreach(test_name IN ITEMS adaptive_lidar_batches_test sparse_plane_match_test patch_information_test plane_spread_test surface_information_test plane_patch_warp_test gyro_heading_test inertial_offset_test corridor_pose_test)
  add_executable(${test_name} tests/${test_name}.cpp)
  target_link_libraries(${test_name} PRIVATE Eigen3::Eigen)
  add_test(NAME ${test_name} COMMAND ${test_name})
  set_tests_properties(${test_name} PROPERTIES LABELS "frontend")
endforeach()
target_sources(plane_patch_warp_test PRIVATE tests/recovery_visual_test.cpp)
target_link_libraries(plane_patch_warp_test PRIVATE sa_vio)
target_link_libraries(sparse_plane_match_test PRIVATE lio)
add_test(NAME batch_frontend_scoring_test COMMAND ${PYTHON_EXECUTABLE} -B
  ${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/test_benchmark_batch_frontend.py)
set_tests_properties(batch_frontend_scoring_test PROPERTIES LABELS "frontend")
add_test(NAME hawkins_scoring_test COMMAND ${PYTHON_EXECUTABLE} -B
  ${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/test_evaluate_hawkins.py)
set_tests_properties(hawkins_scoring_test PROPERTIES LABELS "frontend")

add_executable(gravity_search_test tests/gravity_search_test.cpp)
target_link_libraries(gravity_search_test PRIVATE localization)
add_test(NAME gravity_search_test COMMAND gravity_search_test)
set_tests_properties(gravity_search_test PROPERTIES LABELS "localization_unit")

add_executable(ncd_polar_test tests/ncd_polar_test.cpp)
target_include_directories(ncd_polar_test PRIVATE tools/ncd)
target_link_libraries(ncd_polar_test PRIVATE localization)
add_test(NAME ncd_polar_test COMMAND ncd_polar_test)
set_tests_properties(ncd_polar_test PROPERTIES LABELS "localization_unit" TIMEOUT 30)

add_executable(ncd_cache_test tests/ncd_cache_test.cpp)
target_include_directories(ncd_cache_test PRIVATE src/localization)
target_link_libraries(ncd_cache_test PRIVATE localization kiss_matcher::kiss_matcher_core)
target_compile_definitions(ncd_cache_test PRIVATE TEST_FIXTURE_DIR="${LOCALIZATION_FIXTURES}")
add_dependencies(ncd_cache_test localization_test_fixtures)
add_test(NAME ncd_refinement_cache_test COMMAND ncd_cache_test)
set_tests_properties(ncd_refinement_cache_test PROPERTIES LABELS "localization_unit")

add_executable(replay_runtime_test tests/replay_runtime_test.cpp)
target_link_libraries(replay_runtime_test PRIVATE laser_mapping)
add_test(NAME replay_runtime_test COMMAND ${PYTHON_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/tests/run_ros_test.py -- $<TARGET_FILE:replay_runtime_test>)
set_tests_properties(replay_runtime_test PROPERTIES LABELS "replay_integration" TIMEOUT 210)

add_executable(btc_relocalization_test tests/btc_relocalization_test.cpp)
target_link_libraries(btc_relocalization_test PRIVATE localization)
target_compile_definitions(btc_relocalization_test PRIVATE TEST_FIXTURE_DIR="${LOCALIZATION_FIXTURES}"
  BTC_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../btc_descriptor/config/config_relocalization.yaml")
add_dependencies(btc_relocalization_test localization_test_fixtures)
add_test(NAME btc_relocalization_test COMMAND btc_relocalization_test)
set_tests_properties(btc_relocalization_test PROPERTIES LABELS "localization_integration" TIMEOUT 90)

add_executable(ncd_search_trace_test tests/ncd_search_trace_test.cpp)
target_include_directories(ncd_search_trace_test PRIVATE src/localization)
target_link_libraries(ncd_search_trace_test PRIVATE localization kiss_matcher::kiss_matcher_core)
target_compile_definitions(ncd_search_trace_test PRIVATE TEST_FIXTURE_DIR="${LOCALIZATION_FIXTURES}")
add_dependencies(ncd_search_trace_test localization_test_fixtures)
add_test(NAME ncd_search_trace_test COMMAND ncd_search_trace_test)
set_tests_properties(ncd_search_trace_test PROPERTIES LABELS "localization_unit")

add_executable(registration_primitives_test tests/registration_primitives_test.cpp)
target_include_directories(registration_primitives_test PRIVATE src/localization)
target_link_libraries(registration_primitives_test PRIVATE localization btc_core kiss_matcher::kiss_matcher_core)
target_compile_definitions(registration_primitives_test PRIVATE TEST_FIXTURE_DIR="${LOCALIZATION_FIXTURES}")
add_dependencies(registration_primitives_test localization_test_fixtures)
add_test(NAME registration_primitives_test COMMAND registration_primitives_test)
set_tests_properties(registration_primitives_test PROPERTIES LABELS "localization_unit" TIMEOUT 60)

add_executable(tracking_quality_test tests/tracking_quality_test.cpp)
target_link_libraries(tracking_quality_test PRIVATE localization)
add_test(NAME tracking_quality_test COMMAND tracking_quality_test)
set_tests_properties(tracking_quality_test PROPERTIES LABELS "localization_unit")

add_executable(estimation_result_test tests/corridor_laser_test.cpp tests/estimation_result_test.cpp tests/recovery_visual_test.cpp tests/recovery_mask_test.cpp)
target_link_libraries(estimation_result_test PRIVATE laser_mapping)
add_test(NAME estimation_result_test COMMAND ${PYTHON_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/tests/run_ros_test.py -- $<TARGET_FILE:estimation_result_test>)
set_tests_properties(estimation_result_test PROPERTIES LABELS "localization_unit" TIMEOUT 210)

add_executable(localization_runtime_test tests/localization_runtime_test.cpp)
target_link_libraries(localization_runtime_test PRIVATE laser_mapping)
target_compile_definitions(localization_runtime_test PRIVATE TEST_FIXTURE_DIR="${LOCALIZATION_FIXTURES}")
add_dependencies(localization_runtime_test localization_test_fixtures)
add_test(NAME localization_runtime_test COMMAND ${PYTHON_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/tests/run_ros_test.py -- $<TARGET_FILE:localization_runtime_test>)
set_tests_properties(localization_runtime_test PROPERTIES LABELS "localization_integration" TIMEOUT 210)

add_executable(relocalization_lifecycle_test tests/relocalization_lifecycle_test.cpp)
target_link_libraries(relocalization_lifecycle_test PRIVATE localization)
target_compile_definitions(relocalization_lifecycle_test PRIVATE TEST_FIXTURE_DIR="${LOCALIZATION_FIXTURES}")
add_dependencies(relocalization_lifecycle_test localization_test_fixtures)
add_test(NAME relocalization_lifecycle_test COMMAND relocalization_lifecycle_test)
set_tests_properties(relocalization_lifecycle_test PROPERTIES LABELS "localization_unit" TIMEOUT 60)

add_executable(loop_pipeline_test tests/loop_pipeline_test.cpp)
target_link_libraries(loop_pipeline_test PRIVATE loop_closure localization offline_mapping_core)
target_compile_definitions(loop_pipeline_test PRIVATE TEST_FIXTURE_DIR="${LOCALIZATION_FIXTURES}")
add_dependencies(loop_pipeline_test localization_test_fixtures)
add_test(NAME loop_pipeline_test COMMAND ${PYTHON_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/tests/run_ros_test.py --timeout 180 -- $<TARGET_FILE:loop_pipeline_test>)
set_tests_properties(loop_pipeline_test PROPERTIES LABELS "localization_integration" TIMEOUT 210)

add_executable(loop_map_export_test tests/loop_map_export_test.cpp)
target_link_libraries(loop_map_export_test PRIVATE loop_closure offline_mapping_core)
add_test(NAME loop_map_export_test COMMAND loop_map_export_test)
set_tests_properties(loop_map_export_test PROPERTIES LABELS "localization_unit" TIMEOUT 30)

add_executable(relocalization_pipeline_test tests/relocalization_pipeline_test.cpp)
target_link_libraries(relocalization_pipeline_test PRIVATE laser_mapping opencv_features2d opencv_imgproc)
target_compile_definitions(relocalization_pipeline_test PRIVATE TEST_FIXTURE_DIR="${LOCALIZATION_FIXTURES}")
add_dependencies(relocalization_pipeline_test localization_test_fixtures)
add_test(NAME relocalization_pipeline_test COMMAND ${PYTHON_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/tests/run_ros_test.py --timeout 180 -- $<TARGET_FILE:relocalization_pipeline_test>)
set_tests_properties(relocalization_pipeline_test PROPERTIES LABELS "localization_integration" TIMEOUT 210)

# Python regression suites.
add_executable(corridor_mapping_test tests/corridor_mapping_test.cpp)
target_link_libraries(corridor_mapping_test PRIVATE laser_mapping)
add_test(NAME corridor_mapping_test COMMAND corridor_mapping_test)
set_tests_properties(corridor_mapping_test PROPERTIES LABELS "frontend")

foreach(test_name IN ITEMS gyro_refinement imu_velocity refine_corridor corridor_map_eval replay_corridor_online)
  add_test(NAME ${test_name}_test COMMAND ${PYTHON_EXECUTABLE} -B
    ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_${test_name}.py)
  set_tests_properties(${test_name}_test PROPERTIES LABELS "frontend" TIMEOUT 30)
endforeach()
add_test(NAME dataset_calibration_test COMMAND ${PYTHON_EXECUTABLE} -B
  ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_dataset_calibration.py)
set_tests_properties(dataset_calibration_test PROPERTIES LABELS "frontend" TIMEOUT 30)

add_test(NAME long_corridor_config_test COMMAND ${PYTHON_EXECUTABLE} -B
  ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_long_corridor_config.py)
set_tests_properties(long_corridor_config_test PROPERTIES LABELS "frontend" TIMEOUT 30)

add_test(NAME ncd_motion_research_test COMMAND ${PYTHON_EXECUTABLE} -m unittest discover
  -s ${CMAKE_CURRENT_SOURCE_DIR}/tests -p test_research_ncd.py)
set_tests_properties(ncd_motion_research_test PROPERTIES LABELS "localization_integration" TIMEOUT 120)

foreach(study_test IN ITEMS accuracy hypotheses acceptance)
  add_test(NAME ncd_${study_test}_test COMMAND ${PYTHON_EXECUTABLE} -m unittest discover
    -s ${CMAKE_CURRENT_SOURCE_DIR}/tests -p test_ncd_${study_test}.py)
  set_tests_properties(ncd_${study_test}_test PROPERTIES LABELS "localization_unit" TIMEOUT 120)
endforeach()

add_test(NAME ros_test_wrapper_test COMMAND ${PYTHON_EXECUTABLE} -m unittest discover
  -s ${CMAKE_CURRENT_SOURCE_DIR}/tests -p test_run_ros_test.py)
set_tests_properties(ros_test_wrapper_test PROPERTIES LABELS "localization_unit" TIMEOUT 15)
add_test(NAME validation_runner_test COMMAND ${PYTHON_EXECUTABLE} -m unittest discover
  -s ${CMAKE_CURRENT_SOURCE_DIR}/tests -p test_validation_runner.py)
set_tests_properties(validation_runner_test PROPERTIES LABELS "localization_unit" TIMEOUT 30)

# This regression suite belongs to the workspace CLI, outside the ROS package.
set(HILTI_REGRESSION "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/test_compare_hilti_degeneracy.py")
if(EXISTS "${HILTI_REGRESSION}")
  add_test(NAME hilti_degeneracy_test COMMAND ${PYTHON_EXECUTABLE} -B "${HILTI_REGRESSION}")
  set_tests_properties(hilti_degeneracy_test PROPERTIES LABELS "frontend" TIMEOUT 90)
endif()
