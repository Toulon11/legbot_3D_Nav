# 声明构建此包需要的最低 CMake 版本。
cmake_minimum_required(VERSION 3.16)
# 设置本功能包的构建项目名称。
project(legbot_exploration)

# 查找提供 ROS 2 包构建命令的 ament_cmake。
find_package(ament_cmake REQUIRED)
# 查找用于安装 Python 模块的构建扩展。
find_package(ament_cmake_python REQUIRED)
# 查找 C++ 版 ROS 2 节点库。
find_package(rclcpp REQUIRED)
# 目标位姿 PoseStamped 定义在 geometry_msgs 中。
find_package(geometry_msgs REQUIRED)
# 里程计与轨迹消息定义在 nav_msgs 中。
find_package(nav_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
# 点云消息定义在 sensor_msgs 中。
find_package(sensor_msgs REQUIRED)
# 布尔就绪信号和状态字符串定义在 std_msgs 中。
find_package(std_msgs REQUIRED)
# 探索暂停服务使用 std_srvs 类型。
find_package(std_srvs REQUIRED)
# RViz 前沿标记使用 visualization_msgs 类型。
find_package(visualization_msgs REQUIRED)
find_package(scan_planner REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
find_package(pybind11 REQUIRED)
pybind11_add_module(_legbot_layer_kernels cpp/src/layer_kernels.cpp)
pybind11_add_module(_legbot_voxel_eval cpp/src/voxel_evaluation.cpp)
target_compile_features(_legbot_voxel_eval PRIVATE cxx_std_17)
target_compile_features(_legbot_layer_kernels PRIVATE cxx_std_17)
ament_get_python_install_dir(PYTHON_INSTALL_DIR)
install(TARGETS _legbot_layer_kernels LIBRARY DESTINATION "${PYTHON_INSTALL_DIR}")
install(TARGETS _legbot_voxel_eval LIBRARY DESTINATION "${PYTHON_INSTALL_DIR}")
add_library(exploration_pct_backend STATIC cpp/src/pct_backend.cpp)
target_include_directories(exploration_pct_backend PUBLIC cpp/include)
target_compile_features(exploration_pct_backend PUBLIC cxx_std_17)
target_compile_definitions(exploration_pct_backend PRIVATE
  EXPLORATION_PYTHON_DIR="${CMAKE_CURRENT_SOURCE_DIR}/python")
target_link_libraries(exploration_pct_backend PUBLIC Python3::Python)

# One executable owns all startup modes. PCT owns mapping and offline inspection;
# live visualization uses native snapshots and never starts diagnostic A*.
add_executable(combined_exploration_cpp
  cpp/src/combined_exploration_main.cpp
  cpp/src/single_floor_explorer_node.cpp cpp/src/single_floor_exploration.cpp
  cpp/src/exploration_controller.cpp cpp/src/exploration_policy.cpp
  cpp/src/exploration_distance_bands.cpp
  cpp/src/exploration_recovery.cpp cpp/src/exploration_route_dispatch.cpp
  cpp/src/exploration_candidates.cpp cpp/src/point_safety.cpp cpp/src/same_floor_route_planner.cpp
  cpp/src/route_orchestrator.cpp cpp/src/recovery_request_planner.cpp
  cpp/src/online_layer_map_node.cpp)
target_include_directories(combined_exploration_cpp PRIVATE cpp/include)
target_compile_features(combined_exploration_cpp PRIVATE cxx_std_17)
target_link_libraries(combined_exploration_cpp exploration_pct_backend)
ament_target_dependencies(combined_exploration_cpp rclcpp geometry_msgs nav_msgs
  sensor_msgs std_msgs std_srvs visualization_msgs scan_planner ament_index_cpp control_msgs tf2 tf2_ros)
install(TARGETS combined_exploration_cpp DESTINATION lib/${PROJECT_NAME})
# Preserve external ros2 run/benchmark names without compiling duplicate nodes.
# The single main selects the mode from the invoked executable name.
install(CODE [[
  foreach(name explorer_cpp online_layer_map_cpp)
    set(link "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/legbot_exploration/${name}")
    file(REMOVE "${link}")
    file(CREATE_LINK combined_exploration_cpp "${link}" SYMBOLIC)
  endforeach()
]])

include(CTest)
if(BUILD_TESTING)
  add_executable(test_reference_path test/test_reference_path.cpp)
  target_include_directories(test_reference_path PRIVATE cpp/include)
  target_compile_features(test_reference_path PRIVATE cxx_std_17)
  target_compile_options(test_reference_path PRIVATE -UNDEBUG)
  add_test(NAME exploration_reference_path COMMAND test_reference_path)
  add_test(NAME exploration_adaptive_reference COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_adaptive_reference.py)
  set_tests_properties(exploration_adaptive_reference PROPERTIES ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH}")

  add_executable(test_ascent_task_lifecycle test/test_ascent_task_lifecycle.cpp)
  target_include_directories(test_ascent_task_lifecycle PRIVATE cpp/include)
  target_compile_features(test_ascent_task_lifecycle PRIVATE cxx_std_17)
  target_compile_options(test_ascent_task_lifecycle PRIVATE -UNDEBUG)
  add_test(NAME exploration_ascent_task_lifecycle COMMAND test_ascent_task_lifecycle)
  add_test(NAME exploration_partial_progress_policy COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_partial_progress_policy.py)
  set_tests_properties(exploration_partial_progress_policy PROPERTIES TIMEOUT 60
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}:${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/test:${CMAKE_CURRENT_SOURCE_DIR}/../pct_planner/planner/scripts:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH}")
  add_executable(test_distance_band_selection test/test_distance_band_selection.cpp)
  target_include_directories(test_distance_band_selection PRIVATE cpp/include)
  target_compile_features(test_distance_band_selection PRIVATE cxx_std_17)
  target_compile_options(test_distance_band_selection PRIVATE -UNDEBUG)
  add_test(NAME exploration_distance_band_selection COMMAND test_distance_band_selection)
  add_executable(test_selection_resume test/test_selection_resume.cpp)
  target_include_directories(test_selection_resume PRIVATE cpp/include)
  target_compile_features(test_selection_resume PRIVATE cxx_std_17)
  target_compile_options(test_selection_resume PRIVATE -UNDEBUG)
  add_test(NAME exploration_selection_resume COMMAND test_selection_resume)
  add_test(NAME exploration_distance_bands_ros COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --distance-bands)
  add_test(NAME exploration_first_acceptable_ros COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --first-acceptable)
  add_test(NAME exploration_first_acceptable_retry_ros COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --first-acceptable-retry)
  add_test(NAME exploration_cached_station_revalidation_ros COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --first-acceptable)
  set_tests_properties(exploration_cached_station_revalidation_ros PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE
    ENVIRONMENT "EXPLORATION_TEST_REJECT_CACHED_STATION=1;PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  add_test(NAME exploration_cached_geometry_revalidation_ros COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --first-acceptable)
  set_tests_properties(exploration_cached_geometry_revalidation_ros PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE
    ENVIRONMENT "EXPLORATION_TEST_REJECT_CACHED_GEOMETRY=1;PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  add_test(NAME exploration_observer_reopen_ros COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --first-acceptable)
  set_tests_properties(exploration_observer_reopen_ros PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE
    ENVIRONMENT "EXPLORATION_TEST_OBSERVER_REOPEN=1;PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  add_test(NAME exploration_band_resume_jitter_ros COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --band-resume-jitter)
  set_tests_properties(exploration_band_resume_jitter_ros PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  set_tests_properties(exploration_first_acceptable_ros exploration_first_acceptable_retry_ros PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  add_test(NAME exploration_distance_bands_retirement_ros COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --distance-bands-retirement)
  add_test(NAME exploration_distance_bands_gap_retirement_ros COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --distance-bands-retirement)
  add_test(NAME exploration_distance_bands_pending_ros COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --distance-bands-pending)
  add_test(NAME exploration_distance_bands_stalled_ros COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --distance-bands-stalled)
  add_test(NAME exploration_distance_bands_review_prefix_ros COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --distance-bands-review-prefix)
  add_test(NAME exploration_distance_bands_context_ros COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --distance-bands-context)
  add_test(NAME exploration_observer_no_progress_ros COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --observer-no-progress)
  set_tests_properties(exploration_observer_no_progress_ros PROPERTIES TIMEOUT 45 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  add_test(NAME exploration_frontier_approach_ros COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --frontier-approach)
  add_test(NAME exploration_observer_segment_ros COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --observer-progress)
  set_tests_properties(exploration_observer_segment_ros PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  set_tests_properties(exploration_distance_bands_ros exploration_distance_bands_retirement_ros exploration_distance_bands_gap_retirement_ros exploration_distance_bands_pending_ros exploration_distance_bands_stalled_ros exploration_distance_bands_review_prefix_ros exploration_distance_bands_context_ros exploration_frontier_approach_ros PROPERTIES TIMEOUT 45 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  set_property(TEST exploration_distance_bands_gap_retirement_ros APPEND PROPERTY ENVIRONMENT
    "EXPLORATION_TEST_RETIRE_REASON=pct_partial_unknown_gap_insufficient")
  set_tests_properties(exploration_distance_bands_pending_ros PROPERTIES TIMEOUT 60)
  add_executable(test_map_publication test/test_map_publication.cpp cpp/src/online_layer_map_node.cpp)
  target_include_directories(test_map_publication PRIVATE cpp/include)
  target_compile_features(test_map_publication PRIVATE cxx_std_17)
  target_compile_options(test_map_publication PRIVATE -UNDEBUG)
  target_link_libraries(test_map_publication exploration_pct_backend)
  ament_target_dependencies(test_map_publication rclcpp nav_msgs sensor_msgs std_msgs
    visualization_msgs ament_index_cpp control_msgs tf2 tf2_ros scan_planner)
  add_test(NAME exploration_map_publication COMMAND test_map_publication)
  add_test(NAME exploration_map_without_visualization COMMAND test_map_publication --no-display)
  add_test(NAME exploration_map_delayed_visualization COMMAND test_map_publication --delayed-display)
  add_test(NAME exploration_map_reader_priority COMMAND test_map_publication --reader-priority)
  set_tests_properties(exploration_map_publication exploration_map_without_visualization
    exploration_map_delayed_visualization exploration_map_reader_priority PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)

  add_test(NAME exploration_stationary_observation COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_stationary_observation.py)
  set_tests_properties(exploration_stationary_observation PROPERTIES TIMEOUT 60
    ENVIRONMENT "PYTHONPATH=$<TARGET_FILE_DIR:_legbot_layer_kernels>:${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH}")
  add_test(NAME exploration_ascent_observer_ros COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_ascent_observer_ros.py $<TARGET_FILE:combined_exploration_cpp>)
  add_test(NAME exploration_ascent_observer_exhausted_ros COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_ascent_observer_ros.py $<TARGET_FILE:combined_exploration_cpp> --exhausted)
  add_test(NAME exploration_platform_observer_settlement_ros COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_ascent_observer_ros.py $<TARGET_FILE:combined_exploration_cpp> --settle)
  add_test(NAME exploration_platform_observer_rejected_ros COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_ascent_observer_ros.py $<TARGET_FILE:combined_exploration_cpp> --reject-route)
  add_test(NAME exploration_platform_observer_warped_ros COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_ascent_observer_ros.py $<TARGET_FILE:combined_exploration_cpp> --warped)
  set_tests_properties(exploration_ascent_observer_ros exploration_ascent_observer_exhausted_ros
    exploration_platform_observer_settlement_ros exploration_platform_observer_rejected_ros
    exploration_platform_observer_warped_ros PROPERTIES
    TIMEOUT 45 RUN_SERIAL TRUE ENVIRONMENT
    "PYTHONPATH=$<TARGET_FILE_DIR:_legbot_layer_kernels>:${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH}")
  add_test(NAME exploration_map_update_locality COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_map_update_locality.py)
  set_tests_properties(exploration_map_update_locality PROPERTIES TIMEOUT 90
    ENVIRONMENT "PYTHONPATH=$<TARGET_FILE_DIR:_legbot_layer_kernels>:${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH}")
  add_test(NAME exploration_physical_passages COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_physical_passages.py)
  set_tests_properties(exploration_physical_passages PROPERTIES TIMEOUT 60 ENVIRONMENT
    "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_BINARY_DIR}:$ENV{PYTHONPATH}")
  add_test(NAME exploration_frontier_step_reuse COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_frontier_step_reuse.py)
  set_tests_properties(exploration_frontier_step_reuse PROPERTIES TIMEOUT 60 ENVIRONMENT
    "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_BINARY_DIR}:$ENV{PYTHONPATH}")
  add_test(NAME exploration_support_extent COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_support_extent.py)
  set_tests_properties(exploration_support_extent PROPERTIES TIMEOUT 60 ENVIRONMENT
    "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_BINARY_DIR}:$ENV{PYTHONPATH}")
  add_test(NAME exploration_slice_ownership_retirement COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_slice_ownership_retirement.py)
  set_tests_properties(exploration_slice_ownership_retirement PROPERTIES TIMEOUT 60 ENVIRONMENT
    "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_BINARY_DIR}:$ENV{PYTHONPATH}")
  add_test(NAME exploration_interval_mapping COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_interval_mapping.py)
  add_test(NAME exploration_surface_retirement COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_surface_retirement.py)
  set_tests_properties(exploration_surface_retirement PROPERTIES TIMEOUT 30
    ENVIRONMENT "PYTHONPATH=$<TARGET_FILE_DIR:_legbot_layer_kernels>:${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH}")
  add_test(NAME exploration_radar_height_frontiers COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_radar_height_frontiers.py)
  add_test(NAME exploration_platform_evidence COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_platform_evidence.py)
  set_tests_properties(exploration_interval_mapping exploration_radar_height_frontiers exploration_platform_evidence PROPERTIES TIMEOUT 90
    ENVIRONMENT "PYTHONPATH=$<TARGET_FILE_DIR:_legbot_layer_kernels>:${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH}")
  add_test(NAME exploration_benchmark_surface_updates_ros COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_benchmark_recorder_ros.py --updates)
  set_tests_properties(exploration_benchmark_surface_updates_ros PROPERTIES TIMEOUT 40 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH}")
  add_test(NAME exploration_benchmark_metrics COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_benchmark_metrics.py)
  add_test(NAME exploration_parameter_snapshots COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_parameter_snapshots_ros.py)
  set_tests_properties(exploration_parameter_snapshots PROPERTIES TIMEOUT 25 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH}")
  add_test(NAME exploration_comparison_metrics COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_comparison_metrics.py)
  add_test(NAME exploration_literature_metrics COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_literature_metrics.py)
  set_tests_properties(exploration_literature_metrics PROPERTIES
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH}")
  add_test(NAME exploration_reference_geometry COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_reference_geometry.py)
  set_tests_properties(exploration_reference_geometry PROPERTIES TIMEOUT 30
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH}")
  add_test(NAME exploration_benchmark_configuration COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_benchmark_configuration.py)
  add_test(NAME exploration_backend_speed_isolation COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_backend_speed_isolation.py)
  set_tests_properties(exploration_backend_speed_isolation PROPERTIES TIMEOUT 30
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH};ROS_LOG_DIR=/tmp/legbot_backend_speed_tests")
  add_test(NAME exploration_retained_routes COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_retained_routes.py)
  set_tests_properties(exploration_retained_routes PROPERTIES TIMEOUT 30
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  set_tests_properties(exploration_benchmark_configuration PROPERTIES
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH};ROS_LOG_DIR=/tmp/legbot_benchmark_configuration_logs")
  set_tests_properties(exploration_comparison_metrics PROPERTIES
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH}")
  set_tests_properties(exploration_benchmark_metrics PROPERTIES
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH}")
  add_test(NAME exploration_benchmark_recorder COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_benchmark_recorder_ros.py)
  add_test(NAME exploration_comparison_recorder COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_benchmark_recorder_ros.py --comparison)
  add_test(NAME exploration_ego_comparison_recorder COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_benchmark_recorder_ros.py --ego-comparison)
  set_tests_properties(exploration_comparison_recorder exploration_ego_comparison_recorder PROPERTIES TIMEOUT 40 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH}")
  set_tests_properties(exploration_benchmark_recorder PROPERTIES TIMEOUT 35 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH}")
  add_executable(test_exploration_core
    test/test_single_floor_exploration.cpp cpp/src/single_floor_exploration.cpp)
  target_include_directories(test_exploration_core PRIVATE cpp/include)
  target_compile_features(test_exploration_core PRIVATE cxx_std_17)
  target_compile_options(test_exploration_core PRIVATE -UNDEBUG)
  add_test(NAME exploration_core_frontiers COMMAND test_exploration_core)
  add_executable(test_direct_cross_layer test/test_direct_cross_layer.cpp)
  target_include_directories(test_direct_cross_layer PRIVATE cpp/include)
  target_compile_features(test_direct_cross_layer PRIVATE cxx_std_17)
  target_compile_options(test_direct_cross_layer PRIVATE -UNDEBUG)
  add_test(NAME exploration_direct_cross_layer COMMAND test_direct_cross_layer)
  add_executable(test_route_planner
    test/test_same_floor_route_planner.cpp cpp/src/exploration_candidates.cpp cpp/src/point_safety.cpp cpp/src/same_floor_route_planner.cpp
    cpp/src/single_floor_exploration.cpp)
  target_include_directories(test_route_planner PRIVATE cpp/include)
  target_compile_features(test_route_planner PRIVATE cxx_std_17)
  target_compile_options(test_route_planner PRIVATE -UNDEBUG)
  add_test(NAME exploration_route_safety COMMAND test_route_planner)
  add_executable(test_planning_pipeline
    test/test_route_orchestrator.cpp cpp/src/route_orchestrator.cpp cpp/src/recovery_request_planner.cpp
    cpp/src/exploration_candidates.cpp cpp/src/point_safety.cpp cpp/src/same_floor_route_planner.cpp
    cpp/src/single_floor_exploration.cpp)
  target_link_libraries(test_planning_pipeline exploration_pct_backend)
  target_include_directories(test_planning_pipeline PRIVATE cpp/include)
  target_compile_features(test_planning_pipeline PRIVATE cxx_std_17)
  target_compile_options(test_planning_pipeline PRIVATE -UNDEBUG)
  add_test(NAME exploration_planning_pipeline COMMAND test_planning_pipeline
    ${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner/share/pct_planner)
  add_executable(test_pct_embedding test/test_pct_embedding.cpp)
  target_link_libraries(test_pct_embedding exploration_pct_backend)
  target_compile_options(test_pct_embedding PRIVATE -UNDEBUG)
  add_test(NAME exploration_pct_embedding COMMAND test_pct_embedding
    ${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner/share/pct_planner)
  add_test(NAME exploration_pct_cuda_embedding COMMAND test_pct_embedding
    ${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner/share/pct_planner cuda)
  set_tests_properties(exploration_pct_embedding exploration_pct_cuda_embedding
    PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 60)
  add_test(NAME exploration_fixed_layer_map COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_fixed_layer_map.py)
  add_test(NAME exploration_slice_intervals COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_slice_intervals.py)
  add_test(NAME exploration_shared_cloud_geometry COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_shared_cloud_geometry.py)
  add_test(NAME exploration_sensor_height_mapping COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_sensor_height_mapping.py)
  add_test(NAME exploration_same_ground_frontiers COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_same_ground_frontiers.py)
  add_test(NAME exploration_column_obstacles COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_column_obstacles.py)
  add_test(NAME exploration_same_face_mapping COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_same_face_mapping.py)
  add_test(NAME exploration_main_slice_frontiers COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_main_slice_frontiers.py)
  add_test(NAME exploration_floor_search_scopes COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_floor_search_scopes.py)
  add_test(NAME exploration_observation_bands COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_observation_bands.py)
  add_test(NAME exploration_observer_no_progress COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_observer_no_progress.py)
  set_tests_properties(exploration_observer_no_progress PROPERTIES ENVIRONMENT
    "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH}")
  set_tests_properties(exploration_shared_cloud_geometry exploration_slice_intervals exploration_sensor_height_mapping exploration_same_ground_frontiers exploration_column_obstacles exploration_same_face_mapping exploration_main_slice_frontiers exploration_floor_search_scopes exploration_observation_bands PROPERTIES ENVIRONMENT
    "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../pct_planner/planner/scripts:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:${CMAKE_CURRENT_BINARY_DIR}:$ENV{PYTHONPATH}")
  add_test(NAME exploration_pct_adapter COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_direct_ascent.py)
  add_test(NAME exploration_continuous_stances COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_continuous_stances.py)
  add_test(NAME exploration_frontier_approach COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_frontier_approach.py)
  add_test(NAME exploration_observation_progress COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_observation_progress.py)
  set_tests_properties(exploration_observation_progress PROPERTIES
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/test:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  set_tests_properties(exploration_continuous_stances PROPERTIES
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH}")
  set_tests_properties(exploration_frontier_approach PROPERTIES
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/test:$ENV{PYTHONPATH}")
  add_test(NAME exploration_pct_shared_adapter COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_online_pct.py --shared-adapter)
  add_test(NAME exploration_surface_observation COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_surface_observation.py)
  set_tests_properties(exploration_surface_observation PROPERTIES
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH}")
  add_test(NAME exploration_pct_native_accessor COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_native_accessor.py)
  add_test(NAME exploration_navigation_cache COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_navigation_cache.py)
  add_test(NAME exploration_unified_navigation COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_unified_navigation.py)
  set_tests_properties(exploration_unified_navigation PROPERTIES TIMEOUT 60
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/test:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:${CMAKE_CURRENT_BINARY_DIR}:$ENV{PYTHONPATH}")
  add_test(NAME exploration_pct_controller COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp>)
  add_test(NAME exploration_pct_observation_ros COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --observation)
  add_test(NAME exploration_pct_observation_timeout COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --observation-timeout)
  add_test(NAME exploration_pct_observation_resolved COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --observation-resolved)
  set_tests_properties(exploration_pct_observation_ros exploration_pct_observation_timeout exploration_pct_observation_resolved PROPERTIES TIMEOUT 45 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  add_test(NAME exploration_pct_completion COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --completion)
  add_test(NAME exploration_pct_recovery COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --recovery)
  add_test(NAME exploration_pct_recovery_occupied COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --recovery-occupied)
  add_test(NAME exploration_pct_startup_low_body COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --startup-low-body)
  add_test(NAME exploration_pct_stair_start_refresh COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --stair-start-refresh)
  set_tests_properties(exploration_pct_stair_start_refresh PROPERTIES TIMEOUT 50 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  set_tests_properties(exploration_pct_startup_low_body PROPERTIES TIMEOUT 55 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  add_test(NAME exploration_pct_multilevel_support COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --multilevel-support)
  set_tests_properties(exploration_pct_multilevel_support PROPERTIES TIMEOUT 40 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  set_tests_properties(exploration_pct_recovery_occupied PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 45 RUN_SERIAL TRUE)
  add_test(NAME exploration_pct_local_global COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --local-global)
  add_test(NAME exploration_pct_local_pending COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --local-pending)
  add_test(NAME exploration_pct_cross_layer COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --cross-layer)
  add_test(NAME exploration_pct_floor_exploration COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --floor-exploration)
  add_test(NAME exploration_pct_preserve_floor_on_tread COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --preserve-floor-on-tread)
  add_test(NAME exploration_pct_same_floor_height_reference COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --same-floor-height-reference)
  set_tests_properties(exploration_pct_same_floor_height_reference PROPERTIES TIMEOUT 45 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  add_test(NAME exploration_pct_same_floor_contact_reference COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --same-floor-contact-reference)
  set_tests_properties(exploration_pct_same_floor_contact_reference PROPERTIES TIMEOUT 45 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  add_test(NAME exploration_pct_evidence_delegate_lifecycle COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --stair-gap-local-owner)
  set_tests_properties(exploration_pct_evidence_delegate_lifecycle PROPERTIES TIMEOUT 75 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  set_tests_properties(exploration_pct_preserve_floor_on_tread PROPERTIES TIMEOUT 45 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  add_test(NAME exploration_pct_fast_floor COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --fast-floor)
  add_test(NAME exploration_pct_fast_floor_observation COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --fast-floor-observation)
  add_test(NAME exploration_pct_floor_skip COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --floor-skip)
  add_test(NAME exploration_pct_short_floor COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --short-floor)
  foreach(pending query slice)
    add_test(NAME exploration_ascent_priority_${pending} COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --ascent-priority-${pending})
    set_tests_properties(exploration_ascent_priority_${pending} PROPERTIES TIMEOUT 55 RUN_SERIAL TRUE)
  endforeach()
  add_test(NAME exploration_ascent_priority_configured COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --ascent-priority-query --ascent-priority-limit=2)
  set_tests_properties(exploration_ascent_priority_configured PROPERTIES TIMEOUT 55 RUN_SERIAL TRUE)
  add_test(NAME exploration_pct_floor_ascent_handoff COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --floor-ascent-handoff)
  add_test(NAME exploration_pct_floor_descent_arrival COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --floor-descent-arrival)
  set_tests_properties(exploration_pct_floor_ascent_handoff exploration_pct_floor_descent_arrival PROPERTIES TIMEOUT 55 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  add_test(NAME exploration_pct_stair_reverse COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --stair-reverse)
  add_test(NAME exploration_pct_stair_reverse_partial COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --stair-reverse-partial)
  add_test(NAME exploration_pct_stair_gap_scan COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --stair-gap-scan)
  add_test(NAME exploration_pct_flat_gap_scan COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --flat-gap-scan)
  add_test(NAME exploration_pct_landing_shift COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --landing-shift)
  set_tests_properties(exploration_pct_stair_gap_scan exploration_pct_flat_gap_scan exploration_pct_landing_shift PROPERTIES TIMEOUT 50 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  add_test(NAME exploration_pct_floor_deferred COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --floor-deferred)
  add_test(NAME exploration_pct_floor_blacklist COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --floor-blacklist)
  add_test(NAME exploration_pct_floor_no_observation COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --floor-no-observation)
  add_test(NAME exploration_pct_ordinary_floor_trial COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --ordinary-floor-trial)
  add_test(NAME exploration_pct_flat_support_escape_delayed COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --flat-escape-delayed-support)
  set_tests_properties(exploration_pct_flat_support_escape_delayed PROPERTIES TIMEOUT 45 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  add_test(NAME exploration_pct_escape_publication_load COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --escape-publication-load)
  set_tests_properties(exploration_pct_escape_publication_load PROPERTIES TIMEOUT 45 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  add_test(NAME exploration_pct_startup_delegate_budget COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --startup-escape-exhausted)
  set_tests_properties(exploration_pct_startup_delegate_budget PROPERTIES TIMEOUT 55 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  add_test(NAME exploration_pct_scan_escape_retry COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --flat-escape-retry)
  set_tests_properties(exploration_pct_scan_escape_retry PROPERTIES TIMEOUT 45 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  add_test(NAME exploration_pct_local_dynamics_recovery COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --local-dynamics-recovery)
  set_tests_properties(exploration_pct_local_dynamics_recovery PROPERTIES TIMEOUT 50 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  add_test(NAME exploration_pct_local_execution_review COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --local-execution-review)
  set_tests_properties(exploration_pct_local_execution_review PROPERTIES TIMEOUT 75 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  add_test(NAME exploration_pct_near_direct_priority COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --near-direct-priority)
  set_tests_properties(exploration_pct_near_direct_priority PROPERTIES TIMEOUT 45 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  foreach(mode retry pending)
    add_test(NAME exploration_pct_near_review_${mode} COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --near-review-${mode})
    set_tests_properties(exploration_pct_near_review_${mode} PROPERTIES TIMEOUT 45 RUN_SERIAL TRUE
      ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  endforeach()
  add_test(NAME exploration_pct_detour_comparison COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --detour-comparison)
  add_test(NAME exploration_pct_detour_pending COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --detour-pending)
  set_tests_properties(exploration_pct_detour_pending PROPERTIES TIMEOUT 45 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  add_test(NAME exploration_pct_detour_global_comparison COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --detour-global-comparison)
  set_tests_properties(exploration_pct_detour_comparison exploration_pct_detour_global_comparison PROPERTIES TIMEOUT 40 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  add_test(NAME exploration_pct_bounded_floor_review COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --bounded-floor-review)
  add_test(NAME exploration_pct_low_yield_floor COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --low-yield-floor)
  add_test(NAME exploration_pct_flat_support_escape COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --flat-support-escape)
  set_tests_properties(exploration_pct_flat_support_escape PROPERTIES TIMEOUT 50 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  add_test(NAME exploration_pct_home_mission COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --home-mission)
  add_test(NAME exploration_pct_home_local_recovery COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --home-local-recovery)
  add_test(NAME exploration_pct_home_local_recovery_failure COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --home-local-recovery-failure)
  add_test(NAME exploration_local_feedback_recovery COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --local-feedback-recovery)
  set_tests_properties(exploration_local_feedback_recovery PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE)
  add_test(NAME exploration_scan_stance_recovery COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --scan-stance-recovery)
  set_tests_properties(exploration_scan_stance_recovery PROPERTIES TIMEOUT 65 RUN_SERIAL TRUE)
  add_test(NAME exploration_pct_native_completion COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --native-completion)
  set_tests_properties(exploration_pct_native_completion PROPERTIES TIMEOUT 40 RUN_SERIAL TRUE)
  add_test(NAME exploration_pct_admission_rejection COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --admission-rejection)
  set_tests_properties(exploration_pct_admission_rejection PROPERTIES TIMEOUT 40 RUN_SERIAL TRUE)
  add_test(NAME exploration_pct_home_retry COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --home-retry)
  add_test(NAME exploration_pct_home_progress COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --home-progress)
  add_test(NAME exploration_pct_home_execution_failure COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --home-execution-failure)
  add_test(NAME exploration_pct_compound_failure COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --home-compound-failure)
  add_test(NAME exploration_reference_geometry_dispatch COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --reference-geometry)
  set_tests_properties(exploration_reference_geometry_dispatch PROPERTIES TIMEOUT 50 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  add_test(NAME exploration_pct_navigation_yield COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --navigation-yield)
  add_test(NAME exploration_pct_ascent_superseded COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --ascent-superseded)
  set_tests_properties(exploration_pct_ascent_superseded PROPERTIES TIMEOUT 50 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  set_tests_properties(exploration_pct_navigation_yield PROPERTIES TIMEOUT 50 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  set_tests_properties(exploration_pct_home_local_recovery exploration_pct_home_local_recovery_failure exploration_pct_home_mission exploration_pct_home_retry exploration_pct_home_progress exploration_pct_home_execution_failure exploration_pct_compound_failure PROPERTIES TIMEOUT 50 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  add_test(NAME exploration_pct_global_first_after_local COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --floor-global-first-after-local)
  set_tests_properties(exploration_pct_global_first_after_local PROPERTIES TIMEOUT 45 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  set_tests_properties(exploration_pct_low_yield_floor PROPERTIES TIMEOUT 45 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  set_tests_properties(exploration_pct_bounded_floor_review PROPERTIES TIMEOUT 45 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  add_test(NAME exploration_pct_floor_disconnected COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --floor-disconnected)
  add_test(NAME exploration_pct_publication_load COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --publication-load)
  set_tests_properties(exploration_pct_publication_load PROPERTIES TIMEOUT 35 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=$<TARGET_FILE_DIR:_legbot_layer_kernels>:${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH}")
  add_test(NAME exploration_pct_stationary_frontier COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --stationary-frontier)
  set_tests_properties(exploration_pct_stationary_frontier PROPERTIES TIMEOUT 35 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=$<TARGET_FILE_DIR:_legbot_layer_kernels>:${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH}")
  add_test(NAME exploration_pct_route_resolved COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --route-resolved)
  set_tests_properties(exploration_pct_route_resolved PROPERTIES TIMEOUT 40 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=$<TARGET_FILE_DIR:_legbot_layer_kernels>:${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH}")
  add_test(NAME exploration_pct_floor_blind_observers COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_controller_ros.py $<TARGET_FILE:combined_exploration_cpp> --floor-blind-observers)
  set_tests_properties(exploration_pct_floor_blind_observers PROPERTIES TIMEOUT 50 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  add_test(NAME exploration_pct_map_only COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_map_ros.py $<TARGET_FILE:combined_exploration_cpp>)
  add_test(NAME exploration_pct_cloud_sources COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_cloud_sources_ros.py $<TARGET_FILE:combined_exploration_cpp>)
  set_tests_properties(exploration_pct_controller exploration_pct_completion exploration_pct_recovery exploration_pct_local_global exploration_pct_local_pending exploration_pct_cross_layer exploration_pct_floor_exploration exploration_pct_fast_floor exploration_pct_fast_floor_observation exploration_pct_floor_skip exploration_pct_short_floor exploration_pct_stair_reverse exploration_pct_stair_reverse_partial exploration_pct_floor_deferred exploration_pct_floor_blacklist exploration_pct_floor_no_observation exploration_pct_floor_disconnected exploration_pct_map_only exploration_pct_cloud_sources PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 45 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH};AMENT_PREFIX_PATH=${CMAKE_CURRENT_SOURCE_DIR}/../../install/pct_planner:$ENV{AMENT_PREFIX_PATH}")
  add_test(NAME exploration_execution_actions COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_execution_actions_ros.py)
  # Route execution and frontier observation use independent bounded waits.
  set_tests_properties(exploration_pct_floor_skip exploration_pct_floor_exploration
    exploration_pct_short_floor PROPERTIES TIMEOUT 90)
  set_tests_properties(exploration_execution_actions PROPERTIES TIMEOUT 45 RUN_SERIAL TRUE)
  add_test(NAME exploration_pct_frontiers COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_frontiers.py)
  add_test(NAME exploration_pct_observation COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_observation.py)
  set_tests_properties(exploration_pct_observation PROPERTIES
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH}")
  add_test(NAME exploration_pct_frontier_index COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_frontier_index.py)
  add_test(NAME exploration_frontier_component_updates COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_frontier_component_updates.py)
  set_tests_properties(exploration_frontier_component_updates PROPERTIES
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH}")
  add_test(NAME exploration_parallel_slices COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_parallel_slices.py)
  set_tests_properties(exploration_parallel_slices PROPERTIES
    ENVIRONMENT "PYTHONPATH=$<TARGET_FILE_DIR:_legbot_layer_kernels>:${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH}")
  add_test(NAME exploration_batch_compute COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_batch_compute.py)
  add_test(NAME exploration_observer_batch COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_observer_batch.py)
  set_tests_properties(exploration_observer_batch PROPERTIES TIMEOUT 90
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}:${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH}")
  add_test(NAME exploration_gpu_rays COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_gpu_rays.py)
  set_tests_properties(exploration_gpu_rays PROPERTIES TIMEOUT 90
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}:${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH}")
  add_test(NAME exploration_interval_queries COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_interval_queries.py)
  set_tests_properties(exploration_interval_queries PROPERTIES
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}:${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/test:$ENV{PYTHONPATH}")
  set_tests_properties(exploration_batch_compute PROPERTIES TIMEOUT 90
    ENVIRONMENT "PYTHONPATH=$<TARGET_FILE_DIR:_legbot_layer_kernels>:${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH}")
  set_property(TEST exploration_batch_compute exploration_gpu_rays exploration_observer_batch APPEND PROPERTY ENVIRONMENT_MODIFICATION
    "LD_LIBRARY_PATH=path_list_prepend:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime/nvidia/cuda_runtime/lib"
    "LD_LIBRARY_PATH=path_list_prepend:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime/nvidia/cuda_nvrtc/lib")
  add_test(NAME exploration_pct_local_window COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_local_window.py)
  set_tests_properties(exploration_pct_local_window PROPERTIES
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH}")
  add_test(NAME exploration_pct_connectivity COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pct_connectivity.py)
  set_tests_properties(exploration_pct_connectivity PROPERTIES
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH}")
  set_tests_properties(exploration_pct_frontier_index PROPERTIES
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH}")
  set_tests_properties(exploration_pct_frontiers PROPERTIES
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH}")
  add_test(NAME exploration_pct_gpu_equivalence COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/verify_pct_gpu.py)
  set_tests_properties(exploration_pct_gpu_equivalence PROPERTIES SKIP_RETURN_CODE 77
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH}")
  add_test(NAME exploration_goal_progress COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_goal_progress.py)
  add_test(NAME exploration_support_recovery COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_support_recovery.py)
  set_tests_properties(exploration_support_recovery exploration_navigation_cache exploration_goal_progress exploration_pct_adapter exploration_pct_shared_adapter exploration_fixed_layer_map exploration_pct_native_accessor PROPERTIES
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:${CMAKE_CURRENT_SOURCE_DIR}/../../.pct_runtime:$ENV{PYTHONPATH}")
  set_property(TEST exploration_support_recovery exploration_navigation_cache exploration_goal_progress exploration_pct_adapter exploration_pct_shared_adapter exploration_fixed_layer_map exploration_pct_native_accessor
    exploration_pct_frontiers exploration_pct_observation exploration_pct_frontier_index exploration_frontier_component_updates
    exploration_pct_local_window exploration_pct_connectivity exploration_pct_gpu_equivalence exploration_parallel_slices
    APPEND PROPERTY ENVIRONMENT_MODIFICATION
    "PYTHONPATH=path_list_prepend:${CMAKE_CURRENT_SOURCE_DIR}/../pct_planner/planner/scripts")
endif()

# 把 python/legbot_exploration/ 安装为可导入的 Python 模块。
ament_python_install_package(${PROJECT_NAME} PACKAGE_DIR python/${PROJECT_NAME})
install(PROGRAMS python/scripts/verify_flat_coverage.py python/scripts/record_exploration_metrics
  python/scripts/summarize_exploration_metrics DESTINATION lib/${PROJECT_NAME})
# 安装参数 YAML 与 launch 文件；排除 Python 自动生成的缓存文件。
install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE)
# Remove the two retired resources when upgrading an existing install prefix.
install(CODE "file(REMOVE
  \"\${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/launch/paper_benchmark.launch.py\"
  \"\${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/config/paper_benchmark.json\")")
install(FILES requirements-pct.txt requirements-evaluation.txt DESTINATION share/${PROJECT_NAME})
# 完成 ament 包注册，让其他 ROS 2 包可以查找本包。
ament_package()

# Public 3D measurement regressions use the optional evaluation environment.
if(BUILD_TESTING)
  set(LEGBOT_EVALUATION_PYTHON "${CMAKE_CURRENT_SOURCE_DIR}/../../.venv-jazzy/bin/python")
  if(NOT EXISTS "${LEGBOT_EVALUATION_PYTHON}")
    set(LEGBOT_EVALUATION_PYTHON "${Python3_EXECUTABLE}")
  endif()
  add_test(NAME exploration_public_voxel_metrics COMMAND ${LEGBOT_EVALUATION_PYTHON}
    -m pytest -q ${CMAKE_CURRENT_SOURCE_DIR}/test/test_voxel_evaluation.py
      ${CMAKE_CURRENT_SOURCE_DIR}/test/test_evaluation_runtime.py
      ${CMAKE_CURRENT_SOURCE_DIR}/test/test_reference_preparation.py
      ${CMAKE_CURRENT_SOURCE_DIR}/test/test_voxel_settlement.py
      ${CMAKE_CURRENT_SOURCE_DIR}/test/test_point_cloud_export.py
      ${CMAKE_CURRENT_SOURCE_DIR}/test/test_far_free_evidence.py)
  add_test(NAME exploration_public_voxel_recorder_ros COMMAND ${LEGBOT_EVALUATION_PYTHON}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_voxel_recorder_ros.py)
  set_tests_properties(exploration_public_voxel_metrics exploration_public_voxel_recorder_ros PROPERTIES
    TIMEOUT 60 RUN_SERIAL TRUE
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python:$ENV{PYTHONPATH}")
endif()
