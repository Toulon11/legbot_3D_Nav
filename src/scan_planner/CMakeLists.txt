cmake_minimum_required(VERSION 3.16)
project(scan_planner)
set(CMAKE_CXX_STANDARD 17)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(legbot_runtime REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME} "msg/ObservationRequest.msg" "msg/ObservationResult.msg" "msg/ExecutionState.msg" "msg/Bspline.msg" "msg/DataDisp.msg" "msg/GoalRequest.msg" "srv/ChooseLocalEscape.srv" DEPENDENCIES std_msgs geometry_msgs builtin_interfaces)
rosidl_get_typesupport_target(typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
include_directories(algorithm/plan_manage/include algorithm/plan_env/include algorithm/path_searching/include algorithm/bspline_opt/include algorithm/traj_utils/include ${EIGEN3_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})
add_executable(scan_planner_node algorithm/plan_manage/src/scan_planner_node.cpp algorithm/plan_manage/src/scan_replan_fsm.cpp algorithm/plan_manage/src/local_escape.cpp algorithm/plan_manage/src/observation_owner.cpp algorithm/plan_manage/src/go2_navigation_bridge.cpp algorithm/plan_manage/src/execution_gateway.cpp algorithm/plan_manage/src/planner_manager.cpp algorithm/plan_env/src/grid_map.cpp algorithm/plan_env/src/raycast.cpp algorithm/path_searching/src/dyn_a_star.cpp algorithm/bspline_opt/src/uniform_bspline.cpp algorithm/bspline_opt/src/bspline_optimizer.cpp algorithm/bspline_opt/src/gradient_descent_optimizer.cpp algorithm/traj_utils/src/planning_visualization.cpp algorithm/traj_utils/src/polynomial_traj.cpp)
ament_target_dependencies(scan_planner_node rclcpp std_msgs geometry_msgs nav_msgs sensor_msgs visualization_msgs tf2 tf2_ros tf2_geometry_msgs message_filters cv_bridge pcl_conversions pcl_ros legbot_runtime)
target_link_libraries(scan_planner_node "${typesupport}" ${PCL_LIBRARIES} ${OpenCV_LIBRARIES})
# Pinned MIT Ruckig core only; no network/cloud or optional build downloads.
file(GLOB RUCKIG_CORE_SOURCES CONFIGURE_DEPENDS third_party/ruckig/src/*.cpp)
add_library(scan_motion_core STATIC ${RUCKIG_CORE_SOURCES})
target_include_directories(scan_motion_core PUBLIC third_party/ruckig/include)
add_executable(scan_go2_cmd_adapter algorithm/plan_manage/src/go2_cmd_adapter.cpp algorithm/bspline_opt/src/uniform_bspline.cpp)
ament_target_dependencies(scan_go2_cmd_adapter rclcpp std_msgs geometry_msgs nav_msgs sensor_msgs visualization_msgs tf2 tf2_ros tf2_geometry_msgs message_filters cv_bridge pcl_conversions pcl_ros legbot_runtime)
target_link_libraries(scan_go2_cmd_adapter scan_motion_core "${typesupport}" ${PCL_LIBRARIES} ${OpenCV_LIBRARIES})
install(TARGETS scan_planner_node scan_go2_cmd_adapter DESTINATION lib/${PROJECT_NAME})
install(FILES third_party/ruckig/LICENSE third_party/ruckig/UPSTREAM.txt
  DESTINATION share/${PROJECT_NAME}/third_party/ruckig)
install(PROGRAMS tools/keypoint_recorder_ros2.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME scan_keypoint_recorder)
install(PROGRAMS tools/local_recovery_owner.py DESTINATION lib/${PROJECT_NAME} RENAME local_recovery_owner)
include(CTest)
if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME scan_ego_local_recovery_owner COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_local_recovery_owner_ros.py)
  set_tests_properties(scan_ego_local_recovery_owner PROPERTIES TIMEOUT 50 RUN_SERIAL TRUE)
  add_test(NAME scan_arrival_keep_rl COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_arrival_keep_rl_ros.py $<TARGET_FILE:scan_go2_cmd_adapter>)
  set_tests_properties(scan_arrival_keep_rl PROPERTIES TIMEOUT 65 RUN_SERIAL TRUE)
  add_executable(scan_unified_motion_test test/test_unified_motion.cpp)
  target_link_libraries(scan_unified_motion_test scan_motion_core)
  target_compile_options(scan_unified_motion_test PRIVATE -UNDEBUG)
  add_test(NAME scan_unified_motion COMMAND scan_unified_motion_test)
  add_test(NAME scan_motion_progress_ros COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_motion_progress_ros.py $<TARGET_FILE:scan_go2_cmd_adapter>)
  set_tests_properties(scan_motion_progress_ros PROPERTIES TIMEOUT 100 RUN_SERIAL TRUE)
  add_executable(scan_normal_stop_test test/test_normal_stop.cpp)
  target_compile_options(scan_normal_stop_test PRIVATE -UNDEBUG)
  add_test(NAME scan_normal_stop COMMAND scan_normal_stop_test)
  add_test(NAME scan_normal_stop_ros COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_normal_stop_ros.py $<TARGET_FILE:scan_go2_cmd_adapter>)
  set_tests_properties(scan_normal_stop_ros PROPERTIES TIMEOUT 55 RUN_SERIAL TRUE)
  add_executable(scan_trajectory_sampling_test test/test_trajectory_sampling.cpp)
  target_compile_options(scan_trajectory_sampling_test PRIVATE -UNDEBUG)
  add_test(NAME scan_trajectory_sampling COMMAND scan_trajectory_sampling_test)
  add_test(NAME scan_replan_lifecycle COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_replan_lifecycle_ros.py
    $<TARGET_FILE:scan_planner_node>)
  set_tests_properties(scan_replan_lifecycle PROPERTIES TIMEOUT 90 RUN_SERIAL TRUE)
  add_executable(scan_arrival_speed_test test/test_arrival_speed.cpp)
  target_compile_options(scan_arrival_speed_test PRIVATE -UNDEBUG)
  add_test(NAME scan_arrival_speed COMMAND scan_arrival_speed_test)
  add_test(NAME scan_adaptive_arrival COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_adaptive_arrival_ros.py
    $<TARGET_FILE:scan_go2_cmd_adapter> $<TARGET_FILE:scan_planner_node>)
  set_tests_properties(scan_adaptive_arrival PROPERTIES TIMEOUT 100 RUN_SERIAL TRUE)
  add_executable(scan_ros2_map_test test/test_ros2_map.cpp
    algorithm/plan_env/src/grid_map.cpp algorithm/plan_env/src/raycast.cpp)
  ament_target_dependencies(scan_ros2_map_test rclcpp std_msgs geometry_msgs nav_msgs
    sensor_msgs visualization_msgs tf2 tf2_ros tf2_geometry_msgs message_filters cv_bridge
    pcl_conversions pcl_ros legbot_runtime)
  target_link_libraries(scan_ros2_map_test ${PCL_LIBRARIES} ${OpenCV_LIBRARIES})
  target_compile_options(scan_ros2_map_test PRIVATE -UNDEBUG)
  foreach(resolution 0.1 0.2)
    add_test(NAME scan_ros2_map_${resolution} COMMAND scan_ros2_map_test --ros-args
      --params-file ${CMAKE_CURRENT_SOURCE_DIR}/../legbot_bringup/config/scan.yaml
      -p grid_map.resolution:=${resolution})
    set_tests_properties(scan_ros2_map_${resolution} PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)
  endforeach()
  add_test(NAME scan_ros2_equivalence COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_ros2_equivalence.py)
  add_test(NAME scan_serial_handoff COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_serial_handoff_ros.py $<TARGET_FILE:scan_go2_cmd_adapter>)
  set_tests_properties(scan_serial_handoff PROPERTIES TIMEOUT 40 RUN_SERIAL TRUE)
  foreach(mode controller chain raw_path nearby)
    add_test(NAME scan_ros2_${mode} COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/test_ros2_completion_ros.py
      $<TARGET_FILE:scan_go2_cmd_adapter> $<TARGET_FILE:scan_planner_node> ${mode})
    set_tests_properties(scan_ros2_${mode} PROPERTIES TIMEOUT 45 RUN_SERIAL TRUE)
  endforeach()
  add_test(NAME scan_completion_consumer COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_completion_consumer_ros.py
    $<TARGET_FILE:scan_go2_cmd_adapter> $<TARGET_FILE:scan_planner_node> consumer)
  set_tests_properties(scan_completion_consumer PROPERTIES TIMEOUT 35 RUN_SERIAL TRUE)
  # Task extensions only; retired prediction/retiming/preview features are not built.
  add_test(NAME scan_local_escape COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_local_escape_ros.py $<TARGET_FILE:scan_planner_node>)
  set_tests_properties(scan_local_escape PROPERTIES TIMEOUT 40 RUN_SERIAL TRUE)
  add_test(NAME scan_execution_gateway COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_observation_owner_ros.py
    $<TARGET_FILE:scan_planner_node> $<TARGET_FILE:scan_go2_cmd_adapter> --coordinator --hierarchical)
  set_tests_properties(scan_execution_gateway PROPERTIES TIMEOUT 100 RUN_SERIAL TRUE)
endif()

ament_package()
