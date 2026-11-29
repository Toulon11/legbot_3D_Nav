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
rosidl_generate_interfaces(${PROJECT_NAME} "msg/Bspline.msg" "msg/DataDisp.msg" "msg/GoalRequest.msg" DEPENDENCIES std_msgs geometry_msgs builtin_interfaces)
rosidl_get_typesupport_target(typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
include_directories(algorithm/plan_manage/include algorithm/plan_env/include algorithm/path_searching/include algorithm/bspline_opt/include algorithm/traj_utils/include ${EIGEN3_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})
add_executable(scan_planner_node algorithm/plan_manage/src/scan_planner_node.cpp algorithm/plan_manage/src/scan_replan_fsm.cpp algorithm/plan_manage/src/planner_manager.cpp algorithm/plan_env/src/grid_map.cpp algorithm/plan_env/src/raycast.cpp algorithm/path_searching/src/dyn_a_star.cpp algorithm/bspline_opt/src/uniform_bspline.cpp algorithm/bspline_opt/src/bspline_optimizer.cpp algorithm/bspline_opt/src/gradient_descent_optimizer.cpp algorithm/traj_utils/src/planning_visualization.cpp algorithm/traj_utils/src/polynomial_traj.cpp)
ament_target_dependencies(scan_planner_node rclcpp std_msgs geometry_msgs nav_msgs sensor_msgs visualization_msgs tf2 tf2_ros tf2_geometry_msgs message_filters cv_bridge pcl_conversions pcl_ros legbot_runtime)
target_link_libraries(scan_planner_node "${typesupport}" ${PCL_LIBRARIES} ${OpenCV_LIBRARIES})
add_executable(scan_go2_cmd_adapter algorithm/plan_manage/src/go2_cmd_adapter.cpp algorithm/bspline_opt/src/uniform_bspline.cpp)
ament_target_dependencies(scan_go2_cmd_adapter rclcpp std_msgs geometry_msgs nav_msgs sensor_msgs visualization_msgs tf2 tf2_ros tf2_geometry_msgs message_filters cv_bridge pcl_conversions pcl_ros legbot_runtime)
target_link_libraries(scan_go2_cmd_adapter "${typesupport}" ${PCL_LIBRARIES} ${OpenCV_LIBRARIES})
install(TARGETS scan_planner_node scan_go2_cmd_adapter DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS tools/keypoint_recorder_ros2.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME scan_keypoint_recorder)
include(CTest)
if(BUILD_TESTING)
  add_executable(scan_terminal_approach_test test/test_terminal_approach.cpp)
  target_compile_options(scan_terminal_approach_test PRIVATE -UNDEBUG)
  add_test(NAME scan_terminal_approach COMMAND scan_terminal_approach_test)
  add_executable(scan_reference_progress_test test/test_reference_progress.cpp)
  target_compile_options(scan_reference_progress_test PRIVATE -UNDEBUG)
  add_test(NAME scan_reference_progress COMMAND scan_reference_progress_test)
  add_executable(scan_voxel_clearance_test test/test_voxel_clearance.cpp
    algorithm/plan_env/src/grid_map.cpp algorithm/plan_env/src/raycast.cpp)
  ament_target_dependencies(scan_voxel_clearance_test rclcpp std_msgs geometry_msgs nav_msgs
    sensor_msgs visualization_msgs tf2 tf2_ros tf2_geometry_msgs message_filters cv_bridge
    pcl_conversions pcl_ros legbot_runtime)
  target_link_libraries(scan_voxel_clearance_test ${PCL_LIBRARIES} ${OpenCV_LIBRARIES})
  target_compile_options(scan_voxel_clearance_test PRIVATE -UNDEBUG)
  add_test(NAME scan_voxel_clearance COMMAND scan_voxel_clearance_test)
  add_executable(scan_bounded_sampling_test test/test_bounded_sampling.cpp)
  add_test(NAME scan_bounded_sampling COMMAND scan_bounded_sampling_test)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME scan_first_trajectory_wait COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_plan_wait_ros.py $<TARGET_FILE:scan_go2_cmd_adapter>)
  set_tests_properties(scan_first_trajectory_wait PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)
  add_test(NAME scan_go2_terminal_control COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_go2_terminal_ros.py $<TARGET_FILE:scan_go2_cmd_adapter>)
  set_tests_properties(scan_go2_terminal_control PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE)
  add_test(NAME scan_terminal_tracking_lag COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_go2_terminal_ros.py $<TARGET_FILE:scan_go2_cmd_adapter> --motion-profile)
  set_tests_properties(scan_terminal_tracking_lag PROPERTIES TIMEOUT 45 RUN_SERIAL TRUE)
  add_test(NAME scan_stair_terminal_tracking_lag COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_go2_terminal_ros.py $<TARGET_FILE:scan_go2_cmd_adapter> --motion-profile --stair-scale)
  set_tests_properties(scan_stair_terminal_tracking_lag PROPERTIES TIMEOUT 45 RUN_SERIAL TRUE)
  add_test(NAME scan_goal_tolerance COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_goal_tolerance_ros.py
    $<TARGET_FILE:scan_go2_cmd_adapter> $<TARGET_FILE:scan_planner_node>)
  set_tests_properties(scan_goal_tolerance PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE)
  add_test(NAME scan_near_goal_arrival COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_near_goal_ros.py
    $<TARGET_FILE:scan_go2_cmd_adapter> $<TARGET_FILE:scan_planner_node>)
  set_tests_properties(scan_near_goal_arrival PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE)
  add_test(NAME scan_terminal_planner_lag COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_near_goal_ros.py
    $<TARGET_FILE:scan_go2_cmd_adapter> $<TARGET_FILE:scan_planner_node> --terminal-motion)
  set_tests_properties(scan_terminal_planner_lag PROPERTIES TIMEOUT 45 RUN_SERIAL TRUE)
  add_test(NAME scan_initialization_budget COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_near_goal_ros.py
    $<TARGET_FILE:scan_go2_cmd_adapter> $<TARGET_FILE:scan_planner_node> --init-budget)
  set_tests_properties(scan_initialization_budget PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)
  add_test(NAME scan_execution_failure_clear COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_near_goal_ros.py
    $<TARGET_FILE:scan_go2_cmd_adapter> $<TARGET_FILE:scan_planner_node> --failure-clear)
  set_tests_properties(scan_execution_failure_clear PROPERTIES TIMEOUT 35 RUN_SERIAL TRUE)
endif()
ament_package()
