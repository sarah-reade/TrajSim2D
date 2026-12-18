cmake_minimum_required(VERSION 3.8)
project(trajsim2d_ros)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclpy REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(adhesion_safe_motion_planning QUIET)

if(adhesion_safe_motion_planning_FOUND)
  add_executable(evaluate_adhesion src/evaluate_adhesion.cpp)
  target_compile_features(evaluate_adhesion PRIVATE cxx_std_17)
  target_link_libraries(evaluate_adhesion PRIVATE adhesion_safe_motion_planning::adhesion_safe_motion_planning)
  install(TARGETS evaluate_adhesion DESTINATION lib/${PROJECT_NAME})
endif()

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/Simulation.action"
  "action/MoveitRequest.action"
  "srv/RestartMoveit.srv"
  DEPENDENCIES moveit_msgs
)

# rosidl generates the Python package directory with the same name as this
# package. Install the node module into that directory instead of invoking
# ament_python_install_package, whose package-name filter would exclude it.
install(FILES
  ${PROJECT_NAME}/adhesion.py
  ${PROJECT_NAME}/auto_node.py
  ${PROJECT_NAME}/moveit_defaults.py
  ${PROJECT_NAME}/moveit_launch.py
  ${PROJECT_NAME}/moveit_node.py
  ${PROJECT_NAME}/moveit_scene.py
  ${PROJECT_NAME}/node.py
  ${PROJECT_NAME}/trajectory.py
  ${PROJECT_NAME}/direct_trajectory_test_node.py
  DESTINATION ${PYTHON_INSTALL_DIR}/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/auto_node
  scripts/moveit_launch_node
  scripts/trajsim2d_moveit_node
  scripts/trajsim2d_node
  scripts/direct_trajectory_test_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)
install(FILES config/motion_planners.yaml ../example_environments/genes.yaml
  DESTINATION share/${PROJECT_NAME}/config
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
