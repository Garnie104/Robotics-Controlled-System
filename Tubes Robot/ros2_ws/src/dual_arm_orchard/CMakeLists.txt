cmake_minimum_required(VERSION 3.8)
project(dual_arm_orchard)

find_package(ament_cmake REQUIRED)

install(FILES
  model.config
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  materials
  meshes
  urdf
  worlds
  results
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/orchard_core.py
  scripts/astar_nav.py
  scripts/dual_arm_ik.py
  scripts/fsm_logger.py
  scripts/sim_kinematic_bridge.py
  scripts/dynamic_obstacle_manager.py
  scripts/path_visualizer.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
