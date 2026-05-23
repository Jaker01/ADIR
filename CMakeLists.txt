cmake_minimum_required(VERSION 3.8)
project(solucion_robot)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)

# --- Instala los directorios de recursos ---
install(DIRECTORY
  urdf
  meshes
  launch
  worlds
  rviz
  config
  DESTINATION share/${PROJECT_NAME}
)

# --- Instala los nodos Python como ejecutables ---
install(PROGRAMS
  scripts/svg_to_waypoints.py
  scripts/drawing_controller.py
  scripts/rviz_simulator.py
  scripts/odom_fusion.py
  scripts/scan_to_range.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
