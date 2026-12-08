cmake_minimum_required(VERSION 3.8)
project(meu_robo_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Dependências de compilação. O pacote não tem código C++; elas existem
# para que o colcon ordene a compilação e o ament instale os recursos.
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_state_publisher REQUIRED)
find_package(gazebo_ros REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# Instala o pacote Python meu_robo_description, para que o nó de missão
# consiga importar o planejador e o espelho de estado da prova.
ament_python_install_package(${PROJECT_NAME})

ament_package()

# Recursos usados pelos launches (instalados em share/meu_robo_description).
install(DIRECTORY urdf launch config worlds docs maps
  DESTINATION share/${PROJECT_NAME}
)

# Nós Python, instalados como executáveis do pacote (ros2 run ...).
install(PROGRAMS meu_robo_description/pose_control_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME pose_control_node
)

install(PROGRAMS meu_robo_description/trajectory_eight_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME trajectory_eight_node
)

install(PROGRAMS meu_robo_description/sensor_prep_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME sensor_prep_node
)

install(PROGRAMS meu_robo_description/gt_odom_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME gt_odom_node
)

install(PROGRAMS meu_robo_description/mission_bt_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME mission_bt
)
