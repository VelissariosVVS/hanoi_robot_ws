cmake_minimum_required(VERSION 3.16)
project(hanoi_moveit_config)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/hanoi_scene.py DESTINATION lib/${PROJECT_NAME})

ament_package()
