cmake_minimum_required(VERSION 3.8...3.25)
project(linorobot2_navigation)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Python helpers used by the launch files (Nav2 parameter layers)
ament_python_install_package(${PROJECT_NAME})

install(
  DIRECTORY launch rviz config maps
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
