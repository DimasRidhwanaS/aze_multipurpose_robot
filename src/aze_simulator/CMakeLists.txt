cmake_minimum_required(VERSION 3.8)
project(aze_simulator)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
