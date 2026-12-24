cmake_minimum_required(VERSION 3.8)
project(aze_core_localization_2d)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch methods
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
