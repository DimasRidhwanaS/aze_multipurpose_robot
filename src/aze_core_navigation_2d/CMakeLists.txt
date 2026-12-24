cmake_minimum_required(VERSION 3.8)
project(aze_core_navigation_2d)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch methods routes
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/patrol.py DESTINATION lib/${PROJECT_NAME})

ament_package()
