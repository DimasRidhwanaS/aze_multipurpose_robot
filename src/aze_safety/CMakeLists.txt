cmake_minimum_required(VERSION 3.8)
project(aze_safety)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)
install(PROGRAMS scripts/safety_gate.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
