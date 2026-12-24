cmake_minimum_required(VERSION 3.8)
project(aze_simulator)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch methods
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS methods/mujoco/scripts/mujoco_model.py
  methods/mujoco/scripts/leg_demo.py
  methods/mujoco/scripts/drop_objects.py
  methods/mujoco/scripts/start_low.py
  methods/gazebo/scripts/world_to_map.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
