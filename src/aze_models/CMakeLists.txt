cmake_minimum_required(VERSION 3.8)
project(aze_models)

find_package(ament_cmake REQUIRED)

# Everything is data (xacro, meshes, launch, rviz): install the folders as-is to share/aze_models
install(DIRECTORY base attachment sensors urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
