cmake_minimum_required(VERSION 3.16)
project(aze_balance_controller LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
set(DEPS controller_interface hardware_interface pluginlib rclcpp rclcpp_lifecycle realtime_tools
         geometry_msgs std_msgs std_srvs)
foreach(dep ${DEPS})
  find_package(${dep} REQUIRED)
endforeach()

add_library(aze_balance_controller SHARED
  src/balance_controller.cpp
  src/laws/law_factory.cpp
  src/laws/pid_law.cpp
)
target_compile_features(aze_balance_controller PUBLIC cxx_std_17)
target_include_directories(aze_balance_controller PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
ament_target_dependencies(aze_balance_controller PUBLIC ${DEPS})

pluginlib_export_plugin_description_file(controller_interface aze_balance_controller.xml)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS aze_balance_controller EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/balance_test.py scripts/tuner.py scripts/plot.py DESTINATION lib/${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${DEPS})
ament_package()
