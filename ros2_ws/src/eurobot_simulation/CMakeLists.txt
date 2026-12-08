cmake_minimum_required(VERSION 3.8)
project(eurobot_simulation)

find_package(ament_cmake REQUIRED)
find_package(ignition-gazebo6 REQUIRED)
find_package(ignition-plugin1 REQUIRED COMPONENTS register)
find_package(ignition-transport11 REQUIRED)

add_library(excalibots_guarded_actuators SHARED src/guarded_actuators.cc)
target_compile_features(excalibots_guarded_actuators PUBLIC cxx_std_17)
target_link_libraries(excalibots_guarded_actuators PRIVATE
  ignition-gazebo6::ignition-gazebo6
  ignition-plugin1::register
  ignition-transport11::core
)
install(TARGETS excalibots_guarded_actuators LIBRARY DESTINATION lib)

install(DIRECTORY launch worlds
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/wait_for_gazebo_service.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
