cmake_minimum_required(VERSION 3.8)
project(eurobot_arena)

find_package(ament_cmake REQUIRED)

install(DIRECTORY assets config models
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
