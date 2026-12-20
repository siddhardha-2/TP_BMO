cmake_minimum_required(VERSION 3.16)
project(tpbmo_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY models worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
