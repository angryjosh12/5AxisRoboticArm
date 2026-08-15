cmake_minimum_required(VERSION 3.5)
project(complete_5axis_arm)

find_package(ament_cmake REQUIRED)

# Install package assets for runtime access
install(DIRECTORY config meshes urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()