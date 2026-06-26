cmake_minimum_required(VERSION 3.8)
project(factory_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf rviz launch meshes scripts sdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
