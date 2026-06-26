cmake_minimum_required(VERSION 3.8)
project(factory_navigation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config maps launch scripts
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/static_map_publisher.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
