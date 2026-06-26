cmake_minimum_required(VERSION 3.8)
project(competition_world)

# 查找依赖
find_package(ament_cmake REQUIRED)

# 安装目录
install(DIRECTORY
  launch
  worlds
  models
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
