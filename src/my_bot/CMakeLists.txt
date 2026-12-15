cmake_minimum_required(VERSION 3.8)
project(my_bot)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY description launch worlds config
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/warehouse_inspector.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
