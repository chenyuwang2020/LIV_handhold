cmake_minimum_required(VERSION 3.8)
project(data_record_ui)

find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/record_ui.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.launch.py")

ament_package()
