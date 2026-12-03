cmake_minimum_required(VERSION 3.8)
project(mvs_ros_driver)

find_package(ament_cmake REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

set(MVS_ROOT "/opt/MVS" CACHE PATH "Hikrobot MVS SDK root")
find_path(MVS_INCLUDE_DIR NAMES MvCameraControl.h
  HINTS "${MVS_ROOT}/include" REQUIRED)
find_library(MVS_CAMERA_LIBRARY NAMES MvCameraControl
  HINTS "${MVS_ROOT}/lib/64" "${MVS_ROOT}/lib/aarch64" "${MVS_ROOT}/lib" REQUIRED)
get_filename_component(MVS_LIBRARY_DIR "${MVS_CAMERA_LIBRARY}" DIRECTORY)

add_executable(grabImgWithTrigger src/grab_trigger.cpp)
target_compile_features(grabImgWithTrigger PRIVATE cxx_std_17)
target_include_directories(grabImgWithTrigger PRIVATE ${MVS_INCLUDE_DIR})
target_link_libraries(grabImgWithTrigger ${OpenCV_LIBS} ${MVS_CAMERA_LIBRARY})
ament_target_dependencies(grabImgWithTrigger cv_bridge rclcpp sensor_msgs std_msgs)
set_target_properties(grabImgWithTrigger PROPERTIES INSTALL_RPATH "${MVS_LIBRARY_DIR}")

install(TARGETS grabImgWithTrigger DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.launch.py")

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env/mvs_sdk.dsv.in")
ament_package()
