cmake_minimum_required(VERSION 3.16)
project(mocap_base)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Marker.msg"
  "msg/MarkerList.msg"
  DEPENDENCIES geometry_msgs std_msgs
)

add_library(mocap_kalman_filter src/KalmanFilter.cpp)
target_compile_features(mocap_kalman_filter PUBLIC cxx_std_17)
target_include_directories(mocap_kalman_filter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(mocap_kalman_filter Eigen3::Eigen)

add_library(mocap_base_driver src/MoCapDriverBase.cpp)
target_compile_features(mocap_base_driver PUBLIC cxx_std_17)
target_include_directories(mocap_base_driver PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(mocap_base_driver geometry_msgs nav_msgs rclcpp tf2_ros)
target_link_libraries(mocap_base_driver mocap_kalman_filter Eigen3::Eigen)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(mocap_base_driver "${cpp_typesupport_target}")

install(DIRECTORY include/ DESTINATION include)
install(TARGETS mocap_kalman_filter mocap_base_driver
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include)

ament_export_include_directories(include)
ament_export_libraries(mocap_kalman_filter mocap_base_driver)
ament_export_dependencies(Eigen3 geometry_msgs nav_msgs rclcpp rosidl_default_runtime std_msgs tf2_ros)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
