cmake_minimum_required(VERSION 3.8)
project(rviz_textured_sphere)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_AUTOMOC ON)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_default_plugins REQUIRED)
find_package(rviz_rendering REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)
# List Q_OBJECT headers explicitly so CMake's AUTOMOC always generates their
# meta-object/vtable code (it does not reliably discover .hpp includes).
add_library(rviz_textured_sphere SHARED
  src/sphere_display.cpp
  src/panorama_panel.cpp
  include/rviz_textured_sphere/sphere_display.h
  include/rviz_textured_sphere/panorama_panel.hpp)
target_include_directories(rviz_textured_sphere PUBLIC include)
ament_target_dependencies(rviz_textured_sphere rclcpp sensor_msgs cv_bridge pluginlib rviz_common rviz_default_plugins rviz_rendering ament_index_cpp)
target_link_libraries(rviz_textured_sphere Qt5::Widgets)
pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)
install(TARGETS rviz_textured_sphere ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY ogre_media rviz_cfg launch DESTINATION share/${PROJECT_NAME} PATTERN "*.launch" EXCLUDE)
ament_package()
