cmake_minimum_required(VERSION 3.16)
project(rviz_bag_navigator)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rosbag2_compression REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(rosbag2_interfaces REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(rcpputils REQUIRED)
find_package(rmw REQUIRED)
find_package(rosidl_runtime_cpp REQUIRED)
find_package(rosidl_typesupport_introspection_cpp REQUIRED)
# Bags whose .db3 was packed with plain `xz` after recording (see decompressedCopy)
find_package(LibLZMA REQUIRED)

# Use the same Qt major version that rviz_common was built with
# (Qt5 on Humble/Jazzy; newer distros may move to Qt6).
if(TARGET Qt6::Widgets)
  set(BAGNAV_QT_MAJOR 6)
elseif(TARGET Qt5::Widgets)
  set(BAGNAV_QT_MAJOR 5)
else()
  find_package(QT NAMES Qt5 Qt6 REQUIRED COMPONENTS Widgets)
  set(BAGNAV_QT_MAJOR ${QT_VERSION_MAJOR})
endif()
find_package(Qt${BAGNAV_QT_MAJOR} REQUIRED COMPONENTS Widgets)
message(STATUS "rviz_bag_navigator: building against Qt${BAGNAV_QT_MAJOR}")

set(CMAKE_AUTOMOC ON)

add_library(${PROJECT_NAME} SHARED
  include/rviz_bag_navigator/bag_navigator_panel.hpp
  include/rviz_bag_navigator/message_formatter.hpp
  include/rviz_bag_navigator/message_view.hpp
  include/rviz_bag_navigator/search.hpp
  include/rviz_bag_navigator/map_plot.hpp
  include/rviz_bag_navigator/time_display.hpp
  src/bag_navigator_panel.cpp
  src/message_formatter.cpp
  src/message_view.cpp
  src/search.cpp
  src/map_plot.cpp
  src/time_display.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
# Modern CMake targets (ament_target_dependencies is deprecated in newer distros)
target_link_libraries(${PROJECT_NAME}
  rclcpp::rclcpp
  rviz_common::rviz_common
  pluginlib::pluginlib
  rosbag2_compression::rosbag2_compression
  rosbag2_cpp::rosbag2_cpp
  rosbag2_storage::rosbag2_storage
  ${rosbag2_interfaces_TARGETS}
  ${rosgraph_msgs_TARGETS}
  tf2::tf2
  ${tf2_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
  Qt${BAGNAV_QT_MAJOR}::Widgets
  LibLZMA::LibLZMA
)
# Exported CMake targets where the distro provides them, include dirs otherwise
foreach(dep rcpputils rmw rosidl_runtime_cpp rosidl_typesupport_introspection_cpp)
  if(TARGET ${dep}::${dep})
    target_link_libraries(${PROJECT_NAME} ${dep}::${dep})
  else()
    target_include_directories(${PROJECT_NAME} PRIVATE ${${dep}_INCLUDE_DIRS})
    target_link_libraries(${PROJECT_NAME} ${${dep}_LIBRARIES})
  endif()
endforeach()

pluginlib_export_plugin_description_file(rviz_common plugins_description.xml)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(rclcpp rviz_common pluginlib rosbag2_compression rosbag2_cpp rosbag2_storage
  rosbag2_interfaces rosgraph_msgs tf2 tf2_msgs geometry_msgs nav_msgs visualization_msgs rcpputils rmw rosidl_runtime_cpp
  rosidl_typesupport_introspection_cpp)
ament_package()
