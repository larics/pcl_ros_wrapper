cmake_minimum_required(VERSION 3.8)
project(pcl_ros_wrapper)

# NOTE: The following three lines are needed to force compile PCL with -std=c++17 see
# issue https://github.com/PointCloudLibrary/pcl/issues/2686
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(DEPENDENCIES rclcpp pcl_conversions sensor_msgs std_msgs)
find_package(ament_cmake REQUIRED)
foreach(dependency IN LISTS DEPENDENCIES)
  find_package(${dependency} REQUIRED)
endforeach()
find_package(PCL 1.7 REQUIRED COMPONENTS common io kdtree search filters features
                                         sample_consensus segmentation registration)

# LIBRARIES
# Only what is ported to ROS 2 Jazzy
# Not built yet: src/common/surface.cpp, src/filters/upsampling.cpp, examples/, nodes/.

add_library(common_wrapper SHARED src/common/general.cpp)
add_library(segmentation_wrapper SHARED src/segmentation/sac.cpp)
add_library(registration_wrapper SHARED src/registration/icp.cpp)
set(LIBRARIES common_wrapper segmentation_wrapper registration_wrapper)

foreach(library IN LISTS LIBRARIES)
  target_include_directories(${library} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
  target_include_directories(${library} SYSTEM PUBLIC ${PCL_INCLUDE_DIRS})
  target_link_libraries(${library} ${PCL_LIBRARIES})
  ament_target_dependencies(${library} ${DEPENDENCIES})
endforeach()

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${LIBRARIES}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${DEPENDENCIES} PCL)

ament_package()
