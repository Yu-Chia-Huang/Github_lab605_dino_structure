cmake_minimum_required(VERSION 3.0.2)
project(hotspot_disinfection)

add_compile_options(-std=c++14)

find_package(Eigen3 3.1.0 REQUIRED)
find_package(octomap REQUIRED)
find_package(OpenCV 4.2.0 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io visualization features search kdtree surface)
find_package(catkin REQUIRED COMPONENTS
  cv_bridge
  image_transport
  roscpp
  rospy
  sensor_msgs
  geometry_msgs
  message_filters
  tf
  tf2
  std_msgs
)

if(NOT OpenCV_FOUND)
  message(FATAL_ERROR "OpenCV 4.2 not found.")
endif()

message(STATUS "OPENCV VERSION: ${OpenCV_VERSION}")

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS
    cv_bridge
    image_transport
    roscpp
    rospy
    sensor_msgs
    geometry_msgs
    message_filters
    tf
    tf2
    std_msgs
  DEPENDS OpenCV PCL
)

set(GUROBI_DIR "/home/wei/gurobi1201/linux64")
set(GUROBI_INCLUDE_DIRS "${GUROBI_DIR}/include")
set(GUROBI_LIBRARIES "${GUROBI_DIR}/lib/libgurobi120.so" "${GUROBI_DIR}/lib/libgurobi_c++.so")

include_directories(
  include
  ${PROJECT_SOURCE_DIR}
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${GUROBI_INCLUDE_DIRS}
)

link_directories(${PCL_LIBRARY_DIRS})

add_executable(hotspot_disinfection_node
  src/System.cc
  src/OctoMap.cc
  src/DepthPreprocessing.cc
  src/UVPathPlanning.cc
)

target_link_libraries(hotspot_disinfection_node
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
  ${OpenCV_LIBS}
  ${OCTOMAP_LIBRARIES}
  ${Open3D_LIBRARIES}
  /home/wei/gurobi1201/linux64/lib/libgurobi_c++.so
  /home/wei/gurobi1201/linux64/lib/libgurobi120.so
)
