cmake_minimum_required(VERSION 2.8.3)
project(robo2_mobile)
set(CMAKE_CXX_STANDARD 17)

## Find catkin and any catkin packages
find_package(Eigen3 REQUIRED)
find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  nav_msgs
  sensor_msgs
  tf
  geometry_msgs
  message_runtime
)

## Declare ROS messages and services
#add_message_files(FILES)
#add_service_files(FILES)

## Generate added messages and services
generate_messages(DEPENDENCIES std_msgs geometry_msgs)

## Declare a catkin package
catkin_package(
  CATKIN_DEPENDS
    roscpp
    rospy
    std_msgs
    nav_msgs
    sensor_msgs
    tf
    geometry_msgs
    message_runtime
)

## Build follower
include_directories(
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

#––– C++ nodes –––#
add_executable(random_walker src/random_walker.cpp)
target_compile_features(random_walker PUBLIC cxx_std_17)
target_link_libraries(random_walker ${catkin_LIBRARIES})
#add_dependencies(random_walker robo2_mobile_generate_messages_cpp)
add_dependencies(random_walker ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_executable(true_odom_repub src/true_odom_repub.cpp)
target_compile_features(true_odom_repub PUBLIC cxx_std_17)
target_link_libraries(true_odom_repub ${catkin_LIBRARIES})
add_dependencies(true_odom_repub ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

##––– install Python scripts –––##
 catkin_install_python(PROGRAMS scripts/ekf_localization.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
 )
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
  FILES_MATCHING PATTERN "*.launch")

