cmake_minimum_required(VERSION 3.0.2)
project(arm_3dof_pkg)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  sensor_msgs
  message_generation
)

## Custom message and service
add_message_files(
  FILES
  ArmStatus.msg
)

add_service_files(
  FILES
  MoveToPose.srv
)

generate_messages(
  DEPENDENCIES
  std_msgs
  sensor_msgs
)

catkin_package(
  CATKIN_DEPENDS rospy std_msgs sensor_msgs message_runtime
)

include_directories(${catkin_INCLUDE_DIRS})

## Install Python scripts (only if they exist, so the build works at any stage).
## The team keeps the ROS nodes in scripts/ at the repository root as well as
## optionally in the package itself, so pick up both locations.
file(GLOB ARM_PY_SCRIPTS
  ${CMAKE_CURRENT_SOURCE_DIR}/scripts/*.py
  ${CMAKE_CURRENT_SOURCE_DIR}/../scripts/*.py
)
if(ARM_PY_SCRIPTS)
  catkin_install_python(
    PROGRAMS ${ARM_PY_SCRIPTS}
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  )
endif()

## Install launch / config / urdf folders (only if they exist)
foreach(dir launch config urdf)
  if(IS_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/${dir})
    install(DIRECTORY ${dir}/ DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/${dir})
  endif()
endforeach()
