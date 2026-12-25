cmake_minimum_required(VERSION 2.8.3)
project(diff_planner)

set(CMAKE_BUILD_TYPE "Release")
ADD_COMPILE_OPTIONS(-std=c++11 )
ADD_COMPILE_OPTIONS(-std=c++14 )
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

find_package(Eigen3 REQUIRED)
find_package(PCL 1.7 REQUIRED)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  quadrotor_msgs
  plan_env
  path_searching
  traj_opt
  traj_utils
  corridor_gen
  message_generation
  cv_bridge
)

add_service_files(FILES YawInPlace.srv)
generate_messages()

# catkin_package(CATKIN_DEPENDS message_runtime)
catkin_package(
 INCLUDE_DIRS include
 CATKIN_DEPENDS plan_env path_searching traj_opt traj_utils corridor_gen message_runtime
#  DEPENDS system_lib
)

include_directories(
  include
  SYSTEM
  ${catkin_INCLUDE_DIRS} ${PROJECT_SOURCE_DIR}/include
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
)


add_executable(diff_planner_node
  src/diff_planner_node.cpp 
  src/diff_replan_fsm.cpp
  src/planner_manager.cpp
  src/yaw_planner.cpp
  )
add_dependencies(diff_planner_node ${catkin_EXPORTED_TARGETS} ${${PROJECT_NAME}_EXPORTED_TARGETS} traj_utils_generate_messages_cpp)
target_link_libraries(diff_planner_node 
  ${catkin_LIBRARIES}
  )

add_executable(traj_server src/traj_server.cpp)
add_dependencies(traj_server ${catkin_EXPORTED_TARGETS} traj_utils_generate_messages_cpp)
target_link_libraries(traj_server ${catkin_LIBRARIES})

add_executable(trajectory_visualizer
  src/trajectory_visualizer.cpp
)
add_dependencies(trajectory_visualizer ${catkin_EXPORTED_TARGETS} traj_utils_generate_messages_cpp)
target_link_libraries(trajectory_visualizer ${catkin_LIBRARIES})
# add_dependencies(traj_server ${${PROJECT_NAME}_EXPORTED_TARGETS})
# add_executable(monitor_node src/monitor_node.cpp)
# target_link_libraries(monitor_node ${catkin_LIBRARIES})

#############
## Install ##
#############

install(TARGETS
  diff_planner_node
  traj_server
  trajectory_visualizer
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/
  DESTINATION ${CATKIN_GLOBAL_INCLUDE_DESTINATION}
  FILES_MATCHING
    PATTERN "*.h"
    PATTERN "*.hpp"
)

install(DIRECTORY docs
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(PROGRAMS scripts/run_trajectory_visualizer.sh
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)


if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  catkin_add_gtest(path_process_test test/path_process_test.cpp)
  if(TARGET path_process_test)
    target_link_libraries(path_process_test ${catkin_LIBRARIES})
  endif()
  catkin_add_gtest(yaw_planner_test test/yaw_planner_test.cpp src/yaw_planner.cpp)
  if(TARGET yaw_planner_test)
    target_link_libraries(yaw_planner_test ${catkin_LIBRARIES})
  endif()
  add_rostest(test/yaw_in_place.test)
  add_rostest_gtest(yaw_fsm_test test/yaw_fsm.test test/yaw_fsm_test.cpp
    src/diff_replan_fsm.cpp src/planner_manager.cpp src/yaw_planner.cpp)
  if(TARGET yaw_fsm_test)
    add_dependencies(yaw_fsm_test ${catkin_EXPORTED_TARGETS} ${${PROJECT_NAME}_EXPORTED_TARGETS})
    target_compile_options(yaw_fsm_test PRIVATE -O0 -g0)
    target_link_libraries(yaw_fsm_test ${catkin_LIBRARIES})
  endif()
endif()
