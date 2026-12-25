cmake_minimum_required(VERSION 2.8.3)
project(corridor_gen)

set(CMAKE_BUILD_TYPE "Release")
add_compile_options(-std=c++14)
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

find_package(catkin REQUIRED COMPONENTS
  roscpp
  plan_env
)

find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES corridor_gen
  CATKIN_DEPENDS roscpp plan_env
)

include_directories(
  include
  SYSTEM
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${OpenCV_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/../traj_opt/include
)

add_library(corridor_gen
  src/corridor_generator.cpp
  src/ciri.cpp
  src/polytope.cpp
  src/ellipsoid.cpp
  src/geometry_utils_corridor.cpp
  src/sdlp.cpp
  src/mvie.cpp
)

target_link_libraries(corridor_gen
  ${catkin_LIBRARIES}
)

#############
## Install ##
#############

install(TARGETS corridor_gen
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/
  DESTINATION ${CATKIN_GLOBAL_INCLUDE_DESTINATION}
  FILES_MATCHING
    PATTERN "*.h"
    PATTERN "*.hpp"
)
