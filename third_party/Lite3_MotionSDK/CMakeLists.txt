cmake_minimum_required(VERSION 2.8.3)
project(Lite_motion)

SET(BUILD_PLATFORM "x86" CACHE STRING "select build cpu type")
if (BUILD_PLATFORM STREQUAL arm)
  message("this is arm platform")
  SET(CMAKE_C_COMPILER "aarch64-linux-gnu-gcc")
  SET(CMAKE_CXX_COMPILER "aarch64-linux-gnu-g++") 
else()
  message("this is x86 platform")
endif()

set(CMAKE_BUILD_TYPE Release)
add_definitions(-w) # warning ignore
set(CMAKE_CXX_FLAGS "-std=c++11 ${CMAKE_CXX_FLAGS}")  # Fixed typo: CAMKE -> CMAKE

# Collect source files from src directory
aux_source_directory(./src/ SRC_LIST)

# Include directories
include_directories(
  ./include/
  ./include/common/
  ./lib/eigen3
)

# Link directories
link_directories(
  ./lib/
)

# Add the executable with all source files
add_executable(${PROJECT_NAME} 
  main.cpp
  ./include/receiver_simulation.cpp  # File nằm trong include
  ${SRC_LIST}
)

# Link libraries based on platform
if (BUILD_PLATFORM STREQUAL arm)
  target_link_libraries(${PROJECT_NAME} libdeeprobotics_legged_sdk_aarch64.so)
else()
  target_link_libraries(${PROJECT_NAME} libdeeprobotics_legged_sdk_x86_64.so)
endif()

target_link_libraries(${PROJECT_NAME} -lpthread -lm -lrt -ldl -lstdc++)