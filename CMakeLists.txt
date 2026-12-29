cmake_minimum_required(VERSION 3.16)
project(rigid_body_physics_engine LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(BUILD_VIEWER "Build the OpenGL viewer" ON)
option(BUILD_TESTS  "Build the tests" ON)
option(BUILD_BENCH "Build the benchmark" ON)

add_subdirectory(engine)

if(BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()

if(BUILD_BENCH)
  add_subdirectory(bench)
endif()

if(BUILD_VIEWER)
  add_subdirectory(viewer)
endif()
