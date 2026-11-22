cmake_minimum_required(VERSION 3.20)
project(a320_physics LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

add_compile_options(-Wall -Wextra -Wpedantic)

file(GLOB_RECURSE A320_SOURCES CONFIGURE_DEPENDS
     "${CMAKE_CURRENT_SOURCE_DIR}/flight_dynamics/src/*.cpp"
     "${CMAKE_CURRENT_SOURCE_DIR}/aerodynamics/src/*.cpp"
     "${CMAKE_CURRENT_SOURCE_DIR}/engines/src/*.cpp"
     "${CMAKE_CURRENT_SOURCE_DIR}/ground_physics/src/*.cpp"
     "${CMAKE_CURRENT_SOURCE_DIR}/atmosphere/src/*.cpp")

add_library(a320_physics STATIC ${A320_SOURCES})
target_include_directories(a320_physics PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_include_directories(a320_physics PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/flight_dynamics/include"
  "${CMAKE_CURRENT_SOURCE_DIR}/aerodynamics/include"
  "${CMAKE_CURRENT_SOURCE_DIR}/engines/include"
  "${CMAKE_CURRENT_SOURCE_DIR}/ground_physics/include"
  "${CMAKE_CURRENT_SOURCE_DIR}/atmosphere/include")

# Native C++ unit tests (built only when requested).
option(A320_BUILD_CPP_TESTS "Build C++ flight-model tests" OFF)
if(A320_BUILD_CPP_TESTS)
  enable_testing()
  file(GLOB A320_TEST_SOURCES CONFIGURE_DEPENDS
       "${CMAKE_CURRENT_SOURCE_DIR}/tests/*.cpp")
  foreach(test_src ${A320_TEST_SOURCES})
    get_filename_component(test_name ${test_src} NAME_WE)
    add_executable(${test_name} ${test_src})
    target_link_libraries(${test_name} PRIVATE a320_physics)
    add_test(NAME ${test_name} COMMAND ${test_name})
  endforeach()
endif()
