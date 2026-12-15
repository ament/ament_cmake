cmake_minimum_required(VERSION 3.12)
project(auto_producer C)

set(ament_cmake_auto_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../cmake")
include(../../ament_cmake_auto-extras.cmake)

# A package can use this variable for its own purposes.
set(auto_producer_TARGETS unrelated)
ament_auto_add_library(headers INTERFACE)
target_compile_definitions(headers INTERFACE FROM_HEADERS)
ament_auto_add_library(answer STATIC answer.c)

if(mode STREQUAL "targets")
  ament_auto_package(EXPORT_LIBRARY_TARGETS)
else()
  ament_auto_package()
endif()
