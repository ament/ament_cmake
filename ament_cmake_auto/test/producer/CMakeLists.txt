cmake_minimum_required(VERSION 3.12)
project(auto_producer C)

set(ament_cmake_auto_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../cmake")
include(../../ament_cmake_auto-extras.cmake)

# A package can use this variable for its own purposes.
set(auto_producer_TARGETS unrelated)
ament_auto_add_library(headers INTERFACE)
target_compile_definitions(headers INTERFACE FROM_HEADERS)
if(mode STREQUAL "objects")
  ament_auto_add_library(answer OBJECT answer.c)
else()
  ament_auto_add_library(answer STATIC answer.c)
endif()

if(mode STREQUAL "default")
  ament_auto_package()
elseif(mode STREQUAL "custom")
  # A package can use ament_auto_add_library() with its own header layout.
  install(DIRECTORY include/ DESTINATION include)
  install(TARGETS headers answer EXPORT producerTargets
    ARCHIVE DESTINATION lib
    INCLUDES DESTINATION include)
  ament_export_targets(producerTargets)
  ament_package()
else()
  if(mode STREQUAL "namespace")
    add_library(extra INTERFACE)
    install(TARGETS extra EXPORT ${PROJECT_NAME}Targets)
    ament_export_targets(${PROJECT_NAME}Targets NAMESPACE vendor::)
  elseif(mode STREQUAL "migration")
    ament_export_libraries(answer)
  endif()
  ament_auto_package(EXPORT_LIBRARY_TARGETS)
endif()
