cmake_minimum_required(VERSION 3.12)
project(auto_producer C)

set(ament_cmake_auto_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../cmake")
include(../../ament_cmake_auto-extras.cmake)

# Find dependencies in the toolchain's staging prefix before changing it.
if(DEFINED test_install_prefix)
  set(CMAKE_INSTALL_PREFIX "${test_install_prefix}")
  set(CMAKE_STAGING_PREFIX "${test_install_prefix}")
endif()

# A package can use these variables for its own purposes.
set(auto_producer_TARGETS unrelated)
set(auto_producer_EXPORTED_EXECUTABLES unrelated)
ament_auto_add_library(headers INTERFACE)
target_compile_definitions(headers INTERFACE FROM_HEADERS)
if(mode STREQUAL "objects")
  ament_auto_add_library(answer OBJECT answer.c)
else()
  ament_auto_add_library(answer STATIC answer.c)
endif()

if(mode STREQUAL "default")
  ament_auto_add_executable(tool tool.c)
elseif(mode MATCHES "^(executables.*|relocated|namespace)$")
  # A code generator for downstream packages and a tool that stays private.
  ament_auto_add_executable(generator EXPORT generator.c)
  ament_auto_add_executable(tool tool.c)
  if(mode STREQUAL "executables")
    set_target_properties(generator PROPERTIES EXPORT_NAME codegen)
  elseif(mode STREQUAL "executables_exports")
    # links the exported libraries, so it must load after them
    set_target_properties(generator PROPERTIES ENABLE_EXPORTS ON)
  elseif(mode STREQUAL "relocated")
    # usage requirements that would leak the prefix into the export
    set_target_properties(generator PROPERTIES
      INTERFACE_INCLUDE_DIRECTORIES "${CMAKE_INSTALL_PREFIX}/include"
      INTERFACE_LINK_DIRECTORIES "${CMAKE_INSTALL_PREFIX}/lib"
      INTERFACE_SOURCES "${CMAKE_INSTALL_PREFIX}/include/${PROJECT_NAME}/answer.h")
  endif()
endif()

if(mode STREQUAL "module")
  # A plugin is installed but cannot be linked, so it is not an exported target.
  ament_auto_add_library(plugin MODULE answer.c)
endif()

if(mode STREQUAL "executables_exports")
  list(APPEND ${PROJECT_NAME}_CONFIG_EXTRAS_POST "check_generator.cmake")
  ament_auto_package(INSTALL_TO_PATH)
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
  endif()
  ament_auto_package()
endif()
