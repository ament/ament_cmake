# Copyright 2014 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

#[[[
# Export information, install files and targets, execute the
# extension point ``ament_auto_package`` and invoke
# ``ament_package()``.
#
# :param EXPORT_LIBRARY_TARGETS: export libraries, including interface
#   libraries, as CMake targets instead of exporting library names.
#   The namespace defaults to ``${PROJECT_NAME}::`` and follows any earlier
#   call to ``ament_export_targets()``. The ``${PROJECT_NAME}AutoTargets``
#   export set is reserved for this option. Consumers can link the imported
#   targets directly or use ``${PROJECT_NAME}_TARGETS``.
#   Libraries linked by ``ament_auto_add_library()`` are transitive.
#   Declare their packages with ``<depend>`` or both ``<build_depend>``
#   and ``<build_export_depend>`` in package.xml. If a dependency is found
#   separately, export it under its CMake name before calling this macro,
#   for example ``ament_export_dependencies(Eigen3)`` for ``eigen``.
#   Earlier manual export sets must not include or depend on these targets.
#   MODULE libraries cannot be linked by downstream packages.
#   On a clean symlink install, CMake copies exported libraries.
# :type EXPORT_LIBRARY_TARGETS: option
# :param INSTALL_TO_PATH: if set, install executables to `bin` so that
#   they are available on the `PATH`.
#   By default they are being installed into `lib/${PROJECT_NAME}`.
#   It is currently not possible to install some executable into `bin`
#   and some into `lib/${PROJECT_NAME}`.
#   Libraries are not affected by this option.
#   They are always installed into `lib` and `dll`s into `bin`.
# :type INSTALL_TO_PATH: option
# :param INSTALL_TO_SHARE: a list of directories to be installed to the
#   package's share directory
# :type INSTALL_TO_SHARE: list of strings
# :param USE_SCOPED_HEADER_INSTALL_DIR: deprecated after Jazzy
# :type USE_SCOPED_HEADER_INSTALL_DIR: option
# :param ARGN: any other arguments are passed through to ament_package()
# :type ARGN: list of strings
#
# Export all found build dependencies which are also run
# dependencies.
# If the package has an include directory install all recursively
# found header files (ending in h, hh, hpp, hxx) and export the
# include directory.
# Export and install all library targets and install all executable
# targets.
#
# **Migrating to target exports**
#
# With ``EXPORT_LIBRARY_TARGETS``, the package's own libraries no longer
# appear in ``<package>_LIBRARIES`` by default. If some consumers still
# use that variable, export the static or shared libraries they need
# by name as well. Here ``auto_producer`` exports ``answer`` both ways.
#
# .. code-block:: cmake
#
#    ament_auto_add_library(answer STATIC answer.c)
#    ament_export_libraries(answer)
#    ament_auto_package(EXPORT_LIBRARY_TARGETS)
#
# This installs ``answer`` once. Existing consumers can keep using
# ``auto_producer_LIBRARIES``. To switch an executable named ``app`` to
# the target, use ``target_link_libraries(app PRIVATE auto_producer::answer)``.
# Once all consumers have switched, remove ``ament_export_libraries(answer)`` to
# skip the extra library lookup during ``find_package(auto_producer)``.
#
#]]
# @public

macro(ament_auto_package)
  cmake_parse_arguments(_ARG_AMENT_AUTO_PACKAGE
    "INSTALL_TO_PATH;EXPORT_LIBRARY_TARGETS;USE_SCOPED_HEADER_INSTALL_DIR"
    ""
    "INSTALL_TO_SHARE"
    ${ARGN})
  # passing all unparsed arguments to ament_package()

  # export all found build dependencies which are also run dependencies
  set(_run_depends
    ${${PROJECT_NAME}_BUILD_EXPORT_DEPENDS}
    ${${PROJECT_NAME}_BUILDTOOL_EXPORT_DEPENDS}
    ${${PROJECT_NAME}_EXEC_DEPENDS})
  foreach(_dep
      ${${PROJECT_NAME}_FOUND_BUILD_DEPENDS}
      ${${PROJECT_NAME}_FOUND_BUILDTOOL_DEPENDS})
    if(_dep IN_LIST _run_depends)
      ament_export_dependencies("${_dep}")
    endif()
  endforeach()

  # export and install include directory of this package if it has one
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/include")
    ament_export_include_directories("include/${PROJECT_NAME}")
    install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
    if(_ARG_AMENT_AUTO_PACKAGE_EXPORT_LIBRARY_TARGETS)
      foreach(library_name ${${PROJECT_NAME}_LIBRARIES})
        target_include_directories(${library_name} BEFORE INTERFACE
          "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
      endforeach()
    endif()
  endif()

  # export and install all libraries
  if(NOT "${${PROJECT_NAME}_LIBRARIES}" STREQUAL "")
    set(without_interfaces "")
    foreach(library_name ${${PROJECT_NAME}_LIBRARIES})
      get_target_property(library_type ${library_name} TYPE)
      if(_ARG_AMENT_AUTO_PACKAGE_EXPORT_LIBRARY_TARGETS AND library_type STREQUAL "MODULE_LIBRARY")
        message(FATAL_ERROR "EXPORT_LIBRARY_TARGETS requires linkable libraries, "
          "but '${library_name}' is a MODULE library")
      endif()
      if(NOT "${library_type}" STREQUAL "INTERFACE_LIBRARY")
        list(APPEND without_interfaces ${library_name})
      endif()
    endforeach()

    if(_ARG_AMENT_AUTO_PACKAGE_EXPORT_LIBRARY_TARGETS)
      if("${PROJECT_NAME}AutoTargets" IN_LIST _AMENT_CMAKE_EXPORT_TARGETS)
        message(FATAL_ERROR "EXPORT_LIBRARY_TARGETS reserves the export set "
          "'${PROJECT_NAME}AutoTargets'. Use a different name for manual exports.")
      endif()
      install(
        TARGETS ${${PROJECT_NAME}_LIBRARIES}
        EXPORT ${PROJECT_NAME}AutoTargets
        OBJECTS DESTINATION lib/${PROJECT_NAME}
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
      )
      set(_auto_export_options "")
      if(NOT "${without_interfaces}" STREQUAL "")
        list(APPEND _auto_export_options HAS_LIBRARY_TARGET)
      endif()
      # ament_export_targets() applies the last namespace to every export set.
      if(DEFINED _AMENT_CMAKE_EXPORT_TARGETS_NAMESPACE)
        list(APPEND _auto_export_options NAMESPACE "${_AMENT_CMAKE_EXPORT_TARGETS_NAMESPACE}")
      endif()
      ament_export_targets(${PROJECT_NAME}AutoTargets ${_auto_export_options})
    else()
      ament_export_libraries(${without_interfaces})
      install(
        TARGETS ${without_interfaces}
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
      )
    endif()
  endif()

  # install all executables
  if(NOT ${PROJECT_NAME}_EXECUTABLES STREQUAL "")
    if(_ARG_AMENT_AUTO_PACKAGE_INSTALL_TO_PATH)
      set(_destination "bin")
    else()
      set(_destination "lib/${PROJECT_NAME}")
    endif()
    install(
      TARGETS ${${PROJECT_NAME}_EXECUTABLES}
      DESTINATION ${_destination}
    )
  endif()

  # install directories to share
  foreach(_dir ${_ARG_AMENT_AUTO_PACKAGE_INSTALL_TO_SHARE})
    install(
      DIRECTORY "${_dir}"
      DESTINATION "share/${PROJECT_NAME}"
    )
  endforeach()

  ament_execute_extensions(ament_auto_package)

  ament_package(${_ARG_AMENT_AUTO_PACKAGE_UNPARSED_ARGUMENTS})
endmacro()
