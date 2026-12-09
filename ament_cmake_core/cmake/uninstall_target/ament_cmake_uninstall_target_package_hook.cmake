# Copyright 2015 Open Source Robotics Foundation, Inc.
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

# Create the uninstall target when ament_package() is called, instead of
# as a side effect of find_package(ament_cmake_core), so that non-ament
# projects which only depend on an ament package do not get an
# "uninstall" target defined for them.
if(AMENT_CMAKE_UNINSTALL_TARGET AND NOT TARGET ${PROJECT_NAME}_uninstall)
  if(NOT AMENT_CMAKE_UNINSTALL_TARGET_UNINSTALL_SCRIPT)
    set(AMENT_CMAKE_UNINSTALL_TARGET_UNINSTALL_SCRIPT
      "${CMAKE_CURRENT_BINARY_DIR}/ament_cmake_uninstall_target/ament_cmake_uninstall_target.cmake")
  endif()

  # create the install script from the template
  # ament_cmake_core/uninstall_target/ament_cmake_uninstall_target.cmake.in
  configure_file(
    "${ament_cmake_core_DIR}/uninstall_target/ament_cmake_uninstall_target.cmake.in"
    "${AMENT_CMAKE_UNINSTALL_TARGET_UNINSTALL_SCRIPT}"
    @ONLY
  )

  # append custom uninstall code registered before ament_package() was
  # called (e.g. by the symlink install extras during find_package())
  get_property(_ament_cmake_uninstall_target_custom_code GLOBAL PROPERTY
    "_AMENT_CMAKE_UNINSTALL_TARGET_CUSTOM_CODE_${PROJECT_NAME}")
  if(_ament_cmake_uninstall_target_custom_code)
    file(APPEND "${AMENT_CMAKE_UNINSTALL_TARGET_UNINSTALL_SCRIPT}"
      "${_ament_cmake_uninstall_target_custom_code}")
  endif()
  set_property(GLOBAL PROPERTY
    "_AMENT_CMAKE_UNINSTALL_TARGET_SCRIPT_GENERATED_${PROJECT_NAME}" TRUE)

  if(NOT TARGET uninstall)
    add_custom_target(uninstall)
  endif()

  # register uninstall target to run generated CMake script
  add_custom_target(${PROJECT_NAME}_uninstall
    COMMAND ${CMAKE_COMMAND} -P "${AMENT_CMAKE_UNINSTALL_TARGET_UNINSTALL_SCRIPT}")
  add_dependencies(uninstall ${PROJECT_NAME}_uninstall)
endif()
