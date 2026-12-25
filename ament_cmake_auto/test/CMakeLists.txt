# The producer and consumer configure in separate CMake processes.
# Pass cache settings alongside the toolchain file. Forwarding the default
# CMAKE_SYSTEM_NAME would make native builds look like cross builds.
set(build_options "")
foreach(setting IN ITEMS
    CMAKE_TOOLCHAIN_FILE CMAKE_MAKE_PROGRAM CMAKE_PREFIX_PATH CMAKE_STAGING_PREFIX
    CMAKE_SYSTEM_NAME CMAKE_SYSTEM_VERSION CMAKE_SYSTEM_PROCESSOR CMAKE_SYSROOT
    CMAKE_C_COMPILER CMAKE_C_FLAGS)
  get_property(in_cache CACHE "${setting}" PROPERTY TYPE SET)
  if(in_cache)
    # Keep lists such as the compiler and its required options in one argument.
    string(REPLACE ";" "$<SEMICOLON>" value "${${setting}}")
    list(APPEND build_options "-D${setting}=${value}")
  endif()
endforeach()
if(CMAKE_CONFIGURATION_TYPES)
  list(APPEND build_options "-DCMAKE_CONFIGURATION_TYPES=$<CONFIG>")
endif()

foreach(mode IN ITEMS default targets objects custom namespace migration
    module executables executables_exports relocated)
  set(prefix "${CMAKE_CURRENT_BINARY_DIR}/${mode}/install")
  # Like a Yocto build, install into a staging prefix that is moved away
  # before any consumer runs.
  set(producer_prefix "${prefix}")
  if(mode STREQUAL "relocated")
    set(producer_prefix "${CMAKE_CURRENT_BINARY_DIR}/${mode}/relocation_staging")
  endif()
  foreach(stage IN ITEMS producer consumer)
    set(test_command "")
    set(stage_prefix "${prefix}")
    if(stage STREQUAL "producer")
      set(stage_prefix "${producer_prefix}")
    elseif(NOT CMAKE_CROSSCOMPILING)
      set(test_command --test-command "${prefix}/bin/consumer${CMAKE_EXECUTABLE_SUFFIX}")
    endif()
    ament_add_test(${mode}_${stage}
      COMMAND "${CMAKE_CTEST_COMMAND}"
        --build-and-test "${CMAKE_CURRENT_SOURCE_DIR}/${stage}"
          "${CMAKE_CURRENT_BINARY_DIR}/${mode}/${stage}"
        --build-generator "${CMAKE_GENERATOR}"
        --build-target install
        --build-config "$<CONFIG>"
        --build-options
          ${build_options}
          "-Dtest_install_prefix=${stage_prefix}"
          "-Dmode=${mode}"
          "-DBUILD_TESTING=OFF"
        ${test_command}
      GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  endforeach()
  set_tests_properties(${mode}_producer PROPERTIES FIXTURES_SETUP ${mode})
  set_tests_properties(${mode}_consumer PROPERTIES FIXTURES_REQUIRED ${mode})
  if(NOT producer_prefix STREQUAL prefix)
    ament_add_test(${mode}_move
      COMMAND "${CMAKE_COMMAND}"
        "-Dsource=${producer_prefix}"
        "-Ddestination=${prefix}"
        -P "${CMAKE_CURRENT_SOURCE_DIR}/move_prefix.cmake"
      GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
    set_tests_properties(${mode}_move PROPERTIES
      FIXTURES_REQUIRED ${mode}
      FIXTURES_SETUP ${mode}_moved)
    set_tests_properties(${mode}_consumer PROPERTIES
      FIXTURES_REQUIRED "${mode};${mode}_moved")
  endif()
  if(mode MATCHES "^(migration|relocated)$" AND NOT CMAKE_CROSSCOMPILING)
    ament_add_test(${mode}_legacy_consumer
      COMMAND "${prefix}/bin/legacy_consumer${CMAKE_EXECUTABLE_SUFFIX}"
      GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
    set_tests_properties(${mode}_consumer PROPERTIES FIXTURES_SETUP ${mode}_installed)
    set_tests_properties(${mode}_legacy_consumer PROPERTIES FIXTURES_REQUIRED ${mode}_installed)
  endif()
endforeach()
