foreach(mode IN ITEMS default targets objects custom namespace migration)
  set(prefix "${CMAKE_CURRENT_BINARY_DIR}/${mode}/install")
  foreach(stage IN ITEMS producer consumer)
    set(test_command "")
    if(stage STREQUAL "consumer" AND NOT CMAKE_CROSSCOMPILING)
      set(test_command --test-command "${prefix}/bin/consumer${CMAKE_EXECUTABLE_SUFFIX}")
    endif()
    ament_add_test(${mode}_${stage}
      COMMAND "${CMAKE_CTEST_COMMAND}"
        --build-and-test "${CMAKE_CURRENT_SOURCE_DIR}/${stage}"
          "${CMAKE_CURRENT_BINARY_DIR}/${mode}/${stage}"
        --build-generator "${CMAKE_GENERATOR}"
        --build-target install
        --build-options
          "-DCMAKE_INSTALL_PREFIX=${prefix}"
          "-Dmode=${mode}"
          "-DBUILD_TESTING=OFF"
        ${test_command}
      GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  endforeach()
  set_tests_properties(${mode}_producer PROPERTIES FIXTURES_SETUP ${mode})
  set_tests_properties(${mode}_consumer PROPERTIES FIXTURES_REQUIRED ${mode})
  if(mode STREQUAL "migration" AND NOT CMAKE_CROSSCOMPILING)
    ament_add_test(migration_legacy_consumer
      COMMAND "${prefix}/bin/legacy_consumer${CMAKE_EXECUTABLE_SUFFIX}"
      GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
    set_tests_properties(migration_consumer PROPERTIES FIXTURES_SETUP migration_installed)
    set_tests_properties(migration_legacy_consumer PROPERTIES FIXTURES_REQUIRED migration_installed)
  endif()
endforeach()
