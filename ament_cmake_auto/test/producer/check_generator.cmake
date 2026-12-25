if(NOT TARGET auto_producer::answer OR NOT TARGET auto_producer::generator OR
    NOT auto_producer_EXECUTABLE_TARGETS STREQUAL "auto_producer::generator")
  message(FATAL_ERROR "Expected library and generator targets before the package's post files")
endif()
