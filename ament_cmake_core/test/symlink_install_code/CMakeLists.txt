cmake_minimum_required(VERSION 3.12)
project(test_symlink_install_code NONE)

include("${CMAKE_CURRENT_LIST_DIR}/../../cmake/symlink_install/install.cmake")

install(CODE "")
install(CODE "" COMPONENT empty)
install(CODE [[message(STATUS "a;b")]] COMPONENT script)
