# The following lines of boilerplate have to be in your project's CMakeLists
# in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.16.0)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)

set(EXTRA_COMPONENT_DIRS ${CMAKE_CURRENT_SOURCE_DIR}/components)

# A second-target configure (e.g. an ESP32-P4 IDE profile) passes its own lock file
# so it never rewrites the esp32s3 dependencies.lock.
if(DEFINED ARCI_DEPENDENCIES_LOCK)
    # Forward slashes: ESP-IDF writes this path into generated CMake, where a Windows
    # backslash (e.g. "C:\Users") would be read as an escape sequence.
    file(TO_CMAKE_PATH "${ARCI_DEPENDENCIES_LOCK}" arci_dependencies_lock)
    idf_build_set_property(DEPENDENCIES_LOCK "${arci_dependencies_lock}")
endif()

project(ARCI)
