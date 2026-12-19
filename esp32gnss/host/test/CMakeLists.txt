#
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Hervey Wilson
#

#
# Host tests for esp32gnss's portable part. Built from the top-level CMakeLists.txt.
#
project(test_esp32gnss VERSION 0.1.0)

# Reconfigure final output directory
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/Binaries/test)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/Binaries/test/lib)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/Binaries/test/archive)

set(TEST_OUTPUT_DIRECTORY ${CMAKE_RUNTIME_OUTPUT_DIRECTORY}/output)
file(MAKE_DIRECTORY ${TEST_OUTPUT_DIRECTORY})

# Source files
set(SOURCE_ROOT ${PROJECT_SOURCE_DIR})
include(sources.cmake)

add_executable(${PROJECT_NAME} ${SOURCES})

# Compiler (AddressSanitizer in Debug and RelWithDebInfo)
configure_target_compiler(${PROJECT_NAME})

# Linker
set(USES_GTEST ON)
configure_target_dependencies(${PROJECT_NAME})
target_link_libraries(${PROJECT_NAME} PRIVATE esp32gnss)

# The tests exercise the parser directly, so they see the component's private headers too
target_include_directories(${PROJECT_NAME} PRIVATE ${CMAKE_SOURCE_DIR}/../private)

# Add to tests
gtest_discover_tests(
    ${PROJECT_NAME}
    TEST_PREFIX "${PROJECT_NAME}."
    WORKING_DIRECTORY ${CMAKE_RUNTIME_OUTPUT_DIRECTORY}
    XML_OUTPUT_DIR ${TEST_OUTPUT_DIRECTORY}/${PROJECT_NAME}
    PROPERTIES LABELS "UnitTest;${PROJECT_NAME}")
