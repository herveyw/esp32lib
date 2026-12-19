#
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Hervey Wilson
#
# The host build: the portable part of esp32gnss (the NMEA parser) as a library, and its GoogleTest tests. ESP-IDF
# doesn't use this file: applications and test_app add the esp32gnss directory (this one's parent) as the component.
#

if(ESP_PLATFORM)
    message(FATAL_ERROR "This is esp32gnss's host build. Add the esp32gnss directory (this one's parent) as an ESP-IDF component, not host/.")
endif()

cmake_minimum_required(VERSION 4.4.5)
cmake_policy(SET CMP0135 NEW)
project(esp32gnss VERSION 0.2.0)

# Configure shared CMake scripts (cmake_scripts, as cppcore does)
list(PREPEND CMAKE_MODULE_PATH ${PROJECT_SOURCE_DIR}/cmake)
include(ConfigureBootstrap)
include(ConfigureBuild)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_COMPILE_WARNING_AS_ERROR ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# The component is this directory's parent: add it with an explicit binary directory
add_subdirectory(${PROJECT_SOURCE_DIR}/.. ${CMAKE_CURRENT_BINARY_DIR}/esp32gnss)

# Tests build by default only when this is the top-level project
if(PROJECT_IS_TOP_LEVEL)
    # include(CTest) rather than enable_testing(), as cppcore does: CMake Tools runs ctest in dashboard mode
    set_property(GLOBAL PROPERTY CTEST_TARGETS_ADDED 1)
    include(CTest)

    if(BUILD_TESTING)
        add_subdirectory(test)
    endif()
endif()
