#
# Copyright (c) 2026, Hervey Wilson
# SPDX-License-Identifier: MIT-0
#
# Part of cmake_scripts. See LICENSE.md in that repository for the full license text.
#

include_guard(GLOBAL)

# Base URL of the git server that hosts cmake_scripts and the other shared repositories, used
# here and by configure_shared_library(). In order of precedence:
#   1. -DGIT_URL_SHARED=<url> on the command line, a preset, or a parent project's value
#   2. The GIT_URL_SHARED environment variable
#   3. The default below
# The value is cached at the first configure, so changing the environment variable later needs
# a fresh build directory (or -DGIT_URL_SHARED=<url>).
set(_git_url_shared_default "https://github.com/herveyw")

if(NOT "$ENV{GIT_URL_SHARED}" STREQUAL "")
    set(_git_url_shared_default "$ENV{GIT_URL_SHARED}")
endif()

set(GIT_URL_SHARED "${_git_url_shared_default}"
    CACHE STRING "Base URL of the git server that hosts cmake_scripts and other shared repositories")
unset(_git_url_shared_default)

# Set up the CMake shared scripts: if a parent project or the command line has already set
# CMAKE_SCRIPTS_DIR, use that; else use a peer directory; else fetch them.
if(DEFINED CMAKE_SCRIPTS_DIR)
    # Already on CMAKE_MODULE_PATH when a parent project set it, but not when it was given on
    # the command line
    if(NOT "${CMAKE_SCRIPTS_DIR}" IN_LIST CMAKE_MODULE_PATH)
        list(APPEND CMAKE_MODULE_PATH "${CMAKE_SCRIPTS_DIR}")
    endif()

    return()
endif()

if(EXISTS "${PROJECT_SOURCE_DIR}/../cmake_scripts")
    set(CMAKE_SCRIPTS_DIR "${PROJECT_SOURCE_DIR}/../cmake_scripts")
else()
    include(FetchContent)
    FetchContent_Declare(cmake_scripts
        GIT_REPOSITORY ${GIT_URL_SHARED}/cmake_scripts
        GIT_TAG main
        GIT_SHALLOW TRUE
        SOURCE_DIR ${CMAKE_BINARY_DIR}/_deps/cmake_scripts
        BINARY_DIR ${CMAKE_BINARY_DIR}/_deps/cmake_scripts
        # Points at a folder that doesn't exist, so add_subdirectory() never runs on the scripts
        SOURCE_SUBDIR no_cmake_project)
    FetchContent_MakeAvailable(cmake_scripts)
    set(CMAKE_SCRIPTS_DIR "${CMAKE_BINARY_DIR}/_deps/cmake_scripts")
endif()

list(APPEND CMAKE_MODULE_PATH "${CMAKE_SCRIPTS_DIR}")
