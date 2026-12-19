#
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Hervey Wilson
#

set(SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/src/task.cpp
)

idf_component_register(SRCS ${SOURCES}
    INCLUDE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}/include
    REQUIRES cppcore freertos
)
