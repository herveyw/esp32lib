#
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Hervey Wilson
#

# Requires NimBLE: CONFIG_BT_ENABLED=y and CONFIG_BT_NIMBLE_ENABLED=y in sdkconfig.

set(SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/src/core.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/gap.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/gattserver.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/host.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/peripheral.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/types.cpp
)

idf_component_register(SRCS ${SOURCES}
    INCLUDE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}/include
    PRIV_INCLUDE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}/private
    REQUIRES bt
    PRIV_REQUIRES esp32sys
)
