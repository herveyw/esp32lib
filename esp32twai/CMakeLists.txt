#
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Hervey Wilson
#

set(SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/src/twai.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/twaireceiver.cpp
)

idf_component_register(SRCS ${SOURCES}
    INCLUDE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}/include
    REQUIRES esp_driver_twai esp_driver_gpio esp32sys
)
