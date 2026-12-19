#
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Hervey Wilson
#

# esp32gnss: an ESP-IDF component, and on the host (host/CMakeLists.txt) a library of its portable
# part, for the GoogleTest tests.

# The portable sources: plain C++ with no ESP-IDF, built on the host as well
set(ESP32GNSS_PORTABLE_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/src/fixassembler.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/nmeareader.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/nmeasentence.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/receiverstream.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/skytraqmessage.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/skytraqreader.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/skytraqsetup.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/viewassembler.cpp
)

if(ESP_PLATFORM)
    # Every source, the driver included
    set(SOURCES
        ${ESP32GNSS_PORTABLE_SOURCES}
        ${CMAKE_CURRENT_SOURCE_DIR}/src/gnss.cpp
    )

    # include/ is the public interface; private/ holds headers only the component's own sources use
    idf_component_register(SRCS ${SOURCES}
        INCLUDE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}/include
        PRIV_INCLUDE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}/private
        REQUIRES esp32sys esp_driver_uart esp_driver_gpio
        PRIV_REQUIRES esp_timer log
    )
    return()
endif()

add_library(esp32gnss STATIC ${ESP32GNSS_PORTABLE_SOURCES})
target_include_directories(esp32gnss
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/private)
configure_target_compiler(esp32gnss)
