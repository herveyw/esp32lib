#
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Hervey Wilson
#

# The following lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/version.cmake)

# Unit test app for the components in this repository. Started from the ESP-IDF
# VS Code extension's unity-app template.
#
# To test another component: add its directory to EXTRA_COMPONENT_DIRS and its
# name to TEST_COMPONENTS. Directories are listed individually so components
# needing sdkconfig options (e.g. esp32ble needs NimBLE, turned on in
# sdkconfig.defaults) are not pulled in by accident.
set(EXTRA_COMPONENT_DIRS
    "../esp32sys"
    "../esp32twai"
    "../esp32ble"
    "../esp32gnss"
)

set(TEST_COMPONENTS "esp32sys" "esp32twai" "esp32ble" "esp32gnss")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(esp32lib_test_app)
