#
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Hervey Wilson
#

idf_component_register(SRCS "test_gap.cpp" "test_gattserver.cpp" "test_host.cpp" "test_peripheral.cpp"
    INCLUDE_DIRS "."
    REQUIRES unity esp32ble
    PRIV_REQUIRES esp_timer
)
