#
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Hervey Wilson
#

idf_component_register(SRCS "test_gnss.cpp"
    INCLUDE_DIRS "."
    REQUIRES unity esp32sys esp32gnss
    PRIV_REQUIRES esp_driver_gpio esp_driver_uart esp_timer
)
