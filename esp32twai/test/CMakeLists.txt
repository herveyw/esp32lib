#
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Hervey Wilson
#

idf_component_register(SRCS "test_twai.cpp" "test_twaiacceptfilter.cpp" "test_twaireceiver.cpp"
    INCLUDE_DIRS "."
    REQUIRES unity esp32sys esp32twai
)
