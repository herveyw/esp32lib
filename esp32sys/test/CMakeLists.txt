#
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Hervey Wilson
#

idf_component_register(SRCS "test_eventdispatcher.cpp" "test_queue.cpp" "test_mutex.cpp" "test_task.cpp" "test_timeout.cpp"
    INCLUDE_DIRS "."
    REQUIRES unity esp32sys
    PRIV_REQUIRES esp_driver_gptimer esp_timer
)
