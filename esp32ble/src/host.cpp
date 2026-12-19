/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include "esp32ble/host.h"

#include "core.h"

namespace esp32ble
{
Host& Host::get_instance()
{
    static Host host;
    return host;
}

bool Host::is_started() const
{
    return Core::get_instance().is_started();
}

bool Host::is_synced() const
{
    return Core::get_instance().is_synced();
}

esp_err_t Host::start( const Configuration& configuration )
{
    return Core::get_instance().start( configuration, Owner::Application, {} );
}

esp_err_t Host::stop()
{
    return Core::get_instance().stop( Owner::Application );
}

} // namespace esp32ble
