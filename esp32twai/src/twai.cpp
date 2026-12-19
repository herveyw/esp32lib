/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include <algorithm>
#include <atomic>
#include <cinttypes>
#include <cstring>

#include "esp_log.h"

#include "esp32twai/twai.h"

static const char* TAG = "esp32twai";

namespace esp32twai
{
bool Twai::on_error( twai_node_handle_t handle, const twai_error_event_data_t* edata, void* user_ctx )
{
    return false;
}

bool Twai::on_receive( twai_node_handle_t handle, const twai_rx_done_event_data_t* edata, void* user_ctx )
{
    TwaiMessage  message;
    twai_frame_t frame;

    // To receive, the frame buffers must be set up
    frame.buffer     = message.buffer;
    frame.buffer_len = message.buffer_len;

    if ( ::twai_node_receive_from_isr( handle, &frame ) == ESP_OK )
    {
        // The accept filter, in software: the original ESP32's one hardware
        // mask filter can't express a list of IDs
        Twai* self = static_cast<Twai*>( user_ctx );

        // The lock keeps the filter and sink stable while they are used:
        // disabling the node doesn't wait for this ISR if it runs on the
        // other core
        taskENTER_CRITICAL_ISR( &self->_isr_lock );

        if ( self->_accept_filter.accepts( frame.header.id ) )
        {
            // On receive, buffer_len reflects the DLC, not the buffer's size
            message.header     = frame.header;
            message.buffer_len = std::min<size_t>( ::twaifd_dlc2len( frame.header.dlc ), sizeof( message.buffer ) );

            // post() requests any task switch itself; a refused frame
            // (sink full) is counted by the sink, if it counts
            if ( auto* sink = self->_sink.load() )
                sink->post( message );
        }

        taskEXIT_CRITICAL_ISR( &self->_isr_lock );
    }

    return false;
}

bool Twai::on_transmit( twai_node_handle_t handle, const twai_tx_done_event_data_t* edata, void* user_ctx )
{
    // Called for a frame that failed too: either way the driver is done with it
    static_cast<Twai*>( user_ctx )->release_tx_slot( edata->done_tx_frame );

    return false;
}

Twai::TxSlot* Twai::acquire_tx_slot()
{
    TxSlot* slot = nullptr;

    taskENTER_CRITICAL( &_isr_lock );

    if ( _tx_free != 0 )
    {
        const uint32_t index = __builtin_ctz( _tx_free );

        _tx_free &= ~( 1u << index );
        slot = &_tx_slots[index];
    }

    taskEXIT_CRITICAL( &_isr_lock );

    return slot;
}

esp_err_t Twai::delete_node()
{
    // The driver deletes only a disabled node. Disable it whatever the
    // state: a failed enable can leave a node the driver counts as enabled.
    // ESP_ERR_INVALID_STATE means it is already disabled, or really bus-off,
    // which the driver counts the same; either way it can be deleted.
    esp_err_t result = ::twai_node_disable( _handle );

    if ( result != ESP_OK && result != ESP_ERR_INVALID_STATE )
        ESP_LOGE( TAG, "Twai Failed to disable node: %s", ::esp_err_to_name( result ) );

    // Unhook this object first: on a node that is really bus-off the
    // disable above leaves the interrupt enabled, and if the delete below
    // fails, the interrupt stays allocated. Without callbacks it can't reach
    // this object after it is destroyed. Allowed once the driver counts the
    // node as disabled, which bus-off also is.
    const twai_event_callbacks_t no_callbacks = {};
    ::twai_node_register_event_callbacks( _handle, &no_callbacks, nullptr );

    // Deleting frees the driver's interrupt, which waits for an ISR running
    // on the other core to finish.
    //
    // A failed delete is final: in ESP-IDF 6.1 it fails part way through,
    // after the pins, HAL and clock are released, so retrying would release
    // them again. The handle is dropped either way.
    if ( ( result = ::twai_node_delete( _handle ) ) != ESP_OK )
        ESP_LOGE( TAG, "Twai Failed to delete node: %s", ::esp_err_to_name( result ) );

    _handle = nullptr;

    return result;
}

esp_err_t Twai::pause()
{
    ESP_LOGI( TAG, "Twai pause..." );

    if ( _state != State::Running )
    {
        ESP_LOGE( TAG, "Twai Not running" );
        return ESP_ERR_INVALID_STATE;
    }

    // The node, its configuration and the sink all stay; only the
    // controller and its interrupt stop
    esp_err_t result = ::twai_node_disable( _handle );

    if ( result == ESP_OK )
        _state = State::Paused;
    else
        ESP_LOGE( TAG, "Twai pause failed: %s", ::esp_err_to_name( result ) );

    return result;
}

void Twai::print_can_info() const
{
    if ( _state == State::Stopped )
    {
        ESP_LOGI( TAG, "Twai Stopped: no node" );
        return;
    }

    twai_node_status_t status;
    twai_node_record_t record;

    if ( ::twai_node_get_info( _handle, &status, &record ) == ESP_OK )
    {
        ESP_LOGI( TAG, "Twai CAN Status Information (%s):", ( _state == State::Paused ) ? "paused" : "running" );
        ESP_LOGI( TAG, "Twai Controller State:  %d", status.state );
        ESP_LOGI( TAG, "Twai Bus Error Counter: %" PRIu32, record.bus_err_num );
        ESP_LOGI( TAG, "Twai TX Error Counter:  %u", status.tx_error_count );
        ESP_LOGI( TAG, "Twai RX Error Counter:  %u", status.rx_error_count );
    }
}

void Twai::release_tx_slot( const twai_frame_t* frame )
{
    const bool in_isr = ::xPortInIsrContext();

    if ( in_isr )
        taskENTER_CRITICAL_ISR( &_isr_lock );
    else
        taskENTER_CRITICAL( &_isr_lock );

    for ( uint32_t i = 0; i < TxSlotCount; i++ )
    {
        if ( frame == &_tx_slots[i].frame )
        {
            _tx_free |= 1u << i;
            break;
        }
    }

    if ( in_isr )
        taskEXIT_CRITICAL_ISR( &_isr_lock );
    else
        taskEXIT_CRITICAL( &_isr_lock );
}

esp_err_t Twai::resume()
{
    ESP_LOGI( TAG, "Twai resume..." );

    if ( _state != State::Paused )
    {
        ESP_LOGE( TAG, "Twai Not paused" );
        return ESP_ERR_INVALID_STATE;
    }

    // The driver restarts any transmits that were queued when it paused
    esp_err_t result = ::twai_node_enable( _handle );

    if ( result == ESP_OK )
        _state = State::Running;
    else
        ESP_LOGE( TAG, "Twai resume failed: %s", ::esp_err_to_name( result ) );

    return result;
}

esp_err_t Twai::send( const TwaiMessage& message, uint32_t timeout_ms )
{
    // The driver refuses a disabled node too, but a stopped one has no
    // handle at all
    if ( _state != State::Running )
        return ESP_ERR_INVALID_STATE;

    // The driver keeps the frame, and its data, until the frame is done,
    // which may be after this function returns: they go in a slot that
    // on_transmit() frees
    TxSlot* slot = acquire_tx_slot();

    if ( slot == nullptr )
        return ESP_ERR_NO_MEM;

    const size_t length = message.data_length();

    ::memcpy( slot->data, message.buffer, length );

    slot->frame                   = {};
    slot->frame.header            = message.header;
    slot->frame.buffer            = slot->data;
    slot->frame.buffer_len        = length;
    slot->frame.tx_queue_priority = message.tx_queue_priority;

    const esp_err_t result = ::twai_node_transmit( _handle, &slot->frame, timeout_ms );

    // A frame the driver took is freed by on_transmit(), which may already
    // have run: the slot is not touched again. One it refused is still ours.
    if ( result != ESP_OK )
        release_tx_slot( &slot->frame );

    return result;
}

esp_err_t Twai::set_accept_filter( const TwaiAcceptFilter& filter )
{
    if ( _state == State::Stopped )
    {
        ESP_LOGE( TAG, "Twai Not started" );
        return ESP_ERR_INVALID_STATE;
    }

    if ( !filter.valid() )
    {
        ESP_LOGE( TAG, "Twai Invalid accept filter" );
        return ESP_ERR_INVALID_ARG;
    }

    // The ISR reads the filter under the same lock, so it never sees a
    // half-written one, on either core, and no frames are lost
    taskENTER_CRITICAL( &_isr_lock );
    _accept_filter = filter;
    taskEXIT_CRITICAL( &_isr_lock );

    return ESP_OK;
}

esp_err_t Twai::start( const Configuration& configuration )
{
    ESP_LOGI( TAG, "Twai start..." );

    if ( _state != State::Stopped )
    {
        ESP_LOGE( TAG, "Twai Already started" );
        return ESP_ERR_INVALID_STATE;
    }

    if ( configuration.sink == nullptr )
    {
        ESP_LOGE( TAG, "Twai No sink" );
        return ESP_ERR_INVALID_ARG;
    }

    if ( !configuration.accept_filter.valid() )
    {
        ESP_LOGE( TAG, "Twai Invalid accept filter" );
        return ESP_ERR_INVALID_ARG;
    }

    // Note: Mode::ListenOnly means the controller does NOT acknowledge
    // frames. On a bus with only one other node, that node may fail to send
    // without ACKs; use Mode::Normal or Mode::SelfTest for bench testing.
    //
    // Always zero node_config for compatibility across ESP-IDF versions, and
    // only set the fields we understand.
    twai_onchip_node_config_t node_config;
    memset( &node_config, 0, sizeof( node_config ) );

    node_config.bit_timing.bitrate     = 500000; // CAN
    node_config.bit_timing.sp_permill  = 0;      // CAN
    node_config.bit_timing.ssp_permill = 0;      // CAN

    node_config.data_timing.bitrate     = 500000; // CAN-FD
    node_config.data_timing.sp_permill  = 0;      // CAN-FD
    node_config.data_timing.ssp_permill = 0;      // CAN-FD

    node_config.clk_src = TWAI_CLK_SRC_DEFAULT;

    node_config.flags.enable_listen_only = ( configuration.mode == Mode::ListenOnly ) ? 1 : 0;
    node_config.flags.enable_loopback    = ( configuration.mode == Mode::SelfTest ) ? 1 : 0;
    node_config.flags.enable_self_test   = ( configuration.mode == Mode::SelfTest ) ? 1 : 0;
    node_config.flags.no_receive_rtr     = 0;
    node_config.flags.sleep_allow_pd     = 0;

    node_config.io_cfg.tx                = configuration.tx;
    node_config.io_cfg.rx                = configuration.rx;
    node_config.io_cfg.quanta_clk_out    = GPIO_NUM_NC; // Not used
    node_config.io_cfg.bus_off_indicator = GPIO_NUM_NC; // Not used

    node_config.intr_priority = 0;

    node_config.tx_queue_depth = TxQueueDepth;

    esp_err_t result = ::twai_new_node_onchip( &node_config, &_handle );

    if ( result == ESP_OK )
    {
        // The accept filter is applied in software in the RX ISR, and the
        // ISR posts only to a set sink: both are set before the node is
        // enabled and frames can arrive
        _accept_filter = configuration.accept_filter;
        _sink          = configuration.sink;

        twai_event_callbacks_t callbacks = {
            .on_tx_done      = Twai::on_transmit,
            .on_rx_done      = Twai::on_receive,
            .on_state_change = nullptr,
            .on_error        = Twai::on_error,
        };

        if ( ( result = ::twai_node_register_event_callbacks( _handle, &callbacks, this ) ) == ESP_OK )
            result = ::twai_node_enable( _handle );

        if ( result == ESP_OK )
        {
            _state = State::Running;
            return ESP_OK;
        }

        // A failed start leaves nothing behind, so it can be retried,
        // unless deleting the node also fails (see stop())
        _sink = nullptr;
        delete_node();
    }

    ESP_LOGE( TAG, "Twai start failed: %s", ::esp_err_to_name( result ) );

    return result;
}

esp_err_t Twai::stop()
{
    // Rejected without changing anything: when stopped there is no node
    // and no sink
    if ( _state == State::Stopped )
        return ESP_ERR_INVALID_STATE;

    ESP_LOGI( TAG, "Twai stop..." );

    // Detach the sink first, under the ISR's lock: once it is cleared, an
    // ISR still running on the other core can't post, and frames already
    // posted stay with the sink
    taskENTER_CRITICAL( &_isr_lock );
    _sink = nullptr;
    taskEXIT_CRITICAL( &_isr_lock );

    esp_err_t result = delete_node();

    // Frames still queued never get a transmit-done callback: with the node
    // deleted nothing uses their slots
    taskENTER_CRITICAL( &_isr_lock );
    _tx_free = ( 1u << TxSlotCount ) - 1;
    taskEXIT_CRITICAL( &_isr_lock );

    _state = State::Stopped;

    return result;
}

} // namespace esp32twai
