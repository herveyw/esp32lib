/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include "esp32gnss/gnss.h"

#include <cinttypes>

#include "esp_log.h"
#include "esp_timer.h"

#include "receiverstream.h"

static const char* TAG = "esp32gnss";

namespace esp32gnss
{

namespace
{

// How long one read waits for its first byte; bounds how long stop() takes
constexpr uint32_t ReadTimeoutMs = 100;

// The UART driver's receive buffer: over 4 s at 9600 baud, 350 ms at 115200
constexpr int RxBufferSize = 4096;

// The RX FIFO level that wakes the driver (its default is 120): bounds how
// late a burst's bytes are read to 32 character times (33 ms at 9600, 3 ms at 115200)
constexpr int RxFullThreshold = 32;

// How long a change of serial rate waits for a request still being sent
constexpr uint32_t TxDoneTimeoutMs = 100;

const char* state_name( ReceiverState state )
{
    switch ( state )
    {
        case ReceiverState::None:
            return "None";
        case ReceiverState::Detecting:
            return "Detecting";
        case ReceiverState::Configuring:
            return "Configuring";
        case ReceiverState::Running:
            return "Running";
        case ReceiverState::Degraded:
            return "Degraded";
    }

    return "?";
}

} // namespace

struct Gnss::Reader
{
    /** @brief The UART, as the setup's port. */
    struct Uart : ReceiverPort
    {
        uart_port_t uart = UART_NUM_1;

        bool set_baud_rate( uint32_t baud_rate ) override
        {
            ::uart_wait_tx_done( uart, pdMS_TO_TICKS( TxDoneTimeoutMs ) );

            if ( ::uart_set_baudrate( uart, baud_rate ) != ESP_OK )
                return false;

            ::uart_flush_input( uart );
            return true;
        }

        bool write( const uint8_t* data, size_t length ) override
        {
            return ::uart_write_bytes( uart, data, length ) == static_cast<int>( length );
        }
    };

    /** @brief The sinks, as the stream's output. */
    struct Sinks : ReceiverStream::Output
    {
        esp32sys::EventSink<GnssFix>*       fixes = nullptr;
        esp32sys::EventSink<SatelliteView>* views = nullptr;

        bool fix( const GnssFix& fix ) override
        {
            return fixes->post( fix );
        }

        bool view( const SatelliteView& view ) override
        {
            // No view sink: views aren't wanted, so none is dropped
            return views == nullptr || views->post( view );
        }
    };

    Sinks          sinks;
    ReceiverStream stream;
    Uart           uart;
};

Gnss::Gnss() = default;

Gnss::~Gnss()
{
    stop();
}

bool Gnss::is_started() const
{
    return _started;
}

void Gnss::log_status( const ReceiverStatus& status )
{
    if ( status.state != _logged.state || status.baud_rate != _logged.baud_rate || status.update_rate_hz != _logged.update_rate_hz )
        ESP_LOGI( TAG, "Gnss Receiver %s at %" PRIu32 " baud, %u Hz (failed request 0x%02X)", state_name( status.state ), status.baud_rate, static_cast<unsigned>( status.update_rate_hz ), static_cast<unsigned>( status.failed_request ) );

    if ( status.firmware_version != 0 && status.firmware_version != _logged.firmware_version )
        ESP_LOGI( TAG, "Gnss Receiver firmware version 0x%08" PRIX32, status.firmware_version );

    _logged = status;
}

void Gnss::read()
{
    uint8_t buffer[256];
    int     count = ::uart_read_bytes( _configuration.uart, buffer, 1, pdMS_TO_TICKS( ReadTimeoutMs ) );

    // The time the first byte was read: within one FIFO threshold of the bytes' arrival
    int64_t now    = ::esp_timer_get_time();
    Reader& reader = *_reader;

    if ( count > 0 )
    {
        size_t available = 0;

        ::uart_get_buffered_data_len( _configuration.uart, &available );

        if ( available > sizeof( buffer ) - 1 )
            available = sizeof( buffer ) - 1;

        if ( available > 0 )
        {
            int more = ::uart_read_bytes( _configuration.uart, buffer + 1, available, 0 );

            if ( more > 0 )
                count += more;
        }

        reader.stream.process( buffer, static_cast<size_t>( count ), now, reader.sinks );
    }
    else
    {
        reader.stream.idle( now );
    }

    ReceiverStatus status = reader.stream.status();
    {
        esp32sys::LockGuard lock( _lock );
        _statistics      = reader.stream.statistics();
        _receiver_status = status;
    }

    log_status( status );
}

ReceiverStatus Gnss::receiver_status() const
{
    // Without a valid lock the receiver was never started
    if ( !_lock.valid() )
        return {};

    esp32sys::LockGuard lock( _lock );
    return _receiver_status;
}

esp_err_t Gnss::start( const Configuration& configuration )
{
    if ( _started )
        return ESP_ERR_INVALID_STATE;

    if ( !_lock.valid() )
        return ESP_ERR_NO_MEM;

    if ( configuration.sink == nullptr || configuration.rx_pin == GPIO_NUM_NC )
        return ESP_ERR_INVALID_ARG;

    if ( configuration.setup != nullptr && ( configuration.tx_pin == GPIO_NUM_NC || !configuration.setup->valid() ) )
        return ESP_ERR_INVALID_ARG;

    uart_config_t uart = {};
    uart.baud_rate     = static_cast<int>( configuration.baud_rate );
    uart.data_bits     = UART_DATA_8_BITS;
    uart.parity        = UART_PARITY_DISABLE;
    uart.stop_bits     = UART_STOP_BITS_1;
    uart.flow_ctrl     = UART_HW_FLOWCTRL_DISABLE;
    uart.source_clk    = UART_SCLK_DEFAULT;

    // No transmit buffer: requests are under 24 bytes, one at a time, and fit the hardware FIFO
    esp_err_t err = ::uart_driver_install( configuration.uart, RxBufferSize, 0, 0, nullptr, 0 );

    if ( err != ESP_OK )
        return err;

    err = ::uart_param_config( configuration.uart, &uart );

    if ( err == ESP_OK )
        err = ::uart_set_pin( configuration.uart, configuration.tx_pin, configuration.rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE );

    if ( err == ESP_OK )
        err = ::uart_set_rx_full_threshold( configuration.uart, RxFullThreshold );

    if ( err != ESP_OK )
    {
        ::uart_driver_delete( configuration.uart );
        return err;
    }

    _configuration       = configuration;
    _reader              = std::make_unique<Reader>();
    _reader->uart.uart   = configuration.uart;
    _reader->sinks.fixes = configuration.sink;
    _reader->sinks.views = configuration.view_sink;
    _logged              = {};
    _reader->stream.begin( &_reader->uart, configuration.setup, configuration.baud_rate, ::esp_timer_get_time() );
    {
        esp32sys::LockGuard lock( _lock );
        _statistics      = {};
        _receiver_status = _reader->stream.status();
    }

    if ( !_task.start( { .function = [this]( void* )
                         {
                             read();
                         },
                         .interval_ms = 0,
                         .settings    = _configuration.settings } ) )
    {
        ::uart_driver_delete( _configuration.uart );
        _reader.reset();
        return ESP_ERR_NO_MEM;
    }

    _started = true;
    _task.resume_nowait();

    ESP_LOGI( TAG, "Gnss Reading UART%d at %" PRIu32 " baud (RX GPIO%d, TX GPIO%d)%s", static_cast<int>( _configuration.uart ), _configuration.baud_rate, static_cast<int>( _configuration.rx_pin ), static_cast<int>( _configuration.tx_pin ), _configuration.setup != nullptr ? ", with a receiver setup" : "" );
    return ESP_OK;
}

GnssStatistics Gnss::statistics() const
{
    // Without a valid lock the receiver was never started
    if ( !_lock.valid() )
        return {};

    esp32sys::LockGuard lock( _lock );
    return _statistics;
}

esp_err_t Gnss::stop()
{
    if ( !_started )
        return ESP_ERR_INVALID_STATE;

    _task.stop();
    ::uart_driver_delete( _configuration.uart );
    _reader.reset();
    _started = false;
    {
        esp32sys::LockGuard lock( _lock );
        _receiver_status = {};
    }
    return ESP_OK;
}

} // namespace esp32gnss
