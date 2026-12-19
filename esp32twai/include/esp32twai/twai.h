/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <atomic>
#include <cstdint>

#include "freertos/FreeRTOS.h"

#include "esp_twai.h"
#include "esp_twai_onchip.h"

#include "esp32twai/itwai.h"

namespace esp32twai
{
/**
 * @brief Implementation of the TWAI controller using ESP-IDF's TWAI node
 * driver (esp_twai_onchip.h).
 */
class Twai final : public ITwai
{
  public:
    /** @brief Construct a stopped controller; start() creates the node. */
    Twai() = default;

    Twai( const Twai& )            = delete;
    Twai& operator=( const Twai& ) = delete;

    Twai( Twai&& )            = delete;
    Twai& operator=( Twai&& ) = delete;

    /** @brief Stop, deleting the node, if started. */
    virtual ~Twai()
    {
        stop();
    }

    /** @brief Implementation of ITwai methods using the TWAI node driver. */
    ///@{
    virtual esp_err_t pause() override;
    virtual void      print_can_info() const override;
    virtual esp_err_t resume() override;
    virtual esp_err_t send( const TwaiMessage& message, uint32_t timeout_ms ) override;
    virtual esp_err_t set_accept_filter( const TwaiAcceptFilter& filter ) override;
    virtual esp_err_t start( const Configuration& configuration ) override;
    virtual esp_err_t stop() override;
    ///@}

  private:
    /** @brief Where the node is in its lifecycle (see ITwai). */
    enum class State : uint8_t
    {
        Stopped, ///< No node
        Running, ///< Node created and enabled
        Paused,  ///< Node created, disabled
    };

    /**
     * @brief A frame being sent. The driver keeps a pointer to the frame and
     * to its data until the frame is done, so they live here, not on the
     * caller's stack.
     */
    struct TxSlot
    {
        twai_frame_t frame;
        uint8_t      data[8];
    };

    /** @brief The driver's transmit queue depth, set in start(). */
    static constexpr uint32_t TxQueueDepth = 5;

    /**
     * @brief The slots: the driver's queue and the frame the hardware is
     * sending (no controller has more than a few transmit buffers) can all
     * be in use, so the driver's queue fills before the slots run out and
     * send()'s timeout is what limits a caller.
     */
    static constexpr uint32_t TxSlotCount = TxQueueDepth + 4;

    /** @brief The accept filter the RX ISR applies; empty accepts every frame. */
    TwaiAcceptFilter _accept_filter = {};

    /** @brief The node handle: non-null unless stopped. */
    twai_node_handle_t _handle = nullptr;

    /**
     * @brief Guards _accept_filter and _sink between the receive ISR and the
     * task-side calls. Needed because disabling the node doesn't wait for an
     * ISR already running on the other core.
     */
    portMUX_TYPE _isr_lock = portMUX_INITIALIZER_UNLOCKED;

    /**
     * @brief Where frames are posted: set by start(), cleared by stop(), or
     * by start() itself if it fails.
     * @note Non-null only while started (running or paused).
     */
    std::atomic<esp32sys::EventSink<TwaiMessage>*> _sink = nullptr;

    /** @brief The lifecycle state; changed only by the public methods, never by the ISR. */
    State _state = State::Stopped;

    /** @brief Bit i is set when _tx_slots[i] is free. Guarded by _isr_lock: the transmit-done ISR frees slots. */
    uint32_t _tx_free = ( 1u << TxSlotCount ) - 1;

    /** @brief The frames given to the driver. */
    TxSlot _tx_slots[TxSlotCount];

    /**
     * @brief TWAI error callback (ISR). Does nothing yet.
     * @param[in] handle The node handle.
     * @param[in] edata The event data.
     * @param[in] user_ctx This Twai.
     * @return false: no task was woken.
     */
    static bool on_error( twai_node_handle_t handle, const twai_error_event_data_t* edata, void* user_ctx );

    /**
     * @brief TWAI receive callback (ISR): reads the frame, applies the
     * accept filter and posts it to the sink.
     * @param[in] handle The node handle.
     * @param[in] edata The event data.
     * @param[in] user_ctx This Twai.
     * @return false: the sink requests any task switch itself.
     */
    static bool on_receive( twai_node_handle_t handle, const twai_rx_done_event_data_t* edata, void* user_ctx );

    /**
     * @brief TWAI transmit-done callback (ISR): the frame, sent or not, is
     * no longer the driver's, so its slot is freed.
     * @param[in] handle The node handle.
     * @param[in] edata The event data.
     * @param[in] user_ctx This Twai.
     * @return false: no task was woken.
     */
    static bool on_transmit( twai_node_handle_t handle, const twai_tx_done_event_data_t* edata, void* user_ctx );

    /**
     * @brief Take a free transmit slot.
     * @return The slot, or nullptr if none is free.
     * @note Task context.
     */
    TxSlot* acquire_tx_slot();

    /**
     * @brief Disable and delete the node, and clear _handle.
     * @return ESP_OK; otherwise the driver's error from deleting it. _handle
     * is cleared either way: a failed delete is not retried. A disable
     * refused because the node is already disabled or bus-off is not an
     * error.
     */
    esp_err_t delete_node();

    /**
     * @brief Free the slot holding a frame the driver is done with.
     * @param[in] frame The frame's address, as the driver reports it; an
     * address that is not a slot's is ignored.
     * @note Safe in a task and in the transmit-done ISR.
     */
    void release_tx_slot( const twai_frame_t* frame );
};

} // namespace esp32twai
