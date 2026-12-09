#ifndef SIMPLE_TWAI_H
#define SIMPLE_TWAI_H

#include <esp_twai.h>
#include <esp_twai_onchip.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <cstdint>
#include <string>

// Self-contained snapshot of one received frame. The driver's own twai_frame_t
// is only valid for the duration of the on_rx_done ISR callback, so receive()
// returns this POD copy instead.
struct SimpleTWAIMsg_t
{
    uint32_t identifier = 0;
    uint8_t data[8] = {};
    uint8_t data_length_code = 0;
    bool extd = false;
    bool rtr = false;
};

// Minimal wrapper around the ESP-IDF v5.4+ TWAI "Node" driver for sending and
// receiving CAN/TWAI frames.
//
// Bus-off recovery: every instance runs a small supervisor task for its own
// lifetime that polls twai_node_get_info() and, on seeing TWAI_ERROR_BUS_OFF,
// calls twai_node_recover() and waits for the node to come back before
// resuming its poll. Without this, a board that loses its bus partner (no
// acks -> TEC += 8/frame -> bus-off in well under a second at telemetry
// rates) goes permanently silent even after the partner returns - CRAB never
// noticed because it's always plugged into something, but a rack sensor hub
// is not. This is transparent to callers: start()/stop()/send()/receive()
// behave exactly as before.
class SimpleTWAI
{
public:
    // Optional receive callback, invoked from ISR context alongside the
    // internal queue used by receive(). Must be fast, non-blocking, and
    // IRAM-safe if CONFIG_TWAI_ISR_IN_IRAM is enabled.
    using RxCallback = bool (*)(const SimpleTWAIMsg_t &msg, void *user_ctx);

    // timing: e.g. "1Mbps", "500kbps", or a bare bitrate ("250000").
    // Case-insensitive; only the leading number and a "k"/"m" prefix matter.
    SimpleTWAI(uint8_t tx_pin, uint8_t rx_pin, std::string mode = "normal", std::string timing = "1Mbps");
    ~SimpleTWAI();

    SimpleTWAI(const SimpleTWAI &) = delete;
    SimpleTWAI &operator=(const SimpleTWAI &) = delete;

    void start();
    void stop();

    // wait=true (default) blocks until the frame has been transmitted;
    // wait=false queues it and returns immediately.
    //
    // The ESP-IDF driver queues a POINTER to the twai_frame_t (and its data
    // buffer) when the hardware is busy, instead of copying. Every send (and
    // sendFromISR below) therefore copies the frame header and up to 8 data
    // bytes into an internal ring of TX_RING_ slots and the driver
    // is handed the slot, so `data` may be a stack temporary. This is safe as
    // long as the driver's tx queue depth (TX_QUEUE_DEPTH) stays below
    // TX_RING_.
    void send(uint32_t id, uint8_t *data, uint8_t dlc, bool isExtended = false,
              bool isRemote = false, bool wait = true, uint32_t wait_timeout_ms = 1000);

    // ISR-safe, non-blocking send; call only from interrupt context. Frame and
    // data are copied into the same internal ring as send(wait=false).
    bool sendFromISR(uint32_t id, uint8_t *data, uint8_t dlc, bool isExtended = false, bool isRemote = false);

    // Waits up to timeout_ms for a frame. On timeout, returns a
    // zero-initialized SimpleTWAIMsg_t and sets *received = false; callers
    // must check *received before trusting the result.
    SimpleTWAIMsg_t receive(uint16_t timeout_ms = 10000, bool *received = nullptr);
    void waitForMsg(uint32_t id, std::string msgToMatch = "");

    // Runtime ID filtering (single hardware mask filter on ESP32-S3).
    void setReceiveOnly(uint32_t id, bool isExtended = false);
    void setReceiveRange(uint32_t idLow, uint32_t idHigh, bool isExtended = false);
    void setReceiveAll();

    // Installs or replaces the optional ISR-context receive callback (see
    // RxCallback above); pass nullptr to remove it. Runs alongside, not
    // instead of, the queue that backs receive()/waitForMsg().
    void onReceive(RxCallback cb, void *user_ctx = nullptr);

private:
    static bool onRxDone_(twai_node_handle_t handle, const twai_rx_done_event_data_t *edata, void *user_ctx);
    static uint32_t parseBitrate_(const std::string &timing);

    // Filter changes require the node to be disabled, so this pauses it if
    // needed and restores the previous state afterward.
    void applyMaskFilter_(const twai_mask_filter_config_t &cfg, const char *errCtx);

    // Bus-off supervisor: runs for the lifetime of the instance (started in
    // the constructor, deleted in the destructor), independent of
    // start()/stop(), since bus-off can only happen once the node is
    // actually enabled and there is no harm in the task idling otherwise.
    static void busOffSupervisorTask_(void *arg);

    // Depth of the driver's tx queue (twai_onchip_node_config_t.tx_queue_depth).
    static constexpr uint8_t TX_QUEUE_DEPTH = 5;

    // TX ring: slots that outlive the driver's queued pointers (see send()).
    // Must exceed the queue depth + the frame on the wire + the one being
    // mounted, or a slot could be reused while the driver still points at it.
    struct TxSlot_
    {
        twai_frame_t frame;
        uint8_t data[8];
    };
    static constexpr uint8_t TX_RING_ = 8;
    static_assert(TX_RING_ > TX_QUEUE_DEPTH + 2,
                  "TX ring must outnumber the driver tx queue + wire + mounting frames");

    // Fills the next ring slot (thread/ISR-safe via the given claim) and
    // returns it; the caller transmits &slot->frame.
    TxSlot_ *fillTxSlot_(uint32_t id, const uint8_t *data, uint8_t dlc, bool isExtended,
                         bool isRemote, bool fromISR);

    TxSlot_ txRing_[TX_RING_] = {};
    uint8_t txRingNext_ = 0;
    portMUX_TYPE txRingMux_ = portMUX_INITIALIZER_UNLOCKED;

    twai_node_handle_t node_ = nullptr;
    QueueHandle_t rxQueue_ = nullptr;
    RxCallback userRxCb_ = nullptr;
    void *userRxCtx_ = nullptr;
    bool running_ = false;
    TaskHandle_t busOffSupervisorHandle_ = nullptr;
};

#endif
