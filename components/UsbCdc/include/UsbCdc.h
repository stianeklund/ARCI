#pragma once

#include "esp_err.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <cstdint>

/**
 * @brief Dual USB CDC-ACM ports carrying CAT traffic (TinyUSB).
 *
 * Static interface: init() installs the driver and both CDC instances,
 * writeData() queues outbound frames, and the RX callback wakes the reader
 * (CdcSerialHandler). A host DTR edge marks the host app opening or closing
 * the port and discards stale buffered TX.
 */
class UsbCdc {
public:
    /**
     * @brief Initialize the USB CDC driver
     * 
     * @return ESP_OK on success, otherwise an error code
     */
    static esp_err_t init();

    /**
     * @brief Write data to USB CDC interface
     *
     * All or nothing: the bytes are queued whole (TinyUSB FIFO plus the TX
     * ring) or not at all, so a CAT frame is never truncated. Non-blocking.
     *
     * @param data Data to write
     * @param length Length of data to write
     * @param instance CDC instance (0 or 1, default 0)
     * @return ESP_OK when queued, or dropped because USB is not mounted / DTR is
     *         required but not asserted; ESP_ERR_NO_MEM when there is no room
     *         for all of it (nothing queued); otherwise an error code
     */
    static esp_err_t writeData(const uint8_t *data, size_t length, uint8_t instance = 0);

    /**
     * @brief Check if USB CDC is connected and ready
     * 
     * @return true if connected and ready for communication
     */
    static bool isConnected();
    static bool isConnected(uint8_t instance);

    // Register a callback invoked from the TinyUSB task when RX data is available,
    // with the context pointer given here. Keep it lightweight (give a semaphore).
    // Set it before init(): the TinyUSB task reads it without a lock.
    using RxCallback = void (*)(void *context, uint8_t instance);
    static void setRxCallback(RxCallback cb, void *context);
    // Called by TinyUSB RX callback to notify upper layers
    static void notifyRxAvailable(uint8_t instance);

    // TinyUSB-task hooks. A DTR edge (host app opened or closed the port)
    // discards buffered TX; a mount/unmount forgets the host's DTR state and
    // discards buffered TX on both instances.
    static void onLineStateChanged(uint8_t instance, bool dtr);
    static void onBusStateChanged();

private:
    // Lightweight TX ring buffer per CDC instance to absorb short writes.
    // Residue left in the ring is drained by two independent triggers so it
    // never sits queued indefinitely:
    //   1. The next writeData() call (drains before writing new data).
    //   2. A per-instance one-shot esp_timer (m_tx_drain_timer) that re-arms
    //      itself while the ring is non-empty, so the tail of a burst gets
    //      pushed out even with no further writes.
    //   A DTR edge or a bus attach/detach discards the ring instead (discardPendingTx).
    //   The re-arm interval backs off exponentially (2 ms, 4 ms, ... capped at
    //   64 ms) each time a drain attempt moves zero bytes, e.g. a lenient-mode
    //   connection left open with the host not reading: without backoff that
    //   case would wake the esp_timer task 500 times/sec per instance forever.
    //   Any attempt that does move bytes resets the interval to 2 ms so a
    //   resumed host, or a fresh write/DTR assert, drains promptly again.
    static constexpr size_t TX_BUFFER_SIZE = 1024;
    static uint8_t m_tx_buf[2][TX_BUFFER_SIZE];
    static size_t m_tx_head[2];
    static size_t m_tx_tail[2];
    static SemaphoreHandle_t m_tx_mutex[2];
    // One-shot drain timer per instance; re-arms itself while the ring still
    // holds residue after a drain attempt (see backoff comment above).
    // Created once in init() and lives for the process lifetime (there is no
    // USB CDC deinit path today).
    static esp_timer_handle_t m_tx_drain_timer[2];
    // Current re-arm interval for m_tx_drain_timer[instance] (microseconds),
    // within [kTxDrainRetryUs, kTxDrainRetryMaxUs]. Written only under
    // m_tx_mutex[instance] after init().
    static uint32_t m_tx_drain_interval_us[2];

    static size_t txFreeSpace(uint8_t instance);
    static size_t txBuffered(uint8_t instance);
    static size_t txContigAvailable(uint8_t instance);
    // Ring space a write may use: all of it with DTR, 3/4 of the ring without.
    static size_t txRingRoom(uint8_t instance, bool connected);
    // Copies all len bytes into the ring, or nothing (returns false).
    static bool txEnqueue(uint8_t instance, const uint8_t *data, size_t len);
    // Core drain; caller MUST already hold m_tx_mutex[instance]. Non-blocking.
    // Returns the number of bytes moved into the TinyUSB FIFO.
    static size_t txDequeueToUsbLocked(uint8_t instance);
    // Empties the ring and the TinyUSB FIFO under m_tx_mutex[instance] (bounded
    // wait); reason is logged.
    static void discardPendingTx(uint8_t instance, const char *reason);
    // Arms (or re-arms) the per-instance drain timer using the current
    // backoff interval (m_tx_drain_interval_us[instance]). Ignores
    // ESP_ERR_INVALID_STATE (timer already armed).
    static void armDrainTimer(uint8_t instance);
    // esp_timer callback (arg = instance as uintptr_t): drains the ring,
    // updates the backoff interval based on progress, and re-arms if residue
    // remains.
    static void txDrainTimerCallback(void *arg);
    static bool m_initialized;
    // Host DTR as last reported per instance, for edge detection. Read and
    // written only on the TinyUSB task.
    static bool m_host_dtr[2];
    static RxCallback m_rx_callback;
    static void *m_rx_context;
    // Whether CDC writes require DTR (host-open) state. Many TS-590SG CAT apps
    // never assert DTR, so writes are accepted and buffered without it and sent
    // as the USB stack allows. When a host app opens or closes the port (DTR
    // edge), anything still buffered is discarded so no app gets stale frames.
    static constexpr bool kRequireDtr = false;
};
