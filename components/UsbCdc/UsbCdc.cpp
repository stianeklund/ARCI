#include "UsbCdc.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "tinyusb.h"
#include "tinyusb_default_config.h"
#include "tinyusb_cdc_acm.h"
#include "tinyusb_console.h"
#include "tusb.h"
#include "../../include/pin_definitions.h"
#include "sdkconfig.h"
#include "esp_timer.h"
#include <cstdint>
#include <cstring>

// Using ESP-IDF complete default descriptors for dual CDC
// All descriptor strings are managed through sdkconfig configuration


static const char *TAG = "UsbCdc";

namespace {
// RAII guard for a FreeRTOS mutex. Acquires on construction (blocking only to
// ACQUIRE the lock, never while held) and releases on scope exit.
class TxLock {
public:
    explicit TxLock(SemaphoreHandle_t handle, TickType_t wait = portMAX_DELAY) : m_handle(handle) {
        if (m_handle != nullptr && xSemaphoreTake(m_handle, wait) == pdTRUE) {
            m_held = true;
        }
    }
    ~TxLock() {
        if (m_held) {
            xSemaphoreGive(m_handle);
        }
    }
    TxLock(const TxLock&) = delete;
    TxLock& operator=(const TxLock&) = delete;
    bool held() const { return m_held; }

private:
    SemaphoreHandle_t m_handle;
    bool m_held = false;
};
} // namespace

bool UsbCdc::m_initialized = false;
bool UsbCdc::m_control_pins_initialized = false;
bool UsbCdc::m_dtr_state = false;
bool UsbCdc::m_rts_state = false;
bool UsbCdc::m_host_dtr[2] = {false, false};
UsbCdc::RxCallback UsbCdc::m_rx_callback = nullptr;
UsbCdc::TxCallback UsbCdc::m_tx_callback = nullptr;
uint8_t UsbCdc::m_tx_buf[2][UsbCdc::TX_BUFFER_SIZE] = {};
size_t UsbCdc::m_tx_head[2] = {0, 0};
size_t UsbCdc::m_tx_tail[2] = {0, 0};
SemaphoreHandle_t UsbCdc::m_tx_mutex[2] = {nullptr, nullptr};
namespace {
constexpr uint32_t kTxDrainRetryUs = 2000;     // initial/reset re-arm interval
constexpr uint32_t kTxDrainRetryMaxUs = 64000; // backoff cap while no progress is made
// Bound on how long the TinyUSB task waits for the TX lock when a host opens
// the port. Holders only do non-blocking FIFO work, so this is never reached
// in practice; it keeps the USB stack task from hanging if that ever changes.
constexpr TickType_t kPortOpenLockWait = pdMS_TO_TICKS(20);

tinyusb_cdcacm_itf_t toCdcItf(uint8_t instance) {
    return instance == 0 ? TINYUSB_CDC_ACM_0 : TINYUSB_CDC_ACM_1;
}
} // namespace

esp_timer_handle_t UsbCdc::m_tx_drain_timer[2] = {nullptr, nullptr};
uint32_t UsbCdc::m_tx_drain_interval_us[2] = {kTxDrainRetryUs, kTxDrainRetryUs};
bool UsbCdc::m_require_dtr = false; // default: be lenient for TS-590SG apps

// ESP-IDF CDC-ACM callback for RX events
static void cdc_rx_callback(int itf, cdcacm_event_t *event) {
    switch (event->type) {
        case CDC_EVENT_RX_WANTED_CHAR:
            // Frame boundary (';') detected: wake the reader to drain frames
            ESP_LOGD("UsbCdc", "CDC%d wanted-char received; signaling RX", itf);
            UsbCdc::notifyRxAvailable(static_cast<uint8_t>(itf));
            break;
        case CDC_EVENT_RX:
            // Wake on generic RX as well; accumulator will split on ';'
            ESP_LOGV("UsbCdc", "CDC%d RX event; signaling RX", itf);
            UsbCdc::notifyRxAvailable(static_cast<uint8_t>(itf));
            break;
        default:
            break;
    }
}

// ESP-IDF CDC-ACM callback for line state changes
static void cdc_line_state_callback(int itf, cdcacm_event_t *event) {
    if (event->type == CDC_EVENT_LINE_STATE_CHANGED) {
        bool dtr = event->line_state_changed_data.dtr;
        bool rts = event->line_state_changed_data.rts;
        ESP_LOGD("UsbCdc", "CDC%d line state: DTR=%d, RTS=%d", itf, dtr, rts);

        // Mirror only DTR to a physical pin; RTS/CTS handling removed
        UsbCdc::setDTR(dtr);
        UsbCdc::onLineStateChanged(static_cast<uint8_t>(itf), dtr);
    }
}

// ESP-IDF CDC-ACM callback for line coding changes
static void cdc_line_coding_callback(int itf, cdcacm_event_t *event) {
    if (event->type == CDC_EVENT_LINE_CODING_CHANGED) {
        uint32_t baud_rate = event->line_coding_changed_data.p_line_coding->bit_rate;
        ESP_LOGD("UsbCdc", "CDC%d line coding: baud=%ul", itf, baud_rate);
    }
}

// TinyUSB 2.x device event handler (replaces tud_mount_cb/tud_umount_cb)
static void tinyusb_device_event_handler(tinyusb_event_t *event, void *arg) {
    switch (event->id) {
        case TINYUSB_EVENT_ATTACHED:
            ESP_LOGI("UsbCdc", "USB device mounted");
            UsbCdc::setDTR(true);
            UsbCdc::onBusStateChanged();
            break;
        case TINYUSB_EVENT_DETACHED:
            ESP_LOGI("UsbCdc", "USB device unmounted");
            UsbCdc::setDTR(false);
            UsbCdc::onBusStateChanged();
            break;
        default:
            break;
    }
}

esp_err_t UsbCdc::init() {
    if (m_initialized) {
        ESP_LOGW(TAG, "USB CDC already initialized");
        return ESP_OK;
    }

    ESP_LOGI(TAG, "Initializing USB CDC");

    // Use ESP-IDF 2.x default configuration with required task settings
    tinyusb_config_t tusb_cfg = {};
    tusb_cfg.event_cb = tinyusb_device_event_handler;
    tusb_cfg.task.size = TINYUSB_DEFAULT_TASK_SIZE;
    tusb_cfg.task.priority = TINYUSB_DEFAULT_TASK_PRIO;
    tusb_cfg.task.xCoreID = TINYUSB_DEFAULT_TASK_AFFINITY;

    // Install TinyUSB driver
    esp_err_t err = tinyusb_driver_install(&tusb_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to install TinyUSB driver: %s", esp_err_to_name(err));
        return err;
    }

    // Initialize first CDC instance
    tinyusb_config_cdcacm_t acm_cfg_0 = {
        .cdc_port = TINYUSB_CDC_ACM_0,
        .callback_rx = nullptr,  // Will set via register_callback
        .callback_rx_wanted_char = nullptr,
        .callback_line_state_changed = nullptr,
        .callback_line_coding_changed = nullptr
    };
    err = tinyusb_cdcacm_init(&acm_cfg_0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize CDC ACM 0: %s", esp_err_to_name(err));
        return err;
    }
    // Wake when ';' (CAT frame terminator) is received on CDC0
    // Use TinyUSB wanted-char per interface; events still delivered via CDC-ACM callback
    tud_cdc_n_set_wanted_char(0, ';');

    // Initialize second CDC instance
    tinyusb_config_cdcacm_t acm_cfg_1 = {
        .cdc_port = TINYUSB_CDC_ACM_1,
        .callback_rx = nullptr,  // Will set via register_callback
        .callback_rx_wanted_char = nullptr,
        .callback_line_state_changed = nullptr,
        .callback_line_coding_changed = nullptr
    };
    err = tinyusb_cdcacm_init(&acm_cfg_1);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize CDC ACM 1: %s", esp_err_to_name(err));
        return err;
    }
    // Wake when ';' (CAT frame terminator) is received on CDC1
    tud_cdc_n_set_wanted_char(1, ';');

    // Register callbacks for ';' wanted-char and generic RX (per interface)
    err = tinyusb_cdcacm_register_callback(TINYUSB_CDC_ACM_0, CDC_EVENT_RX_WANTED_CHAR, cdc_rx_callback);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register CDC 0 wanted-char callback: %s", esp_err_to_name(err));
        return err;
    }
    err = tinyusb_cdcacm_register_callback(TINYUSB_CDC_ACM_0, CDC_EVENT_RX, cdc_rx_callback);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register CDC 0 RX callback: %s", esp_err_to_name(err));
        return err;
    }

    err = tinyusb_cdcacm_register_callback(TINYUSB_CDC_ACM_1, CDC_EVENT_RX_WANTED_CHAR, cdc_rx_callback);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register CDC 1 wanted-char callback: %s", esp_err_to_name(err));
        return err;
    }
    err = tinyusb_cdcacm_register_callback(TINYUSB_CDC_ACM_1, CDC_EVENT_RX, cdc_rx_callback);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register CDC 1 RX callback: %s", esp_err_to_name(err));
        return err;
    }

    // Register line state callbacks for both CDC instances
    err = tinyusb_cdcacm_register_callback(TINYUSB_CDC_ACM_0, CDC_EVENT_LINE_STATE_CHANGED, cdc_line_state_callback);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register CDC 0 line state callback: %s", esp_err_to_name(err));
        return err;
    }

    err = tinyusb_cdcacm_register_callback(TINYUSB_CDC_ACM_1, CDC_EVENT_LINE_STATE_CHANGED, cdc_line_state_callback);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register CDC 1 line state callback: %s", esp_err_to_name(err));
        return err;
    }

    // Register line coding callbacks for both CDC instances
    err = tinyusb_cdcacm_register_callback(TINYUSB_CDC_ACM_0, CDC_EVENT_LINE_CODING_CHANGED, cdc_line_coding_callback);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register CDC 0 line coding callback: %s", esp_err_to_name(err));
        return err;
    }

    err = tinyusb_cdcacm_register_callback(TINYUSB_CDC_ACM_1, CDC_EVENT_LINE_CODING_CHANGED, cdc_line_coding_callback);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register CDC 1 line coding callback: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "Registered all callbacks for both CDC instances");

    // Initialize control pins (DTR, RTS, CTS)
    err = initControlPins();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize control pins: %s", esp_err_to_name(err));
        return err;
    }

    // Initialize TX mutexes
    for (auto &m : m_tx_mutex) {
        if (m == nullptr) {
            m = xSemaphoreCreateMutex();
        }
    }

    // Create the per-instance TX ring drain timers (see the ring-buffer comment
    // in UsbCdc.h for the three drain triggers). Created once here and never
    // deleted: there is no USB CDC deinit path today, so these live for the
    // process lifetime like the driver itself.
    static const char *kDrainTimerNames[2] = {"usb_cdc_drain0", "usb_cdc_drain1"};
    for (uint8_t inst = 0; inst < 2; ++inst) {
        m_tx_drain_interval_us[inst] = kTxDrainRetryUs;
        if (m_tx_drain_timer[inst] == nullptr) {
            const esp_timer_create_args_t timerArgs = {
                .callback = &UsbCdc::txDrainTimerCallback,
                .arg = reinterpret_cast<void *>(static_cast<uintptr_t>(inst)),
                .dispatch_method = ESP_TIMER_TASK,
                .name = kDrainTimerNames[inst],
                .skip_unhandled_events = true,
            };
            err = esp_timer_create(&timerArgs, &m_tx_drain_timer[inst]);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "Failed to create CDC%d TX drain timer: %s", inst, esp_err_to_name(err));
                return err;
            }
        }
    }

    m_initialized = true;
    ESP_LOGI(TAG, "USB CDC initialized successfully");
    return ESP_OK;
}

esp_err_t UsbCdc::enableUsbLogs() {
    if (!m_initialized) {
        ESP_LOGE(TAG, "USB CDC not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    ESP_LOGD(TAG, "Redirecting logs to USB CDC");
    esp_err_t err = tinyusb_console_init(TINYUSB_CDC_ACM_0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to redirect logs to USB: %s", esp_err_to_name(err));
        return err;
    }

    return ESP_OK;
}

esp_err_t UsbCdc::disableUsbLogs() {
    if (!m_initialized) {
        ESP_LOGE(TAG, "USB CDC not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    ESP_LOGD(TAG, "Redirecting logs back to UART");
    esp_err_t err = tinyusb_console_deinit(TINYUSB_CDC_ACM_0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to redirect logs back to UART: %s", esp_err_to_name(err));
        return err;
    }

    return ESP_OK;
}

esp_err_t UsbCdc::writeData(const uint8_t* data, size_t length, uint8_t instance) {
    if (!m_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    if (!data || length == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    if (instance > 1) {
        ESP_LOGE(TAG, "Invalid CDC instance: %d", instance);
        return ESP_ERR_INVALID_ARG;
    }

    // Nobody to deliver to: drop quietly so callers don't treat it as backpressure.
    if (!tud_mounted()) {
        ESP_LOGV(TAG, "USB not mounted, dropping %zu bytes", length);
        return ESP_OK;
    }
    const bool connected = tud_cdc_n_connected(instance);
    if (!connected && m_require_dtr) {
        ESP_LOGV(TAG, "CDC%d not connected (DTR=0), dropping %zu bytes (require_dtr)", instance, length);
        return ESP_OK;
    }

    const tinyusb_cdcacm_itf_t cdc_itf = toCdcItf(instance);

    // Serialize the entire TX sequence (ring drain + capacity check + enqueue +
    // flush) for this instance under a single lock, so the ordering invariant
    // "ring residue flushes before new data" holds against every other producer
    // (CdcSerialHandler::sendMessage on radio_task, dispatch contexts via
    // sendToSource, txTimeoutTask, the drain timer) and the capacity checked is
    // the capacity written into. Everything done under the lock is non-blocking:
    // write_queue/write_flush(0) only move bytes into the TinyUSB FIFO.
    TxLock lock(m_tx_mutex[instance]);
    if (!lock.held()) {
        ESP_LOGW(TAG, "CDC%d TX lock unavailable, dropping %zu bytes", instance, length);
        return ESP_ERR_INVALID_STATE;
    }

    // Push residue from earlier writes first so it precedes the new data.
    (void)txDequeueToUsbLocked(instance);

    // New data may go straight to the FIFO only when the ring is empty; with
    // residue left it must queue behind it, or it would overtake it as soon as
    // the host frees FIFO space.
    const bool ringEmpty = (m_tx_tail[instance] == m_tx_head[instance]);
    const size_t fifoRoom = ringEmpty ? tud_cdc_n_write_available(instance) : 0;
    const size_t ringRoom = txRingRoom(instance, connected);

    // All or nothing: a CAT frame is either queued whole or not at all. Only
    // the TinyUSB task drains the FIFO meanwhile, so room can only grow.
    if (length > fifoRoom + ringRoom) {
        ESP_LOGV(TAG, "CDC%d no room for %zu bytes (fifo %zu, ring %zu)", instance, length, fifoRoom, ringRoom);
        return ESP_ERR_NO_MEM;
    }

    const size_t written = ringEmpty ? tinyusb_cdcacm_write_queue(cdc_itf, data, length) : 0;
    if (written < length) {
        if (!txEnqueue(instance, data + written, length - written)) {
            // Unreachable while the capacity invariant above holds.
            ESP_LOGE(TAG, "CDC%d ring overflow after capacity check: %zu of %zu bytes lost",
                     instance, length - written, length);
            return ESP_FAIL;
        }
        // Residue is now in the ring: arm the drain timer so it goes out even
        // if no further write follows. A fresh write is a sign of life from the
        // producer, so restart from the fast interval.
        m_tx_drain_interval_us[instance] = kTxDrainRetryUs;
        armDrainTimer(instance);
    }

    (void)tinyusb_cdcacm_write_flush(cdc_itf, 0);
    // The flush may have freed FIFO space; move more residue across.
    (void)txDequeueToUsbLocked(instance);
    return ESP_OK;
}

esp_err_t UsbCdc::writeString(const char* str, uint8_t instance) {
    if (!str) {
        return ESP_ERR_INVALID_ARG;
    }
    
    size_t length = strlen(str);
    return writeData(reinterpret_cast<const uint8_t*>(str), length, instance);
}

void UsbCdc::onLineStateChanged(uint8_t instance, bool dtr) {
    if (instance > 1) {
        return;
    }
    const bool wasOpen = m_host_dtr[instance];
    m_host_dtr[instance] = dtr;
    if (dtr == wasOpen) {
        // Only a DTR edge opens or closes the port. An RTS change while open
        // (some apps key PTT with RTS) must not discard pending frames.
        return;
    }

    // A host app just opened or closed the port. Whatever is still buffered
    // was meant for nobody or for the app that left (lenient no-DTR mode keeps
    // buffering AI traffic), so it must not be replayed to the next client.
    const char* const edge = dtr ? "opened" : "closed";
    TxLock lock(m_tx_mutex[instance], kPortOpenLockWait);
    if (!lock.held()) {
        ESP_LOGW(TAG, "CDC%d %s by host; TX lock busy, stale TX not discarded", instance, edge);
        return;
    }
    const size_t staleRing = txBuffered(instance);
    const size_t staleFifo = CFG_TUD_CDC_TX_BUFSIZE - tud_cdc_n_write_available(instance);
    m_tx_head[instance] = 0;
    m_tx_tail[instance] = 0;
    (void)tud_cdc_n_write_clear(instance);
    m_tx_drain_interval_us[instance] = kTxDrainRetryUs;
    ESP_LOGI(TAG, "CDC%d %s by host; discarded %zu stale TX bytes", instance, edge, staleRing + staleFifo);
}

void UsbCdc::onBusStateChanged() {
    // After a mount/unmount the host has forgotten the line state, so the next
    // DTR assert is a fresh port open.
    m_host_dtr[0] = false;
    m_host_dtr[1] = false;
}

size_t UsbCdc::txFreeSpace(uint8_t instance) {
    const size_t head = m_tx_head[instance];
    const size_t tail = m_tx_tail[instance];
    if (head >= tail) {
        return (TX_BUFFER_SIZE - (head - tail) - 1);
    } else {
        return (tail - head - 1);
    }
}

size_t UsbCdc::txBuffered(uint8_t instance) {
    const size_t head = m_tx_head[instance];
    const size_t tail = m_tx_tail[instance];
    if (head >= tail) return head - tail;
    return TX_BUFFER_SIZE - (tail - head);
}

size_t UsbCdc::txContigAvailable(uint8_t instance) {
    const size_t head = m_tx_head[instance];
    const size_t tail = m_tx_tail[instance];
    if (tail <= head) {
        return TX_BUFFER_SIZE - head;
    } else {
        return tail - head - 1;
    }
}

size_t UsbCdc::txRingRoom(uint8_t instance, bool connected) {
    const size_t free = txFreeSpace(instance);
    if (connected) {
        return free;
    }
    // No DTR (lenient mode): nobody may be reading, so cap that backlog at 3/4
    // of the ring to bound how much old traffic a never-DTR host can receive.
    constexpr size_t kDisconnectedReserve = TX_BUFFER_SIZE / 4;
    return free > kDisconnectedReserve ? free - kDisconnectedReserve : 0;
}

bool UsbCdc::txEnqueue(uint8_t instance, const uint8_t* data, size_t len) {
    if (len > txFreeSpace(instance)) {
        return false;
    }
    while (len > 0) {
        const size_t contig = txContigAvailable(instance);
        const size_t chunk = (len < contig) ? len : contig;
        memcpy(&m_tx_buf[instance][m_tx_head[instance]], data, chunk);
        m_tx_head[instance] = (m_tx_head[instance] + chunk) % TX_BUFFER_SIZE;
        data += chunk;
        len -= chunk;
    }
    return true;
}

// Caller MUST already hold m_tx_mutex[instance]. All work here is non-blocking:
// write_queue/write_flush(0) only move bytes into the TinyUSB FIFO.
size_t UsbCdc::txDequeueToUsbLocked(uint8_t instance) {
    if (!tud_mounted()) return 0;
    // Gate on connection only when DTR is required; in lenient mode (the
    // TS-590SG default) TinyUSB itself does not gate IN transfers on DTR, so
    // hosts that never assert DTR must still get the ring drained.
    if (!tud_cdc_n_connected(instance) && m_require_dtr) return 0;
    size_t moved = 0;
    const tinyusb_cdcacm_itf_t cdc_itf = toCdcItf(instance);
    while (m_tx_tail[instance] != m_tx_head[instance]) {
        size_t tail = m_tx_tail[instance];
        size_t head = m_tx_head[instance];
        size_t contig = (head >= tail) ? (head - tail) : (TX_BUFFER_SIZE - tail);
        if (contig == 0) break;
        size_t written = tinyusb_cdcacm_write_queue(cdc_itf, &m_tx_buf[instance][tail], contig);
        if (written == 0) {
            break; // USB queue full
        }
        moved += written;
        m_tx_tail[instance] = (tail + written) % TX_BUFFER_SIZE;
    }
    // Attempt non-blocking flush to move data downstream
    (void)tinyusb_cdcacm_write_flush(cdc_itf, 0);
    if (m_tx_tail[instance] != m_tx_head[instance]) {
        // Ring still holds residue (USB queue full or still disconnected in
        // lenient mode): make sure the drain timer is armed so it gets pushed
        // out even without another writeData() call or a DTR change. Arms at
        // the current backoff interval; the timer callback owns growing or
        // resetting that interval based on progress (see its comment).
        armDrainTimer(instance);
    }
    return moved;
}

void UsbCdc::armDrainTimer(uint8_t instance) {
    if (m_tx_drain_timer[instance] == nullptr) {
        return;
    }
    const esp_err_t err = esp_timer_start_once(m_tx_drain_timer[instance], m_tx_drain_interval_us[instance]);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGD(TAG, "CDC%d drain timer arm failed: %s", instance, esp_err_to_name(err));
    }
}

void UsbCdc::txDrainTimerCallback(void* arg) {
    // Runs on the shared esp_timer task: must never block. Try-lock only; if
    // some writer/drainer currently holds m_tx_mutex[instance], just re-arm
    // and retry shortly rather than stalling every other esp_timer callback
    // in the firmware behind a portMAX_DELAY wait.
    const uint8_t instance = static_cast<uint8_t>(reinterpret_cast<uintptr_t>(arg));
    if (m_tx_mutex[instance] == nullptr) {
        return;
    }
    TxLock lock(m_tx_mutex[instance], 0);
    if (!lock.held()) {
        // Lost the try-lock race: not a real drain attempt, so just re-arm at
        // whatever interval is currently in effect (the holder's own
        // drain/enqueue path doesn't know the timer fired).
        armDrainTimer(instance);
        return;
    }
    const size_t moved = txDequeueToUsbLocked(instance);
    // txDequeueToUsbLocked() already re-armed (at the interval that was
    // current before this update) if residue remains; the new interval
    // computed here takes effect on that next fire. Any progress means the
    // host is reading, so reset to the fast interval; zero progress (FIFO
    // full, or still disconnected in lenient mode with nobody listening)
    // backs off exponentially up to the cap so an unattended connection
    // doesn't cost 500 esp_timer wakeups/sec per instance forever.
    if (moved > 0) {
        m_tx_drain_interval_us[instance] = kTxDrainRetryUs;
    } else {
        const uint32_t doubled = m_tx_drain_interval_us[instance] * 2;
        m_tx_drain_interval_us[instance] = (doubled > kTxDrainRetryMaxUs) ? kTxDrainRetryMaxUs : doubled;
    }
}

esp_err_t UsbCdc::initControlPins() {
    if (m_control_pins_initialized) {
        ESP_LOGW(TAG, "Control pins already initialized");
        return ESP_OK;
    }

#if defined(CONFIG_IDF_TARGET_ESP32S3)
    ESP_LOGI(TAG, "Initializing USB CDC control pin (DTR: %d)", PIN_USB_DTR);

    // Configure DTR as output (Data Terminal Ready)
    gpio_config_t dtr_config = {
        .pin_bit_mask = 1ULL << PIN_USB_DTR,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&dtr_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure DTR pin: %s", esp_err_to_name(err));
        return err;
    }

    // Initialize DTR to inactive state (low)
    gpio_set_level(static_cast<gpio_num_t>(PIN_USB_DTR), 0);
    m_dtr_state = false;

    m_control_pins_initialized = true;
    ESP_LOGI(TAG, "USB CDC control pins initialized successfully");
#else
    ESP_LOGW(TAG, "Control pins only supported on ESP32-S3");
#endif

    return ESP_OK;
}

esp_err_t UsbCdc::setDTR(bool state) {
    if (!m_control_pins_initialized) {
        ESP_LOGE(TAG, "Control pins not initialized");
        return ESP_ERR_INVALID_STATE;
    }

#if defined(CONFIG_IDF_TARGET_ESP32S3)
    ESP_LOGD(TAG, "Setting DTR to %s", state ? "HIGH" : "LOW");
    gpio_set_level(static_cast<gpio_num_t>(PIN_USB_DTR), state ? 1 : 0);
    m_dtr_state = state;
    return ESP_OK;
#else
    ESP_LOGW(TAG, "DTR control only supported on ESP32-S3");
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

esp_err_t UsbCdc::setRTS(bool state) {
    if (!m_control_pins_initialized) {
        ESP_LOGE(TAG, "Control pins not initialized");
        return ESP_ERR_INVALID_STATE;
    }

#if defined(CONFIG_IDF_TARGET_ESP32S3)
    ESP_LOGD(TAG, "Setting RTS to %s", state ? "HIGH" : "LOW");
    gpio_set_level(static_cast<gpio_num_t>(PIN_USB_RTS), state ? 1 : 0);
    m_rts_state = state;
    return ESP_OK;
#else
    ESP_LOGW(TAG, "RTS control only supported on ESP32-S3");
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

bool UsbCdc::getCTS() {
    if (!m_control_pins_initialized) {
        ESP_LOGE(TAG, "Control pins not initialized");
        return false;
    }

#if defined(CONFIG_IDF_TARGET_ESP32S3)
    int level = gpio_get_level(static_cast<gpio_num_t>(PIN_USB_CTS));
    ESP_LOGD(TAG, "CTS level: %d", level);
    return level == 1;
#else
    ESP_LOGW(TAG, "CTS reading only supported on ESP32-S3");
    return false;
#endif
}

bool UsbCdc::getDTR() {
    return m_dtr_state;
}

bool UsbCdc::getRTS() {
    return m_rts_state;
}

bool UsbCdc::isConnected() { return tud_mounted() && tud_cdc_n_connected(0); }
bool UsbCdc::isConnected(uint8_t instance) { return tud_mounted() && tud_cdc_n_connected(instance); }

void UsbCdc::setRxCallback(RxCallback cb) {
    m_rx_callback = cb;
}

UsbCdc::TxCallback UsbCdc::setTxCallback(TxCallback cb) {
    TxCallback previous = m_tx_callback;
    m_tx_callback = cb;
    return previous;
}

void UsbCdc::notifyRxAvailable(uint8_t instance) {
    if (m_rx_callback) {
        m_rx_callback(instance);
    }
}

void UsbCdc::notifyTxMirrored(uint8_t instance, const uint8_t* data, size_t length) {
    if (m_tx_callback && data != nullptr && length > 0) {
        m_tx_callback(instance, data, length);
    }
}
