#pragma once

#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_err.h"
#include <atomic>
#include <cstdint>
#include <functional>

// Forward declaration
class TCA9548Handler;

/**
 * @brief PCF8575 16-bit I2C GPIO Expander Handler with Interrupt Support
 *
 * Manages the PCF8575 I/O expander that carries both EC11E dual-axis encoders.
 * Uses interrupt-driven change detection for minimal latency and reports every
 * changed pin to a callback; decoding is done by MultiEncoderHandler.
 */
class PCF8575Handler {
public:
    /**
     * @brief Pin change callback
     * @param pinNumber Pin that changed (0-15)
     * @param newState New pin state (true=high, false=low)
     */
    using PinChangeCallback = std::function<void(uint8_t pinNumber, bool newState)>;

    /**
     * @brief Called from the interrupt task at least every POLL_INTERVAL_MS
     * @param pins Last read 16-bit pin state
     */
    using PollCallback = std::function<void(uint16_t pins)>;
    static constexpr uint32_t POLL_INTERVAL_MS = 20;

    /**
     * @brief Construct PCF8575 handler
     * @param i2cAddr I2C address (default 0x20)
     * @param interruptPin ESP32 GPIO for interrupt line (default GPIO_NUM_NC for polling)
     */
    explicit PCF8575Handler(uint8_t i2cAddr = 0x20, gpio_num_t interruptPin = GPIO_NUM_NC);
    ~PCF8575Handler();

    /**
     * @brief Initialize PCF8575 on given I2C bus
     * @param i2cBusHandle Handle to initialized I2C master bus
     * @return ESP_OK on success
     */
    esp_err_t initialize(i2c_master_bus_handle_t i2cBusHandle);

    /**
     * @brief Set pin mode (input=true, output=false)
     * @param pinNumber Pin number (0-15)
     * @param isInput true for input, false for output
     * @return ESP_OK on success
     */
    esp_err_t setPinMode(uint8_t pinNumber, bool isInput);

    /**
     * @brief Read all 16 pins at once
     * @param pins Output: 16-bit pin state (bit 0 = P0, bit 15 = P15)
     * @return ESP_OK on success
     */
    esp_err_t readAllPins(uint16_t &pins);

    /**
     * @brief Register the callbacks for pin changes (interrupt-driven) and for time-based
     *        input handling such as debounce. Both run on the interrupt task.
     * @param changeCallback Called for every changed pin
     * @param pollCallback Called periodically, changed or not
     */
    void setCallbacks(PinChangeCallback changeCallback, PollCallback pollCallback);

    /**
     * @brief Get last read pin states
     * @return 16-bit pin state
     */
    uint16_t getLastPinStates() const { return m_lastPinState; }

    /**
     * @brief Set I2C multiplexer channel for this device
     * @param muxHandler Pointer to TCA9548 handler
     * @param channel Channel number (0-7)
     */
    void setMuxChannel(TCA9548Handler *muxHandler, uint8_t channel);

private:
    static constexpr uint16_t MAX_PINS = 16;

    uint8_t m_i2cAddr;
    gpio_num_t m_interruptPin;
    i2c_master_bus_handle_t m_i2cBusHandle;
    i2c_master_dev_handle_t m_i2cDevHandle;

    bool m_initialized;
    bool m_useInterrupt;

    // Pin state tracking
    uint16_t m_outputMask;   // 1 = output (drive), 0 = input (high-Z)
    uint16_t m_outputState;  // Output pin states (no output pins are driven today: all high)
    uint16_t m_lastPinState; // Last read input state

    // Interrupt handling
    TaskHandle_t m_taskHandle;
    SemaphoreHandle_t m_interruptSemaphore;
    PinChangeCallback m_changeCallback;
    PollCallback m_pollCallback;
    // Publishes the callbacks to the interrupt task. The task starts in
    // initialize() but the callbacks are registered later (setCallbacks),
    // so the task must not touch a half-assigned std::function. Set with
    // release AFTER both are assigned; checked with acquire before
    // invocation. One-shot publish: the callbacks are registered exactly once.
    std::atomic<bool> m_callbackReady{false};

    // I2C multiplexer support
    TCA9548Handler *m_muxHandler;
    uint8_t m_muxChannel;

    esp_err_t writePort(uint16_t value);
    esp_err_t readPort(uint16_t &value);
    void processChanges(uint16_t newState, uint16_t oldState);

    static void IRAM_ATTR interruptHandler(void *arg);
    static void interruptTask(void *param);
};
