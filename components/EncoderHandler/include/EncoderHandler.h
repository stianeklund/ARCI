#pragma once

#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
// ReSharper disable once CppUnusedIncludeDirective
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "../../RadioCore/include/RadioManager.h" // Include RadioManager header
#include "static_task_join.h"
#include <atomic>

// Mode enumeration for type safety and readability
enum class Mode : uint8_t { LSB = 1, USB = 2, CW = 3, FM = 4, AM = 5, FSK = 6 };

class EncoderHandler {
public:
    EncoderHandler(gpio_num_t pinA, gpio_num_t pinB, radio::RadioManager *radioManager);
    ~EncoderHandler();

    // The PCNT unit, the wake ISRs and the task all hold `this`.
    EncoderHandler(const EncoderHandler &) = delete;
    EncoderHandler &operator=(const EncoderHandler &) = delete;
    EncoderHandler(EncoderHandler &&) = delete;
    EncoderHandler &operator=(EncoderHandler &&) = delete;

    /// Claims a PCNT unit, two channels and the wake ISRs on both pins. On failure
    /// everything claimed so far is released and the knob stays inert.
    /// ESP_ERR_INVALID_STATE if setup() already succeeded on this instance.
    esp_err_t setup();
    /// Starts the encoder task; does nothing unless setup() succeeded.
    void start();
    void stop();
    void task(bool movementDetected);

    // True while a tuning gesture is in progress (used by tests)
    bool isTuning() const { return m_isTuning; }

private:
    const gpio_num_t m_pinA;
    const gpio_num_t m_pinB;
    radio::RadioManager *m_radioManager; // Pointer to the RadioManager object
    TaskHandle_t m_taskHandle;
    StaticSemaphore_t m_movementSemaphoreBuffer{};
    SemaphoreHandle_t m_movementSemaphore; // Given by the wake ISR and by stop()
    StaticTaskJoin m_taskJoin;             // stop() waits here until the task has parked
    std::atomic<bool> m_running{false};

    std::atomic<int64_t> m_lastMovementTime; // Written by the wake ISR, read by the task
    int64_t m_lastUpdateTime;                // Tracks time of the last sent update for throttling
    bool m_isTuning;                         // Usb flag to track when encoder is actively being turned
    int8_t m_cachedTuneVfo;                  // VFO latched at start of turn (0=A,1=B,-1=unset)

    // TS-590SG emulation fields - RMS20-250-201 encoder
    // x4 quadrature decoding: 250 P/R × 4 edges (A rise/fall, B rise/fall) = 1000 total edges/rev
    static constexpr int RAW_EDGES_PER_REV = 1000;
    static constexpr int PULSES_PER_REV = 250; // Logical pulses per rev (TS-590SG Menu 13 = 250)
    static_assert(RAW_EDGES_PER_REV % PULSES_PER_REV == 0, "edges per pulse must be whole");
    int32_t m_edgeRemainder; // Fractional edge accumulator for pulse conversion

    // Simplified acceleration (discrete bands with hysteresis)
    uint8_t m_accelBand;        // 0..4 discrete bands
    int64_t m_lastSampleTimeUs; // Time of last window sample

    // Edge counting validation (debug only)
    volatile uint32_t m_edgeCountForValidation{0};
    volatile int64_t m_lastValidationResetTime{0};

    // Frequency validation helpers
    bool isValidFrequency(uint64_t frequency, uint64_t currentVfoBaseFreq) const;
    uint64_t clampToValidFrequency(uint64_t frequency, uint64_t currentVfoBaseFreq) const;

    // TS-590SG authentic step calculation
    int pickKenwoodStepHz(bool fine, Mode mode) const;

    // Simplified acceleration helpers
    int updateAccelBandDiscrete(float rps, int64_t nowUs);
    int32_t selectStepDiscrete(bool fine, Mode mode) const;
    uint64_t snapToStepGrid(uint64_t frequency, int32_t stepSize) const;

    esp_err_t configureHardware();
    // Removes the wake ISRs and waits until no core can still be running one.
    void removeWakeIsrs();
    void releasePcnt();

    [[noreturn]] static void encoderTask(void *arg);
    // Lightweight GPIO ISR that wakes the task on any edge; PCNT does the counting
    static void IRAM_ATTR wakeIsrHandler(void *arg);

    // PCNT (pulse counter) quadrature decoding
    pcnt_unit_handle_t m_pcntUnit = nullptr;
    pcnt_channel_handle_t m_pcntChannelA = nullptr; // A edges, B level
    pcnt_channel_handle_t m_pcntChannelB = nullptr; // B edges, A level
    bool m_pcntEnabled = false;                     // pcnt_unit_enable() succeeded; must disable before delete
    bool m_wakeIsrAddedA = false;
    bool m_wakeIsrAddedB = false;
    bool m_pcntReady = false; // Set once setup() has the PCNT unit counting
    int m_lastPcntCount = 0;
};
