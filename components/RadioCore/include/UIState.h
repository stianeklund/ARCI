#pragma once

#include <atomic>
#include <cstdint>

namespace radio {

/**
     * @brief UI control types for panel-display interaction
     * These define which parameter is being adjusted via the UI overlay
     */
enum class UIControl : uint8_t {
    None = 0,             // No UI active
    Power = 1,            // PC - RF output power (5-100W)
    CarrierLevel = 2,     // ML - TX Monitor/Carrier level (0-20)
    AfGain = 3,           // AG - AF gain (0-255)
    RfGain = 4,           // RG - RF gain (0-255)
    MicGain = 5,          // MG - Microphone gain (0-100)
    NrLevel = 6,          // RL - NR1 level (1-10)
    NbLevel = 7,          // NL - Noise Blanker level (1-10)
    Nr2Speed = 8,         // RL - NR2 SPAC speed (0-9, 2-20ms)
    ProcInputLevel = 9,   // PL - Speech processor input level (0-100)
    ProcOutputLevel = 10, // PL - Speech processor output level (0-100)
    NotchFrequency = 11,  // BP - Manual notch frequency (0-127)
    IfShift = 12,         // IS - IF shift (0-9999 Hz, CW/CW-R only)
    RitXitOffset = 13,    // RU/RD - RIT/XIT offset (-9999 to +9999 Hz)
    DataMode = 14,        // DA - Data mode ON/OFF toggle (0=OFF, 1=ON)
    CwCarrierLevel = 15,  // CG - CW carrier level (0-100%)
    KeyingSpeed = 16,     // KS - CW keying speed (4-60 WPM)
};

/**
     * @brief UI state for panel-display overlay interactions
     * Tracks when a UI adjustment mode is active (e.g., power slider)
     *
     * Owner: radio::PanelUiController (RadioManager::uiState()). Lock: the dispatch lock
     * (RadioManager::lockDispatch).
     * Every write, and every read that feeds a dispatch, runs under it; UICommandHandler
     * writes it as a dispatch handler, which already holds the lock. The fields are atomic
     * only so isActive() can be read without the lock as a routing hint.
     */
struct UIState {
    std::atomic<uint8_t> activeControl{0};                  // UIControl enum value
    std::atomic<int16_t> currentValue{0};                   // Current displayed value
    std::atomic<int16_t> minValue{0};                       // Minimum allowed value
    std::atomic<int16_t> maxValue{100};                     // Maximum allowed value
    std::atomic<int16_t> stepSize{1};                       // Step size for encoder adjustments
    std::atomic<uint64_t> activationTime{0};                // When UI mode was entered
    std::atomic<uint64_t> lastUpdateTime{0};                // Last encoder/value update
    std::atomic<uint64_t> timeoutUs{UI_TIMEOUT_DEFAULT_US}; // Configurable timeout

    // UI timeout defaults
    static constexpr uint64_t UI_TIMEOUT_DEFAULT_US = 5000000; // 5 seconds (default)
    static constexpr uint64_t UI_TIMEOUT_SHORT_US = 2000000;   // 2 seconds (for transient displays like IF shift)

    bool isActive() const
    {
        return activeControl.load(std::memory_order_relaxed) != static_cast<uint8_t>(UIControl::None);
    }

    UIControl getActiveControl() const { return static_cast<UIControl>(activeControl.load(std::memory_order_relaxed)); }

    bool isTimedOut(uint64_t currentTime) const
    {
        if (!isActive()) return false;
        uint64_t lastUpdate = lastUpdateTime.load(std::memory_order_relaxed);
        uint64_t timeout = timeoutUs.load(std::memory_order_relaxed);
        return lastUpdate > 0 && (currentTime - lastUpdate) > timeout;
    }

    void clear()
    {
        activeControl.store(static_cast<uint8_t>(UIControl::None), std::memory_order_relaxed);
        currentValue.store(0, std::memory_order_relaxed);
        activationTime.store(0, std::memory_order_relaxed);
        lastUpdateTime.store(0, std::memory_order_relaxed);
        timeoutUs.store(UI_TIMEOUT_DEFAULT_US, std::memory_order_relaxed);
    }
};

} // namespace radio
