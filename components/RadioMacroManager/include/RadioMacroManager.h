#pragma once

#include <array>
#include <atomic>
#include <string>
#include <string_view>
#include <vector>
#include <cstdint>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

namespace radio {

class RadioManager;

/**
 * @brief Unified macro execution engine for all macro types
 *
 * RadioMacroManager handles both:
 * 1. Semantic macros: Complex, stateful operations (transverter, split, band change)
 * 2. User-defined macros: Stored CAT command sequences assigned to F-buttons
 *
 * All macros use the proper command system through CATHandler for consistency
 * and proper state management.
 *
 * Examples:
 * - Transverter mode: Enable transverter menu + configure antennas + DRV out
 * - User macro: "FA00014074000|MD2|DA1" -> switch to 20M FT8
 */
class RadioMacroManager {
public:
    /**
     * @brief Construct RadioMacroManager with RadioManager dependency
     *
     * Creates the "macro_async" worker task and its queue from static buffers
     * owned by this object, so construction cannot fail for lack of heap.
     *
     * @param radioManager Reference to RadioManager for dispatching commands
     */
    explicit RadioMacroManager(RadioManager& radioManager);
    ~RadioMacroManager();

    // Non-copyable, non-movable (owns a FreeRTOS task + queue)
    RadioMacroManager(const RadioMacroManager&) = delete;
    RadioMacroManager& operator=(const RadioMacroManager&) = delete;

    // =========================================================================
    // Semantic Macros (hardcoded complex operations)
    // =========================================================================

    /**
     * @brief Execute transverter mode macro
     *
     * Configures the radio for transverter operation by:
     * - Setting EX056 menu item (transverter enable/disable)
     * - Configuring RX antenna (AN00x)
     * - Setting DRV out (AN99x)
     *
     * @param enable true to enable transverter mode, false to disable
     * @return true if all commands executed successfully
     */
    bool executeTransverterMacro(bool enable);

    /**
     * @brief Execute band change macro (future implementation)
     * @param band Target band index
     * @return true if successful
     */
    bool executeBandChangeMacro(int band);

    /**
     * @brief Execute contest mode macro (future implementation)
     * @return true if successful
     */
    bool executeContestModeMacro();

    /**
     * @brief Enable/disable split operation as a macro
     *
     * Uses FR/FT (and optional VV) to configure RX/TX VFOs for split without
     * exposing CAT details to UI code.
     *
     * @param enable true to enable split (RX=A, TX=B), false to disable (RX=A, TX=A)
     * @param copyVfoBeforeEnable if true, issue VV; prior to enabling to copy A→B
     * @return true if command sequence was dispatched
     */
    bool executeSplitMacro(bool enable, bool copyVfoBeforeEnable = true);

    // =========================================================================
    // User-Defined Macros (stored in MacroStorage)
    // =========================================================================

    /**
     * @brief Enqueue an F-button slot macro for execution on the macro worker
     *
     * The single entry point for user macros (F-keys and CAT MXE). All runs
     * execute one at a time on the "macro_async" worker, so command streams
     * never interleave, and the caller (ButtonTask or a dispatch handler
     * holding the dispatch lock) returns immediately. Each inner CAT command
     * re-enters dispatchMessage individually, holding the lock only briefly.
     *
     * Requests made from the worker itself (a macro containing MXE) are
     * rejected, so a macro cannot re-queue itself or form a cycle.
     *
     * Slots 0-5: F1-F6 short press. Slots 6-11: F1-F6 long press.
     *
     * @param slot Slot number (0-11)
     * @return ESP_OK if enqueued, ESP_ERR_INVALID_ARG for a bad slot,
     *         ESP_ERR_INVALID_STATE if called from macro execution,
     *         ESP_ERR_NO_MEM if the queue is full
     */
    esp_err_t executeSlotAsync(uint8_t slot);

    // =========================================================================
    // State and Diagnostics
    // =========================================================================

    /**
     * @brief Check if a semantic macro can be safely executed
     * @param macroName Name of the macro to check
     * @return true if macro can be executed safely
     */
    static bool canExecuteMacro(std::string_view macroName);

    /**
     * @brief Get last error message from a failed semantic macro
     * @return Error message string, empty if no error
     */
    std::string getLastError() const { return lastError_.load(std::memory_order_acquire); }

private:
    RadioManager& radioManager_;
    // Points at a string literal (static storage), so concurrent set/get can
    // never tear or free a buffer the reader is using.
    std::atomic<const char*> lastError_{""};

    // Macro worker: every user macro run (F-key or MXE) is queued here and
    // executed one at a time by executeSlot() on this task, off the dispatch
    // lock. Queue items are slot indices. Buffers are members so creation is
    // static and cannot fail.
    static constexpr size_t kAsyncQueueDepth = 4;
    static constexpr uint32_t kAsyncTaskStackBytes = 4096;  // IDF: stack depth in bytes
    static constexpr UBaseType_t kAsyncTaskPriority = 5;
    StaticQueue_t asyncQueueBuffer_{};
    std::array<uint8_t, kAsyncQueueDepth * sizeof(uint8_t)> asyncQueueStorage_{};
    StaticTask_t asyncTaskTcb_{};
    std::array<StackType_t, kAsyncTaskStackBytes> asyncTaskStack_{};
    QueueHandle_t asyncQueue_ = nullptr;
    TaskHandle_t asyncTaskHandle_ = nullptr;
    static void asyncWorkerTask(void* pvParameters);

    /**
     * @brief Execute the macro assigned to an F-button slot (worker task only)
     * @param slot Slot number (0-11)
     * @return ESP_OK if executed, ESP_ERR_NOT_FOUND if no macro assigned
     */
    esp_err_t executeSlot(uint8_t slot);

    /**
     * @brief Execute a user-defined macro by ID (worker task only)
     *
     * Commands are separated by '|' in storage and executed with ';' terminator.
     *
     * @param macroId ID of macro to execute (1-50)
     * @return ESP_OK if execution successful, ESP_ERR_NOT_FOUND if macro not found
     */
    esp_err_t executeUserMacro(uint8_t macroId);

    /**
     * @brief Send a sequence of commands as an atomic operation
     * @param commands Vector of command strings to send
     * @param delayMs Delay between commands in milliseconds (default 20ms)
     * @return true if all commands sent successfully
     */
    bool sendCommandSequence(const std::vector<std::string>& commands, int delayMs = 20) const;

    /**
     * @brief Execute a single CAT command
     * @param command Command string (with or without trailing semicolon)
     * @return ESP_OK on success, ESP_ERR_TIMEOUT on dispatch failure
     */
    esp_err_t executeSingleCommand(const std::string& command);

    /**
     * @brief Parse pipe-separated command string into vector
     * @param commands Pipe-separated command string (e.g., "FA00014074000|MD2|DA1")
     * @return Vector of individual command strings
     */
    static std::vector<std::string> parseCommandSequence(const std::string& commands);

    /**
     * @brief Validate basic radio state before macro execution
     * @return true if radio is in a valid state for macro execution
     */
    static bool validateRadioState();

    /**
     * @brief Set error message for failed operations
     * @param error String literal (must have static storage duration)
     */
    void setError(const char* error);

    // Transverter macro helpers
    static std::vector<std::string> readTransverterState();
    static std::vector<std::string> generateTransverterCommands(bool enable, RadioManager& radioManager);

    static constexpr const char* TAG = "RadioMacroManager";
};

} // namespace radio
