#include "include/RadioMacroManager.h"
#include "../RadioCore/include/CATHandler.h"
#include "esp_log.h"
#include "RadioManager.h"
#include "MacroStorage.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <algorithm>
#include <array>
#include <cstring>

namespace radio {

namespace {

// pdMS_TO_TICKS truncates: at CONFIG_FREERTOS_HZ=100 anything below 10 ms is
// 0 ticks, and vTaskDelay(0) does not block. Round up to one tick so every
// requested pause actually yields.
constexpr TickType_t ticksAtLeastOne(const uint32_t ms) {
    const TickType_t ticks = pdMS_TO_TICKS(ms);
    return ticks > 0 ? ticks : 1;
}

constexpr uint32_t kMinCommandYieldMs = 5;
constexpr uint32_t kUserMacroCommandGapMs = 50;

}  // namespace

RadioMacroManager::RadioMacroManager(RadioManager &radioManager)
    : radioManager_(radioManager) {
    // Static buffers, so neither call can fail. main.cpp owns this object as a
    // file-scope global: this runs during static initialisation, before the
    // scheduler starts, and the worker begins running once it does.
    asyncQueue_ = xQueueCreateStatic(kAsyncQueueDepth, sizeof(uint8_t), asyncQueueStorage_.data(),
                                     &asyncQueueBuffer_);
    asyncTaskHandle_ = xTaskCreateStatic(asyncWorkerTask, "macro_async", kAsyncTaskStackBytes, this,
                                         kAsyncTaskPriority, asyncTaskStack_.data(), &asyncTaskTcb_);
    configASSERT(asyncQueue_ != nullptr && asyncTaskHandle_ != nullptr);
}

RadioMacroManager::~RadioMacroManager() {
    if (asyncTaskHandle_ != nullptr) {
        vTaskDelete(asyncTaskHandle_);
        asyncTaskHandle_ = nullptr;
    }
    if (asyncQueue_ != nullptr) {
        vQueueDelete(asyncQueue_);
        asyncQueue_ = nullptr;
    }
}

void RadioMacroManager::asyncWorkerTask(void *pvParameters) {
    auto *self = static_cast<RadioMacroManager *>(pvParameters);
    uint8_t slot = 0;
    while (true) {
        if (xQueueReceive(self->asyncQueue_, &slot, portMAX_DELAY) == pdTRUE) {
            // Runs OUTSIDE the dispatch lock. Each inner CAT command still goes
            // through dispatchMessage individually, acquiring/releasing the lock
            // briefly per command rather than holding it for the whole macro.
            self->executeSlot(slot);
        }
    }
}

esp_err_t RadioMacroManager::executeSlotAsync(uint8_t slot) {
    if (slot >= storage::kMacroSlotCount) {
        ESP_LOGW(TAG, "Rejecting invalid macro slot index %u (valid: 0-%zu)", slot,
                 storage::kMacroSlotCount - 1);
        return ESP_ERR_INVALID_ARG;
    }
    // dispatchMessage runs handlers synchronously on the calling task, so an MXE
    // inside a macro reaches here on the worker. Queuing it would let a macro
    // re-queue itself forever (the worker never blocks), starving lower tasks.
    if (xTaskGetCurrentTaskHandle() == asyncTaskHandle_) {
        ESP_LOGW(TAG, "Rejecting slot %u: a macro cannot start another macro", slot + 1);
        return ESP_ERR_INVALID_STATE;
    }
    if (xQueueSend(asyncQueue_, &slot, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Macro queue full - rejecting slot %u", slot + 1);
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

    bool RadioMacroManager::executeTransverterMacro(const bool enable) {
        ESP_LOGI(TAG, "Executing transverter macro: %s", enable ? "ENABLE" : "DISABLE");

        if (!validateRadioState()) {
            setError("Radio not in valid state for transverter macro");
            return false;
        }

        // Set macro-in-progress flag to suppress AI coordination during execution
        auto &state = radioManager_.getState();
        state.macroInProgress.store(true);
        ESP_LOGD(TAG, "Macro started: AI coordination suppressed");

        // First read current state to populate cache
        if (const auto readCommands = readTransverterState(); !sendCommandSequence(readCommands)) {
            setError("Failed to read transverter state");
            state.macroInProgress.store(false);
            ESP_LOGD(TAG, "Macro failed: AI coordination restored");
            return false;
        }

        // Wait for read responses to be processed (allow time for radio to respond)
        vTaskDelay(pdMS_TO_TICKS(300));

        // Then generate and send configuration commands based on current state

        if (const auto configCommands = generateTransverterCommands(enable, radioManager_);
            sendCommandSequence(configCommands)) {
            ESP_LOGI(TAG, "Transverter macro executed successfully");
            state.macroInProgress.store(false);
            ESP_LOGD(TAG, "Macro completed: AI coordination restored");
            return true;
        }
        setError("Failed to execute transverter macro command sequence");
        state.macroInProgress.store(false);
        ESP_LOGD(TAG, "Macro failed: AI coordination restored");
        return false;
    }

    bool RadioMacroManager::executeBandChangeMacro(int band) {
        ESP_LOGW(TAG, "Band change macro not yet implemented (band: %d)", band);
        setError("Band change macro not implemented");
        return false;
    }

    bool RadioMacroManager::executeContestModeMacro() {
        ESP_LOGW(TAG, "Contest mode macro not yet implemented");
        setError("Contest mode macro not implemented");
        return false;
    }

    bool RadioMacroManager::executeSplitMacro(bool enable, bool copyVfoBeforeEnable) {
        ESP_LOGD(TAG, "Executing split macro: %s", enable ? "ENABLE" : "DISABLE");

        if (!validateRadioState()) {
            setError("Radio not in valid state for split macro");
            return false;
        }

        // Set macro-in-progress flag to suppress AI coordination during execution
        auto &state = radioManager_.getState();
        state.macroInProgress.store(true);

        std::vector<std::string> commands;
        if (enable) {
            if (copyVfoBeforeEnable) {
                commands.emplace_back("VV;"); // Copy VFO A → VFO B
            }

            if (radioManager_.getRxVfo() == 0) {
                commands.emplace_back("FT1;");
            }
            if (radioManager_.getRxVfo() == 1) {
                commands.emplace_back("FT0;");
            }
        }

        if (!sendCommandSequence(commands)) {
            setError("Failed to execute split macro command sequence");
            state.macroInProgress.store(false);
            return false;
        }

        state.macroInProgress.store(false);
        return true;
    }

    bool RadioMacroManager::canExecuteMacro(std::string_view macroName) {
        if (macroName == "transverter") {
            return validateRadioState();
        }
        if (macroName == "band_change" || macroName == "contest_mode") {
            // Not yet implemented
            return false;
        }

        ESP_LOGW(TAG, "Unknown macro: %.*s", (int)macroName.size(), macroName.data());
        return false;
    }

    bool RadioMacroManager::sendCommandSequence(const std::vector<std::string> &commands, const int delayMs) const {
        ESP_LOGI(TAG, "Sending command sequence of %zu commands", commands.size());

        // Run every command in the sequence, but track whether all of them were
        // accepted so callers (and their error branches) can react to a failure.
        bool allSucceeded = true;
        for (size_t i = 0; i < commands.size(); ++i) {
            const auto &command = commands[i];
            ESP_LOGI(TAG, "Sending command %zu/%zu: %s", i + 1, commands.size(), command.c_str());

            // Use dispatchMessage for proper mutex serialization
            if (!radioManager_.dispatchMessage(radioManager_.getMacroCATHandler(), command)) {
                ESP_LOGW(TAG, "Command %zu/%zu failed to dispatch: %s", i + 1, commands.size(), command.c_str());
                allSucceeded = false;
            }

            // Always yield (at least one tick) so lower-priority tasks such as the
            // TCA8418 keypad keep running during a sequence; between commands the
            // pause is the requested delay.
            const bool isLast = (i + 1 == commands.size());
            const uint32_t pauseMs = isLast ? kMinCommandYieldMs
                                            : std::max(static_cast<uint32_t>(std::max(delayMs, 0)),
                                                       kMinCommandYieldMs);
            vTaskDelay(ticksAtLeastOne(pauseMs));
        }

        if (allSucceeded) {
            ESP_LOGV(TAG, "Command sequence completed successfully");
        } else {
            ESP_LOGW(TAG, "Command sequence completed with dispatch failures");
        }
        return allSucceeded;
    }

    bool RadioMacroManager::validateRadioState() {
        // For now, just return true. In the future, we could check:
        // - Radio is powered on (PS state)
        // - CAT interface is responsive
        // - No critical operations in progress
        // - Valid frequency/mode settings

        ESP_LOGV(TAG, "Radio state validation passed");
        return true;
    }

    void RadioMacroManager::setError(const char *error) {
        lastError_.store(error, std::memory_order_release);
        ESP_LOGW(TAG, "Error: %s", error);
    }

    std::vector<std::string> RadioMacroManager::readTransverterState() {
        ESP_LOGD(TAG, "Generating transverter state read commands");
        return {
            "AN;", // Read antenna/DRV status
            "EX0560000;", // Read EX056: Transverter enable state
            "EX0850000;", // Read EX085: DRV connector function
            "EX0590000;", // Read EX059: HF linear amplifier control
            "EX0600000;", // Read EX060: VHF linear amplifier control
            "XO;" // Read transverter offset (if enabled)
        };
    }

    std::vector<std::string> RadioMacroManager::generateTransverterCommands(
        const bool enable, RadioManager &radioManager) {
        std::vector<std::string> commands;
        const auto &state = radioManager.getState();
        if (enable) {
            // Target state for enable
            [[maybe_unused]] constexpr bool targetTransverter = true; // EX056 should be enabled (any non-zero value)
            constexpr bool targetDrvOut = true; // AN P3: DRV OUT ON

            if (!state.transverter.load(std::memory_order_relaxed)) {
                commands.emplace_back("EX05600001;"); // Enable transverter (menu 056, value 0001)
            }
            // Always set DRV connector to DRO mode explicitly when enabling transverter
            // Tests expect this command even if already configured
            commands.emplace_back("EX08500000;"); // DRV connector to DRO mode (menu 085, value 0000)
            if (constexpr int targetHFLinear = 3; state.hfLinearAmpControl.load(std::memory_order_relaxed) != targetHFLinear) {
                commands.emplace_back("EX05900003;"); // HF linear amp control (menu 059, value 0003)
            }
            if (constexpr int targetVhfLinear = 3; state.vhfLinearAmpControl.load(std::memory_order_relaxed) != targetVhfLinear) {
                commands.emplace_back("EX06000003;"); // VHF linear amp control (menu 060, value 0003)
            }
            if (constexpr bool targetRxAnt = true;
                state.rxAnt.load(std::memory_order_relaxed) != targetRxAnt || state.drvOut.load(std::memory_order_relaxed) != targetDrvOut) {
                commands.emplace_back("AN911;"); // P1=9(no change), P2=1(RX ANT ON), P3=1(DRV OUT ON)
            }
            // Enable transverter display offset on display
            commands.emplace_back("UIXD1;");
        } else {
            // Target state for disable
            [[maybe_unused]] constexpr bool targetTransverter = false; // EX056: OFF
            [[maybe_unused]] constexpr bool targetDrvOut = false; // AN P3: DRV OUT OFF

            // Tests expect explicit disable commands even if state already matches
            commands.emplace_back("EX05600000;"); // Disable transverter (menu 056, value 0000)
            commands.emplace_back("AN900;"); // P1=9(no change), P2=0(RX ANT OFF), P3=0(DRV OUT OFF)
            // Disable transverter display offset on display
            commands.emplace_back("UIXD0;");

            // Note: We intentionally don't change EX059/EX060 (HF/VHF amp settings) on disable
            // These are crucial for PTT detection on other equipment and should be preserved
        }

        return commands;
    }

// =============================================================================
// User-Defined Macro Execution (merged from MacroExecutor)
// =============================================================================

esp_err_t RadioMacroManager::executeUserMacro(uint8_t macroId) {
    storage::MacroDefinition macro{};
    if (storage::MacroStorage::instance().getMacro(macroId, macro) != ESP_OK) {
        ESP_LOGW(TAG, "Macro %u not found in storage", macroId);
        return ESP_ERR_NOT_FOUND;
    }

    const std::vector<std::string> commands = parseCommandSequence(macro.command);
    if (commands.empty()) {
        ESP_LOGW(TAG, "Macro %u has no commands", macroId);
        return ESP_ERR_INVALID_ARG;
    }

    ESP_LOGI(TAG, "Executing macro %u ('%s') with %zu command(s)", macroId, macro.name, commands.size());

    for (size_t i = 0; i < commands.size(); i++) {
        const std::string &cmd = commands[i];
        ESP_LOGD(TAG, "Macro %u: cmd %zu/%zu = '%s'", macroId, i + 1, commands.size(), cmd.c_str());

        if (const esp_err_t err = executeSingleCommand(cmd); err != ESP_OK) {
            ESP_LOGW(TAG, "Macro %u: cmd %zu/%zu '%s' failed: %s", macroId, i + 1, commands.size(),
                     cmd.c_str(), esp_err_to_name(err));
            return err;
        }

        if (i + 1 < commands.size()) {
            vTaskDelay(ticksAtLeastOne(kUserMacroCommandGapMs));
        }
    }

    ESP_LOGI(TAG, "Macro %u execution complete", macroId);
    return ESP_OK;
}

esp_err_t RadioMacroManager::executeSlot(uint8_t slot) {
    std::array<uint8_t, storage::kMacroSlotCount> assignments{};
    if (const esp_err_t err = storage::MacroStorage::instance().getSlotAssignments(assignments);
        err != ESP_OK) {
        ESP_LOGE(TAG, "Slot %u: failed to get slot assignments: %s", slot + 1, esp_err_to_name(err));
        return err;
    }

    const uint8_t macroId = assignments[slot];
    if (macroId == 0) {
        ESP_LOGD(TAG, "Slot %u (F%u): no macro assigned", slot + 1, (slot % 6) + 1);
        return ESP_ERR_NOT_FOUND;
    }

    ESP_LOGI(TAG, "Slot %u (F%u): executing macro %u", slot + 1, (slot % 6) + 1, macroId);
    return executeUserMacro(macroId);
}

esp_err_t RadioMacroManager::executeSingleCommand(const std::string& cmd) {
    if (cmd.empty()) {
        return ESP_OK;
    }

    std::string command = cmd;

    // Ensure command ends with semicolon
    if (command.back() != ';') {
        command += ';';
    }

    ESP_LOGI(TAG, "Macro dispatch START: '%s'", command.c_str());

    // Dispatch via RadioManager using the panel CAT handler
    const bool result = radioManager_.dispatchMessage(radioManager_.getPanelCATHandler(), command);
    if (!result) {
        ESP_LOGW(TAG, "Macro dispatch TIMEOUT or FAILED: '%s'", command.c_str());
        return ESP_ERR_TIMEOUT;
    }

    ESP_LOGI(TAG, "Macro dispatch END: '%s' (success)", command.c_str());
    return ESP_OK;
}

std::vector<std::string> RadioMacroManager::parseCommandSequence(const std::string& commands) {
    std::vector<std::string> result;
    std::string current;

    for (char c : commands) {
        if (c == '|') {
            if (!current.empty()) {
                result.push_back(current);
                current.clear();
            }
        } else {
            current += c;
        }
    }

    // Add any remaining command
    if (!current.empty()) {
        result.push_back(current);
    }

    return result;
}

} // namespace radio
