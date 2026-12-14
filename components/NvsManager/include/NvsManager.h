#pragma once

#include <cstdint>
#include "sdkconfig.h"
#include "esp_err.h"
#include "nvs.h"
#include "RadioManager.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

class NvsManager {
public:
    NvsManager(radio::RadioManager &radioManager);
    esp_err_t init();
    esp_err_t saveRadioState();
    esp_err_t loadRadioState();
    void setupPowerStateCallback();

    /**
     * Ask the save worker to persist the per-band ATU policy. Never blocks and never
     * touches flash, so it is safe on the dispatch path (radio_task, under
     * dispatchMutex_). The worker reads the masks from RadioState when it runs:
     * requests made before it runs fold into one commit of the latest masks. Without
     * a worker the change stays in RAM until the next power-off save.
     */
    void requestTunerBandSave();

    // Startup sequence: load -> sync with radio -> save
    esp_err_t loadAndSyncOnStartup();

    /**
     * @brief Compact NVS blob for EX menu values (801 bytes)
     */
    struct ExNvsData {
        uint8_t version = 1;
        char values[100][8]; // null-terminated string per menu item
    };
    static_assert(sizeof(ExNvsData) == 801, "ExNvsData must be 801 bytes");

    /**
     * @brief Save EX menu blob to NVS
     * @param data Packed EX menu data
     * @return ESP_OK on success
     */
    esp_err_t saveExMenuBlob(const ExNvsData &data);

    /**
     * @brief Load EX menu blob from NVS
     * @param data Output: populated from NVS
     * @return ESP_OK on success, ESP_ERR_NOT_FOUND on first boot
     */
    esp_err_t loadExMenuBlob(ExNvsData &data);

    /**
     * @brief High-level: save ExtendedMenuState to NVS
     * Packs RadioManager's ExtendedMenuState into a blob and writes it.
     */
    esp_err_t saveExtendedMenu();

    /**
     * @brief High-level: load ExtendedMenuState from NVS
     * Reads the blob and populates RadioManager's ExtendedMenuState.
     */
    esp_err_t loadExtendedMenu();

    // Layout version of the radio_state namespace, stored under SCHEMA_VERSION_KEY.
    // 1 (no key): wrote the transverter and EX059/060/085 mirrors, never read back.
    // 2: those six keys are retired; the boot sync re-reads them from the radio.
    static constexpr uint8_t RADIO_STATE_SCHEMA_VERSION = 2;
    static constexpr const char *SCHEMA_VERSION_KEY = "schema_ver";

    /**
     * @brief Bring an open radio_state handle up to RADIO_STATE_SCHEMA_VERSION
     *
     * Erases the keys retired since the stored version, once, then stores the new
     * version. Does not commit. Public so the migration can be tested on a scratch
     * namespace.
     */
    static esp_err_t migrateRadioStateSchema(nvs_handle_t handle);

private:
    static void onPowerStateChange(bool powerOn, bool oldState);

    // Deferred-save worker: performs the flash commits requested from dispatch context
    // (power-off: saveRadioState + saveExtendedMenu; ATU band policy) OUTSIDE it, so
    // tens-to-hundreds of ms of flash-cache-stalling writes never run under
    // dispatchMutex_ or on radio_task. Requests are task-notification bits; bits set
    // while a save runs make the worker run once more.
    static void saveWorkerTask(void *arg);
    static constexpr uint32_t SAVE_POWER_OFF = 1U << 0;
    static constexpr uint32_t SAVE_TUNER_BANDS = 1U << 1;

    // Commits the per-band antenna-tuner policy. Save worker only (see requestTunerBandSave).
    esp_err_t saveTunerBandSettings(uint16_t configuredBands, uint16_t enabledBands);

    radio::RadioManager &m_radioManager;
    static NvsManager *s_instance;           // For static callback access
    TaskHandle_t m_saveTaskHandle = nullptr; // Deferred save worker (signaled via notification)

    static constexpr const char *TAG = "NvsManager";
    static constexpr const char *STORAGE_NAMESPACE = "radio_state";
    static constexpr const char *EX_MENU_NAMESPACE = "ex_menu";
    static constexpr const char *EX_MENU_KEY = "values";
    static constexpr size_t EX_MENU_COUNT = 100;
};
