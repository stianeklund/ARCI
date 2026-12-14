#include "NvsManager.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "sdkconfig.h"
#include <cstdio>
#include <cstring>

namespace {
// RAII guard so early returns between nvs_open and nvs_commit cannot leak the handle
// (audit finding M5). Closes the handle on scope exit once marked open.
struct NvsHandleGuard {
    nvs_handle_t handle = 0;
    bool open = false;
    ~NvsHandleGuard()
    {
        if (open) nvs_close(handle);
    }
};

// Written by schema version 1 and never read back; erased by the version 2 migration.
constexpr const char *RETIRED_IN_V2[] = {"transverter",   "tvr_offset_plus", "tvr_offset_hz",
                                         "drv_connector", "hf_linear_amp",   "vhf_linear_amp"};
} // namespace

// Static instance for callback access
NvsManager *NvsManager::s_instance = nullptr;

NvsManager::NvsManager(radio::RadioManager &radioManager) : m_radioManager(radioManager)
{
    s_instance = this;
}

esp_err_t NvsManager::init()
{
#ifdef CONFIG_ENABLE_NVS_PERSISTENCE
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS partition was truncated, erasing and re-initializing");
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    if (ret != ESP_OK) {
        return ret;
    }

    // A failed migration leaves only unused keys behind, so it does not fail init.
    NvsHandleGuard guard;
    esp_err_t err = nvs_open(STORAGE_NAMESPACE, NVS_READWRITE, &guard.handle);
    if (err == ESP_OK) {
        guard.open = true;
        err = migrateRadioStateSchema(guard.handle);
        if (err == ESP_OK) {
            err = nvs_commit(guard.handle);
        }
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "radio_state schema migration failed: %s", esp_err_to_name(err));
    }
    return ESP_OK;
#else
    ESP_LOGI(TAG, "NVS persistence disabled by configuration");
    return ESP_OK;
#endif
}

void NvsManager::setupPowerStateCallback()
{
    // Start the deferred-save worker before registering the callback so a very early
    // power-off event always has a task to signal.
    if (m_saveTaskHandle == nullptr) {
        if (xTaskCreate(&NvsManager::saveWorkerTask, "nvs_save", 4096, this, 4, &m_saveTaskHandle) != pdPASS) {
            ESP_LOGE(TAG, "Failed to create deferred NVS save task; saves will run inline");
            m_saveTaskHandle = nullptr;
        }
    }
    ESP_LOGI(TAG, "Setting up power state change callback for event-driven saves");
    m_radioManager.setPowerStateChangeCallback(&NvsManager::onPowerStateChange);
}

void NvsManager::saveWorkerTask(void *arg)
{
    auto *self = static_cast<NvsManager *>(arg);
    while (true) {
        // Block until dispatch context requests a save. Performing the flash commits
        // here keeps them off dispatchMutex_ and radio_task. All bits clear on exit, so
        // a request made while the saves below run wakes the worker again.
        uint32_t pending = 0;
        xTaskNotifyWait(0, UINT32_MAX, &pending, portMAX_DELAY);

        if ((pending & SAVE_POWER_OFF) != 0) {
            ESP_LOGI(TAG, "Deferred save: writing radio state + EX menu to NVS");
            esp_err_t ret = self->saveRadioState();
            if (ret == ESP_OK) {
                ESP_LOGI(TAG, "Radio state saved successfully (deferred power-off)");
            } else {
                ESP_LOGE(TAG, "Deferred radio state save failed: %s", esp_err_to_name(ret));
            }

            ret = self->saveExtendedMenu();
            if (ret == ESP_OK) {
                ESP_LOGI(TAG, "EX menu saved (deferred power-off)");
            } else {
                ESP_LOGW(TAG, "Deferred EX menu save failed: %s", esp_err_to_name(ret));
            }
        }

        if ((pending & SAVE_TUNER_BANDS) != 0) {
            // Read at save time: the latest masks win over the requests that woke us.
            const auto &state = self->m_radioManager.getState();
            const esp_err_t ret =
                self->saveTunerBandSettings(state.arci.tunerConfiguredBands.load(std::memory_order_relaxed),
                                            state.arci.tunerEnabledBands.load(std::memory_order_relaxed));
            if (ret == ESP_OK) {
                ESP_LOGD(TAG, "ATU band settings saved (deferred)");
            } else {
                ESP_LOGW(TAG, "Deferred ATU band settings save failed: %s", esp_err_to_name(ret));
            }
        }
    }
}

void NvsManager::requestTunerBandSave()
{
    if (m_saveTaskHandle == nullptr) {
        ESP_LOGW(TAG, "Save worker unavailable - ATU band settings kept in RAM until the next power-off save");
        return;
    }
    xTaskNotify(m_saveTaskHandle, SAVE_TUNER_BANDS, eSetBits);
}

esp_err_t NvsManager::loadAndSyncOnStartup()
{
    ESP_LOGD(TAG, "Starting load and sync sequence");

    // Load previously saved state
    esp_err_t ret = loadRadioState();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Failed to load radio state: %s", esp_err_to_name(ret));
        // Continue with defaults
    }

    // If interface is powered on and radio is connected, sync and save
    if (m_radioManager.getOnOffState() == 1 && m_radioManager.isRadioConnected()) {
        ESP_LOGI(TAG, "Interface powered on - syncing transverter settings and saving updated state");
        m_radioManager.syncTransverterMenuSettings();

        // Small delay to allow sync to complete
        vTaskDelay(pdMS_TO_TICKS(100));

        // Save the synchronized state
        ret = saveRadioState();
        if (ret == ESP_OK) {
            ESP_LOGI(TAG, "Radio state saved after startup sync");
        } else {
            ESP_LOGW(TAG, "Failed to save radio state after sync: %s", esp_err_to_name(ret));
        }
    } else {
        ESP_LOGD(TAG, "Interface off or radio disconnected - skipping sync");
    }

    return ESP_OK;
}

void NvsManager::onPowerStateChange(bool powerOn, bool oldState)
{
    if (!s_instance) {
        ESP_LOGE("NvsManager", "Static instance not available for callback");
        return;
    }

    // Power ON needs nothing here: the boot sync re-reads the radio and saves the EX menu.
    if (!powerOn && oldState) {
        // Power turning OFF - defer the flash commits to the save worker. This callback
        // runs inside CAT dispatch (under dispatchMutex_); doing the writes here would
        // stall every other interface for the duration of the flash-cache-blocking commit.
        if (s_instance->m_saveTaskHandle != nullptr) {
            ESP_LOGD(s_instance->TAG, "Power turning OFF - signaling deferred NVS save");
            xTaskNotify(s_instance->m_saveTaskHandle, SAVE_POWER_OFF, eSetBits);
        } else {
            // Worker unavailable (creation failed): fall back to inline save.
            ESP_LOGW(s_instance->TAG, "Save worker unavailable - saving radio state inline");
            s_instance->saveRadioState();
            s_instance->saveExtendedMenu();
        }
    }
}

esp_err_t NvsManager::migrateRadioStateSchema(const nvs_handle_t handle)
{
    uint8_t version = 1; // no key: written before schema_ver existed
    esp_err_t err = nvs_get_u8(handle, SCHEMA_VERSION_KEY, &version);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) {
        return err;
    }
    if (version >= RADIO_STATE_SCHEMA_VERSION) {
        return ESP_OK;
    }

    for (const char *key : RETIRED_IN_V2) {
        err = nvs_erase_key(handle, key);
        if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) {
            return err;
        }
    }
    ESP_LOGI(TAG, "radio_state NVS schema %u -> %u: retired keys erased", version, RADIO_STATE_SCHEMA_VERSION);
    return nvs_set_u8(handle, SCHEMA_VERSION_KEY, RADIO_STATE_SCHEMA_VERSION);
}

esp_err_t NvsManager::saveRadioState()
{
#ifdef CONFIG_ENABLE_NVS_PERSISTENCE
    // RAII guard closes the handle on any early return below (audit M5).
    NvsHandleGuard guard;
    esp_err_t err = nvs_open(STORAGE_NAMESPACE, NVS_READWRITE, &guard.handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error (%s) opening NVS handle!", esp_err_to_name(err));
        return err;
    }
    guard.open = true;

    const auto &state = m_radioManager.getState();

    err = nvs_set_u64(guard.handle, "vfoA", state.vfo.vfoAFrequency.load());
    if (err != ESP_OK) return err;

    err = nvs_set_u64(guard.handle, "vfoB", state.vfo.vfoBFrequency.load());
    if (err != ESP_OK) return err;

    err = nvs_set_i8(guard.handle, "mode", state.vfo.mode.load());
    if (err != ESP_OK) return err;

    err = nvs_set_u16(guard.handle, "atu_bands", state.arci.tunerConfiguredBands.load(std::memory_order_relaxed));
    if (err != ESP_OK) return err;

    err = nvs_set_u16(guard.handle, "atu_enabled", state.arci.tunerEnabledBands.load(std::memory_order_relaxed));
    if (err != ESP_OK) return err;

    err = nvs_commit(guard.handle);
    if (err != ESP_OK) return err;

    return ESP_OK; // guard closes the handle
#else
    ESP_LOGD(TAG, "NVS save requested but persistence is disabled");
    return ESP_OK;
#endif
}

esp_err_t NvsManager::loadRadioState()
{
#ifdef CONFIG_ENABLE_NVS_PERSISTENCE
    nvs_handle_t my_handle = 0;
    esp_err_t err = nvs_open(STORAGE_NAMESPACE, NVS_READONLY, &my_handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGI(TAG, "NVS namespace '%s' not found. This is normal on first boot. Using default state.",
                 STORAGE_NAMESPACE);
        return ESP_OK; // Not an error, just no state to load.
    } else if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error (%s) opening NVS handle!", esp_err_to_name(err));
        return err; // A real error occurred.
    }

    auto &state = m_radioManager.getState();

    uint64_t vfoA = 0;
    err = nvs_get_u64(my_handle, "vfoA", &vfoA);
    if (err == ESP_OK) {
        state.vfo.vfoAFrequency.store(vfoA);
    } else if (err != ESP_ERR_NVS_NOT_FOUND) {
        return err;
    }

    uint64_t vfoB = 0;
    err = nvs_get_u64(my_handle, "vfoB", &vfoB);
    if (err == ESP_OK) {
        state.vfo.vfoBFrequency.store(vfoB);
    } else if (err != ESP_ERR_NVS_NOT_FOUND) {
        return err;
    }

    int8_t mode = 0;
    err = nvs_get_i8(my_handle, "mode", &mode);
    if (err == ESP_OK) {
        state.vfo.mode.store(mode);
    } else if (err != ESP_ERR_NVS_NOT_FOUND) {
        nvs_close(my_handle);
        return err;
    }

    uint16_t tunerConfiguredBands = 0;
    err = nvs_get_u16(my_handle, "atu_bands", &tunerConfiguredBands);
    if (err == ESP_OK) {
        state.arci.tunerConfiguredBands.store(tunerConfiguredBands, std::memory_order_relaxed);
    } else if (err != ESP_ERR_NVS_NOT_FOUND) {
        nvs_close(my_handle);
        return err;
    }

    uint16_t tunerEnabledBands = 0;
    err = nvs_get_u16(my_handle, "atu_enabled", &tunerEnabledBands);
    if (err == ESP_OK) {
        state.arci.tunerEnabledBands.store(tunerEnabledBands, std::memory_order_relaxed);
    } else if (err != ESP_ERR_NVS_NOT_FOUND) {
        nvs_close(my_handle);
        return err;
    }

    nvs_close(my_handle);
    // The cached AC state is unknown after reboot, so this deliberately sends the
    // configured policy even when the default in-memory state happens to match it.
    // It is a no-op while the radio is off; the boot sequence applies it on power-on.
    m_radioManager.applyCurrentBandTunerSetting();
    return ESP_OK;
#else
    ESP_LOGI(TAG, "NVS load requested but persistence is disabled, using default state");
    return ESP_OK;
#endif
}

esp_err_t NvsManager::saveTunerBandSettings(const uint16_t configuredBands, const uint16_t enabledBands)
{
#ifdef CONFIG_ENABLE_NVS_PERSISTENCE
    NvsHandleGuard guard;
    esp_err_t err = nvs_open(STORAGE_NAMESPACE, NVS_READWRITE, &guard.handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to open NVS for ATU band settings: %s", esp_err_to_name(err));
        return err;
    }
    guard.open = true;

    err = nvs_set_u16(guard.handle, "atu_bands", configuredBands);
    if (err != ESP_OK) return err;
    err = nvs_set_u16(guard.handle, "atu_enabled", enabledBands);
    if (err != ESP_OK) return err;
    return nvs_commit(guard.handle);
#else
    (void)configuredBands;
    (void)enabledBands;
    return ESP_OK;
#endif
}

esp_err_t NvsManager::saveExMenuBlob(const ExNvsData &data)
{
#ifdef CONFIG_ENABLE_NVS_PERSISTENCE
    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(EX_MENU_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to open NVS namespace '%s': %s", EX_MENU_NAMESPACE, esp_err_to_name(err));
        return err;
    }

    err = nvs_set_blob(handle, EX_MENU_KEY, &data, sizeof(data));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to write EX menu blob: %s", esp_err_to_name(err));
        nvs_close(handle);
        return err;
    }

    err = nvs_commit(handle);
    nvs_close(handle);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to commit EX menu: %s", esp_err_to_name(err));
    }
    return err;
#else
    ESP_LOGD(TAG, "NVS persistence disabled, EX menu not saved");
    return ESP_OK;
#endif
}

esp_err_t NvsManager::loadExMenuBlob(ExNvsData &data)
{
#ifdef CONFIG_ENABLE_NVS_PERSISTENCE
    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(EX_MENU_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGI(TAG, "No EX menu data in NVS (first boot)");
        return ESP_ERR_NOT_FOUND;
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to open NVS namespace '%s': %s", EX_MENU_NAMESPACE, esp_err_to_name(err));
        return err;
    }

    size_t blobSize = sizeof(data);
    err = nvs_get_blob(handle, EX_MENU_KEY, &data, &blobSize);
    nvs_close(handle);

    if (err == ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGI(TAG, "No EX menu blob found in NVS");
        return ESP_ERR_NOT_FOUND;
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read EX menu blob: %s", esp_err_to_name(err));
    }
    return err;
#else
    ESP_LOGD(TAG, "NVS persistence disabled, EX menu not loaded");
    return ESP_ERR_NOT_FOUND;
#endif
}

esp_err_t NvsManager::saveExtendedMenu()
{
    static_assert(sizeof(ExNvsData::values) == sizeof(radio::ExtendedMenuState::SnapshotValues),
                  "EX NVS blob layout must match the menu snapshot layout");

    ExNvsData data{};
    data.version = 1;

    // Snapshot copies the values under ExtendedMenuState's lock; the flash write below
    // runs after the lock is released, so it never blocks the dispatch task.
    [[maybe_unused]] const size_t populated = m_radioManager.getExtendedMenuState().snapshot(data.values);

    esp_err_t err = saveExMenuBlob(data);
    if (err == ESP_OK) {
        ESP_LOGD(TAG, "EX menu saved to NVS (%zu populated values)", populated);
    }
    return err;
}

esp_err_t NvsManager::loadExtendedMenu()
{
    ExNvsData data{};
    esp_err_t err = loadExMenuBlob(data);
    if (err == ESP_ERR_NOT_FOUND) {
        ESP_LOGI(TAG, "No EX menu in NVS (first boot) - using defaults");
        return ESP_OK;
    }
    if (err != ESP_OK) {
        return err;
    }

    if (data.version != 1) {
        ESP_LOGW(TAG, "Unknown EX menu NVS version %u - ignoring", data.version);
        return ESP_OK;
    }

    auto &menuState = m_radioManager.getExtendedMenuState();
    size_t loaded = 0;
    for (size_t i = 0; i < EX_MENU_COUNT; i++) {
        data.values[i][7] = '\0'; // ensure null-termination
        if (data.values[i][0] != '\0') {
            char key[4];
            snprintf(key, sizeof(key), "%03u", static_cast<unsigned>(i));
            menuState.setValue(key, data.values[i]);
            loaded++;
        }
    }

    ESP_LOGI(TAG, "Loaded %zu EX menu values from NVS", loaded);
    return ESP_OK;
}
