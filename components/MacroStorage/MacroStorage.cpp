#include "MacroStorage.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"

namespace storage {

void encodeMacroBlob(const MacroStorageData& data, MacroBlobBuffer& out) {
    const MacroBlobHeader header{kMacroBlobMagic, kMacroBlobVersion,
                                 static_cast<uint16_t>(sizeof(MacroStorageData))};
    std::memcpy(out.data(), &header, sizeof(header));
    std::memcpy(out.data() + sizeof(header), &data, sizeof(MacroStorageData));
}

namespace {

// Stored bytes are not trusted to hold terminated strings or valid macro IDs.
void sanitize(MacroStorageData& data) {
    for (auto& macro : data.macros) {
        macro.name[kMacroNameMaxLength - 1] = '\0';
        macro.command[kMacroCommandMaxLength - 1] = '\0';
    }
    for (auto& macroId : data.slotAssignments) {
        if (macroId > kMacroCountMax) {
            macroId = 0;
        }
    }
}

}  // namespace

MacroBlobFormat decodeMacroBlob(const uint8_t* bytes, size_t size, MacroStorageData& out) {
    if (bytes == nullptr) {
        return MacroBlobFormat::Unrecognised;
    }

    if (size == kLegacyBlobSize) {
        std::memcpy(&out, bytes, sizeof(MacroStorageData));
        sanitize(out);
        return MacroBlobFormat::Legacy;
    }

    if (size != kMacroBlobSize) {
        return MacroBlobFormat::Unrecognised;
    }

    MacroBlobHeader header{};
    std::memcpy(&header, bytes, sizeof(header));
    if (header.magic != kMacroBlobMagic || header.version != kMacroBlobVersion ||
        header.payloadSize != sizeof(MacroStorageData)) {
        return MacroBlobFormat::Unrecognised;
    }

    std::memcpy(&out, bytes + sizeof(header), sizeof(MacroStorageData));
    sanitize(out);
    return MacroBlobFormat::Current;
}

MacroStorage::~MacroStorage() {
    if (persistTask_ != nullptr) {
        // The task finishes a write in progress, then parks. The join keeps the TCB
        // and stack, which are members, alive until the task is off the CPU.
        stopPersistTask_.store(true);
        xTaskNotifyGive(persistTask_);
        persistTaskJoin_.join(persistTask_);
        persistTask_ = nullptr;
    }
    if (nvsHandle_ != 0) {
        nvs_close(nvsHandle_);
        nvsHandle_ = 0;
    }
}

esp_err_t MacroStorage::init() {
    if (isInitialized()) {
        return ESP_OK;
    }

    const esp_err_t err = nvs_open(kNvsNamespace, NVS_READWRITE, &nvsHandle_);
    if (err != ESP_OK) {
        nvsHandle_ = 0;
        ESP_LOGE(TAG, "Macro persistence disabled: nvs_open('%s') failed: %s. "
                      "Using built-in defaults in RAM; changes will not survive reboot",
                 kNvsNamespace, esp_err_to_name(err));
        initRamOnly();
        return ESP_OK;
    }

    loadFromNvs();

    // Static buffers: creation cannot fail for lack of heap.
    persistTask_ = xTaskCreateStatic(persistTaskEntry, "macro_persist", kPersistTaskStackBytes, this,
                                     kPersistTaskPriority, persistTaskStack_.data(), &persistTaskTcb_);
    initialized_.store(true, std::memory_order_release);
    return ESP_OK;
}

void MacroStorage::initRamOnly() {
    if (isInitialized()) {
        return;
    }
    {
        RtosLockGuard<RtosMutex> lock(cacheMutex_);
        populateDefaults();
    }
    initialized_.store(true, std::memory_order_release);
}

void MacroStorage::loadFromNvs() {
    size_t size = persistBuffer_.size();
    const esp_err_t err = nvs_get_blob(nvsHandle_, kNvsBlobKey, persistBuffer_.data(), &size);

    RtosLockGuard<RtosMutex> lock(cacheMutex_);

    if (err == ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGI(TAG, "No stored macros - using built-in defaults");
        populateDefaults();
        return;
    }

    // ESP_ERR_NVS_INVALID_LENGTH: the stored blob is larger than any format
    // this firmware knows. Any other read error: contents unknown. In both
    // cases flash is left as-is so a newer firmware (or a retry) can read it.
    const MacroBlobFormat format = (err == ESP_OK)
                                       ? decodeMacroBlob(persistBuffer_.data(), size, cache_)
                                       : MacroBlobFormat::Unrecognised;

    switch (format) {
    case MacroBlobFormat::Current:
        cache_.macroCount = computeMacroCount();
        ESP_LOGI(TAG, "Loaded %u macros from NVS", cache_.macroCount);
        break;
    case MacroBlobFormat::Legacy:
        cache_.macroCount = computeMacroCount();
        ESP_LOGW(TAG, "Loaded %u macros from unversioned blob; it is rewritten with a "
                      "version header on the next macro change",
                 cache_.macroCount);
        break;
    case MacroBlobFormat::Unrecognised:
        ESP_LOGE(TAG, "Stored macro blob not recognised (read=%s, size=%zu, expected %zu). "
                      "Using built-in defaults in RAM; the stored blob is kept until the next "
                      "macro change (MXW/MXA/MXD) replaces it",
                 esp_err_to_name(err), size, kMacroBlobSize);
        populateDefaults();
        flashHoldsUnrecognisedBlob_ = true;
        break;
    }
}

void MacroStorage::schedulePersist() const {
    if (persistTask_ == nullptr) {
        ESP_LOGW(TAG, "Macro persistence unavailable - change kept in RAM only");
        return;
    }
    xTaskNotifyGive(persistTask_);
}

void MacroStorage::persistTaskEntry(void* arg) {
    auto* self = static_cast<MacroStorage*>(arg);
    self->persistLoop();
    self->persistTaskJoin_.park();
}

void MacroStorage::persistLoop() {
    while (true) {
        // Notifications coalesce: several changes before we wake cost one write.
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (stopPersistTask_.load()) {
            return;
        }

        {
            RtosLockGuard<RtosMutex> lock(cacheMutex_);
            encodeMacroBlob(cache_, persistBuffer_);
        }

        if (flashHoldsUnrecognisedBlob_) {
            ESP_LOGW(TAG, "Replacing unrecognised stored macro blob with current macros");
        }
        if (writeBlobToNvs() == ESP_OK) {
            flashHoldsUnrecognisedBlob_ = false;
        }
    }
}

void MacroStorage::populateDefaults() {
    cache_ = MacroStorageData{};

    // Macro 01: "20M FT8" -> frequency 14.074 MHz, USB mode, DATA
    std::strncpy(cache_.macros[0].name, "20M FT8", kMacroNameMaxLength - 1);
    std::strncpy(cache_.macros[0].command, "FA00014074000|MD2|DA1", kMacroCommandMaxLength - 1);
    cache_.macros[0].enabled = true;

    // Macro 02: "10M FT8"
    std::strncpy(cache_.macros[1].name, "10M FT8", kMacroNameMaxLength - 1);
    std::strncpy(cache_.macros[1].command, "FA00028074000|MD2|DA1", kMacroCommandMaxLength - 1);
    cache_.macros[1].enabled = true;

    // Macro 03: "30M CW"
    std::strncpy(cache_.macros[2].name, "30M CW", kMacroNameMaxLength - 1);
    std::strncpy(cache_.macros[2].command, "FA00010105000|MD3", kMacroCommandMaxLength - 1);
    cache_.macros[2].enabled = true;

    // Macro 04: "CQ Call"
    std::strncpy(cache_.macros[3].name, "CQ Call", kMacroNameMaxLength - 1);
    std::strncpy(cache_.macros[3].command, "KY CQ CQ DE LB1TI LB1TI K  ", kMacroCommandMaxLength - 1);
    cache_.macros[3].enabled = true;

    // Macro 05: "Send Call"
    std::strncpy(cache_.macros[4].name, "Send Call", kMacroNameMaxLength - 1);
    std::strncpy(cache_.macros[4].command, "KY LB1TI                   ", kMacroCommandMaxLength - 1);
    cache_.macros[4].enabled = true;

    // F1-F5 assigned to macros 01-05, F6 empty
    cache_.slotAssignments[0] = 1;
    cache_.slotAssignments[1] = 2;
    cache_.slotAssignments[2] = 3;
    cache_.slotAssignments[3] = 4;
    cache_.slotAssignments[4] = 5;
    cache_.slotAssignments[5] = 0;

    cache_.macroCount = computeMacroCount();
    ESP_LOGI(TAG, "Loaded defaults: %d macros, F1-F5 assigned", cache_.macroCount);
}

uint8_t MacroStorage::computeMacroCount() const {
    uint8_t count = 0;
    for (const auto& macro : cache_.macros) {
        if (macro.enabled) {
            count++;
        }
    }
    return count;
}

esp_err_t MacroStorage::writeBlobToNvs() {
    esp_err_t err = nvs_set_blob(nvsHandle_, kNvsBlobKey, persistBuffer_.data(), persistBuffer_.size());
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Macro save failed: nvs_set_blob(%zu bytes): %s - changes kept in RAM only",
                 persistBuffer_.size(), esp_err_to_name(err));
        return err;
    }

    err = nvs_commit(nvsHandle_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Macro save failed: nvs_commit: %s - changes kept in RAM only", esp_err_to_name(err));
        return err;
    }

    ESP_LOGD(TAG, "Saved macro blob to NVS (%zu bytes)", persistBuffer_.size());
    return ESP_OK;
}

esp_err_t MacroStorage::getMacro(uint8_t macroId, MacroDefinition& macro) const {
    if (!isInitialized()) {
        return ESP_ERR_INVALID_STATE;
    }
    if (macroId < 1 || macroId > kMacroCountMax) {
        return ESP_ERR_INVALID_ARG;
    }

    const uint8_t index = macroId - 1;
    RtosLockGuard<RtosMutex> lock(cacheMutex_);
    if (cache_.macros[index].enabled) {
        macro = cache_.macros[index];  // copy out under the lock (no tearing)
        return ESP_OK;
    }

    return ESP_ERR_NOT_FOUND;
}

esp_err_t MacroStorage::setMacro(uint8_t macroId, const MacroDefinition& macro) {
    if (!isInitialized()) {
        ESP_LOGE(TAG, "setMacro: not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    if (macroId < 1 || macroId > kMacroCountMax) {
        ESP_LOGE(TAG, "setMacro: invalid ID %d", macroId);
        return ESP_ERR_INVALID_ARG;
    }

    ESP_LOGI(TAG, "Setting macro %d: name='%s', cmd='%.40s...'",
             macroId, macro.name, macro.command);

    const uint8_t index = macroId - 1;
    {
        RtosLockGuard<RtosMutex> lock(cacheMutex_);
        cache_.macros[index] = macro;
        cache_.macros[index].enabled = true;
        cache_.macroCount = computeMacroCount();
    }

    schedulePersist();
    return ESP_OK;
}

esp_err_t MacroStorage::deleteMacro(uint8_t macroId) {
    if (!isInitialized()) {
        return ESP_ERR_INVALID_STATE;
    }
    if (macroId < 1 || macroId > kMacroCountMax) {
        return ESP_ERR_INVALID_ARG;
    }

    const uint8_t index = macroId - 1;
    {
        RtosLockGuard<RtosMutex> lock(cacheMutex_);
        cache_.macros[index].clear();

        // Remove from any slot assignments
        for (auto& slot : cache_.slotAssignments) {
            if (slot == macroId) {
                slot = 0;
            }
        }

        cache_.macroCount = computeMacroCount();
    }
    schedulePersist();
    return ESP_OK;
}

esp_err_t MacroStorage::getSlotAssignments(std::array<uint8_t, kMacroSlotCount>& assignments) const {
    if (!isInitialized()) {
        return ESP_ERR_INVALID_STATE;
    }
    RtosLockGuard<RtosMutex> lock(cacheMutex_);
    assignments = cache_.slotAssignments;  // copy out under the lock
    return ESP_OK;
}

esp_err_t MacroStorage::getSlotAssignments(uint8_t* assignments) const {
    if (!isInitialized()) {
        return ESP_ERR_INVALID_STATE;
    }
    if (assignments == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    RtosLockGuard<RtosMutex> lock(cacheMutex_);
    std::memcpy(assignments, cache_.slotAssignments.data(), kMacroSlotCount);
    return ESP_OK;
}

esp_err_t MacroStorage::setSlotAssignment(uint8_t slot, uint8_t macroId) {
    if (!isInitialized()) {
        return ESP_ERR_INVALID_STATE;
    }
    if (slot >= kMacroSlotCount || macroId > kMacroCountMax) {
        return ESP_ERR_INVALID_ARG;
    }

    {
        RtosLockGuard<RtosMutex> lock(cacheMutex_);
        cache_.slotAssignments[slot] = macroId;
    }
    schedulePersist();
    return ESP_OK;
}

uint8_t MacroStorage::getCount() const {
    if (!isInitialized()) {
        return 0;
    }
    RtosLockGuard<RtosMutex> lock(cacheMutex_);
    return cache_.macroCount;
}

}  // namespace storage
