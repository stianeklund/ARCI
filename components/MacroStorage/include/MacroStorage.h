#pragma once

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rtos_mutex.h"
#include "static_task_join.h"
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace storage {

// Storage configuration constants
constexpr size_t kMacroNameMaxLength = 32;
constexpr size_t kMacroCommandMaxLength = 64;
constexpr size_t kMacroCountMax = 50;
constexpr size_t kMacroSlotCount = 12;  // F1-F6 buttons (short: 0-5, long: 6-11)
constexpr const char* kNvsNamespace = "arci_macros";

/**
 * @brief Macro definition with name and CAT command sequence
 */
struct MacroDefinition {
    char name[kMacroNameMaxLength]{};
    char command[kMacroCommandMaxLength]{};
    bool enabled = false;

    void clear() {
        std::memset(name, 0, sizeof(name));
        std::memset(command, 0, sizeof(command));
        enabled = false;
    }
};

/**
 * @brief Complete macro storage data structure
 */
struct MacroStorageData {
    std::array<uint8_t, kMacroSlotCount> slotAssignments{};
    std::array<MacroDefinition, kMacroCountMax> macros{};
    uint8_t macroCount = 0;
};

// =============================================================================
// Persisted blob format
// =============================================================================
//
// NVS key kNvsBlobKey holds MacroBlobHeader immediately followed by the raw
// MacroStorageData bytes. Firmware before the header existed wrote the bare
// MacroStorageData (kLegacyBlobSize bytes). That layout is identical to the
// current payload, so a legacy blob is migrated in RAM and rewritten with a
// header on the next user write.
//
// Changing MacroStorageData breaks the static_assert below: bump
// kMacroBlobVersion and add a migration path in decodeMacroBlob().

constexpr const char* kNvsBlobKey = "macro_data";
constexpr uint32_t kMacroBlobMagic = 0x4D435241;  // "ARCM" little-endian
constexpr uint16_t kMacroBlobVersion = 1;
constexpr size_t kLegacyBlobSize = 4863;

static_assert(sizeof(MacroStorageData) == kLegacyBlobSize,
              "MacroStorageData layout changed: bump kMacroBlobVersion and migrate old blobs");

struct MacroBlobHeader {
    uint32_t magic;
    uint16_t version;
    uint16_t payloadSize;
};

constexpr size_t kMacroBlobSize = sizeof(MacroBlobHeader) + sizeof(MacroStorageData);
using MacroBlobBuffer = std::array<uint8_t, kMacroBlobSize>;

enum class MacroBlobFormat : uint8_t {
    Current,      // Header with current magic, version and payload size
    Legacy,       // Unversioned pre-header blob (same payload layout)
    Unrecognised  // Anything else: wrong size, magic, version or payload size
};

/**
 * @brief Serialize `data` as header + payload into `out`.
 */
void encodeMacroBlob(const MacroStorageData& data, MacroBlobBuffer& out);

/**
 * @brief Decode a stored blob into `out`.
 *
 * For Current and Legacy blobs, `out` receives the payload with every string
 * NUL-terminated and out-of-range slot assignments cleared. For Unrecognised
 * blobs, `out` is left untouched.
 */
MacroBlobFormat decodeMacroBlob(const uint8_t* bytes, size_t size, MacroStorageData& out);

/**
 * @brief Persistent storage for user-defined CAT command macros
 *
 * Manages macro definitions and F-button slot assignments. RadioManager owns
 * the production instance (RadioManager::getMacroStorage()). The in-memory
 * cache is authoritative: setters update it synchronously and hand the NVS
 * write to a background task ("macro_persist"), so callers on the CAT dispatch
 * path never wait for a flash commit.
 *
 * Macros are a non-essential feature. If NVS cannot be opened, storage runs
 * RAM-only with built-in defaults (isPersistent() == false) instead of failing
 * boot.
 *
 * Usage:
 *   storage.init();                 // once at boot, after nvs_flash_init()
 *   MacroDefinition macro;
 *   storage.getMacro(1, macro);
 */
class MacroStorage {
public:
    MacroStorage() = default;
    ~MacroStorage();

    // Non-copyable
    MacroStorage(const MacroStorage&) = delete;
    MacroStorage& operator=(const MacroStorage&) = delete;

    /**
     * @brief Initialize storage - call once at startup, after nvs_flash_init()
     *
     * Opens NVS and loads the stored blob. Never writes flash. Any NVS failure
     * is logged and storage falls back to RAM-only defaults.
     *
     * @return ESP_OK always (macros must not be able to block boot)
     */
    esp_err_t init();

    /**
     * @brief Initialize with built-in defaults in RAM only
     *
     * Never opens NVS and never starts the persist task: changes live in RAM
     * only (isPersistent() == false). For unit tests, which must not write
     * flash. Does nothing if already initialized.
     */
    void initRamOnly();

    /**
     * @brief Check if storage is initialized
     */
    bool isInitialized() const { return initialized_.load(std::memory_order_acquire); }

    /**
     * @brief True when changes are written to NVS (in the background)
     *
     * False when init() could not open NVS; changes then live in RAM only.
     */
    bool isPersistent() const { return isInitialized() && persistTask_ != nullptr; }

    // === Macro Operations ===

    /**
     * @brief Get a macro by ID
     * @param macroId ID of macro (1-50)
     * @param macro Output parameter
     * @return ESP_OK if found and enabled, ESP_ERR_NOT_FOUND otherwise
     */
    esp_err_t getMacro(uint8_t macroId, MacroDefinition& macro) const;

    /**
     * @brief Set/update a macro
     *
     * Updates the cache immediately and schedules a background NVS write.
     *
     * @param macroId ID of macro (1-50)
     * @param macro Macro definition to store
     * @return ESP_OK once the cache is updated
     */
    esp_err_t setMacro(uint8_t macroId, const MacroDefinition& macro);

    /**
     * @brief Delete a macro (marks as disabled, clears from slots)
     *
     * Updates the cache immediately and schedules a background NVS write.
     *
     * @param macroId ID of macro (1-50)
     */
    esp_err_t deleteMacro(uint8_t macroId);

    // === Slot Assignment Operations ===

    /**
     * @brief Get all F-button slot assignments
     * @param assignments Output array (size kMacroSlotCount)
     */
    esp_err_t getSlotAssignments(std::array<uint8_t, kMacroSlotCount>& assignments) const;

    /**
     * @brief Get slot assignments as raw pointer (for C compatibility)
     */
    esp_err_t getSlotAssignments(uint8_t* assignments) const;

    /**
     * @brief Set slot assignment
     *
     * Updates the cache immediately and schedules a background NVS write.
     *
     * @param slot Slot index (0-11)
     * @param macroId Macro ID (0=empty, 1-50=macro)
     */
    esp_err_t setSlotAssignment(uint8_t slot, uint8_t macroId);

    // === Utility ===

    /**
     * @brief Get count of enabled macros
     */
    uint8_t getCount() const;

    /**
     * @brief Get maximum macro capacity (always 50)
     */
    static constexpr uint8_t getMaxCount() { return kMacroCountMax; }

private:
    // NOTE ON THREAD SAFETY:
    // cache_ is written from the CAT dispatch path (setMacro/deleteMacro/
    // setSlotAssignment) and read from the macro worker and dispatch path.
    // All cache_ accesses are guarded by cacheMutex_. The persist task copies
    // cache_ into persistBuffer_ under the mutex and writes flash outside it,
    // so no reader or writer ever waits on a flash commit. cache_ is the
    // authoritative copy; a persist failure leaves cache_ ahead of NVS.
    //
    // populateDefaults() and computeMacroCount() touch cache_ directly and MUST
    // be called with cacheMutex_ held by the caller.
    void populateDefaults();
    uint8_t computeMacroCount() const;

    // init() only, before the persist task exists: reads the blob via
    // persistBuffer_ and fills cache_.
    void loadFromNvs();

    // Wake the persist task; logs when running RAM-only.
    void schedulePersist() const;

    static void persistTaskEntry(void* arg);
    void persistLoop();  // Returns once the destructor asks the task to stop

    // Persist task only: nvs_set_blob(persistBuffer_) + nvs_commit.
    esp_err_t writeBlobToNvs();

    static constexpr uint32_t kPersistTaskStackBytes = 4096;
    static constexpr UBaseType_t kPersistTaskPriority = 2;

    uint32_t nvsHandle_ = 0;
    std::atomic<bool> initialized_{false};
    MacroStorageData cache_;
    mutable RtosMutex cacheMutex_;  // Guards all cache_ reads and writes

    // Owned by init() until the persist task starts, then by the persist task.
    MacroBlobBuffer persistBuffer_{};
    // Set by init() when flash holds a blob this firmware cannot read; the
    // persist task logs before replacing it on the first user write.
    bool flashHoldsUnrecognisedBlob_ = false;

    StaticTask_t persistTaskTcb_{};
    std::array<StackType_t, kPersistTaskStackBytes> persistTaskStack_{};
    TaskHandle_t persistTask_ = nullptr;
    std::atomic<bool> stopPersistTask_{false};  // Set by the destructor only
    StaticTaskJoin persistTaskJoin_;

    static constexpr const char* TAG = "MacroStorage";
};

}  // namespace storage
