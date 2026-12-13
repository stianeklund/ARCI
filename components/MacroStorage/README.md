# MacroStorage

Persistent storage for user-defined CAT command macros using ESP-IDF NVS.

## Overview

MacroStorage provides CRUD operations for user-defined macros and F-button slot assignments. RadioManager owns the production instance (`RadioManager::getMacroStorage()`); MXCommandHandler and RadioMacroManager receive it from there. The in-memory cache is authoritative; NVS writes run on a background task.

## Features

- Up to 50 user-defined macros
- 12 F-button slots (6 buttons × short/long press)
- Setters update the cache synchronously, then wake the `macro_persist` task,
  which writes the blob to NVS off the CAT dispatch lock (several changes
  before it wakes cost one write)
- Built-in defaults used whenever nothing usable is stored; `init()` never
  writes flash
- Never blocks boot: if NVS cannot be opened, storage runs RAM-only
  (`isPersistent() == false`) and `init()` still returns `ESP_OK`

## Stored Format

NVS key `macro_data` in namespace `arci_macros` holds `MacroBlobHeader`
(magic `ARCM`, version, payload size) followed by the raw `MacroStorageData`.

| Stored blob | Behaviour at boot |
|-------------|-------------------|
| Current header | Loaded |
| Unversioned 4,863-byte blob (older firmware) | Loaded (same layout); rewritten with a header on the next change |
| Anything else (other size, magic, version) | Error logged, defaults used in RAM, flash left untouched until the next MXW/MXA/MXD replaces it (logged again then) |

Changing `MacroStorageData` breaks a `static_assert`: bump `kMacroBlobVersion`
and add a migration in `decodeMacroBlob()`.

## API

### Initialization

```cpp
#include "MacroStorage.h"

// main.cpp, once at startup after nvs_flash_init(). Starts the macro_persist task.
esp_err_t err = radioManager.getMacroStorage().init();

// Unit tests: built-in defaults in RAM, no NVS access and no persist task.
storage::MacroStorage& macroStorage = radioManager.getMacroStorage();
macroStorage.initRamOnly();
```

### Macro Operations

```cpp
using namespace storage;
MacroStorage& macroStorage = radioManager.getMacroStorage();

// Get macro by ID (1-50)
MacroDefinition macro{};
esp_err_t err = macroStorage.getMacro(macroId, macro);

// Set/update macro
MacroDefinition newMacro{};
std::strncpy(newMacro.name, "20M FT8", kMacroNameMaxLength - 1);
std::strncpy(newMacro.command, "FA00014074000|MD2|DA1", kMacroCommandMaxLength - 1);
err = macroStorage.setMacro(macroId, newMacro);

// Delete macro (also removes from any slot assignments)
err = macroStorage.deleteMacro(macroId);
```

Note: `setMacro()` automatically sets `enabled = true`; the NVS write happens in the background.

### Slot Assignments

```cpp
// Get all F-button assignments
std::array<uint8_t, kMacroSlotCount> assignments{};
esp_err_t err = macroStorage.getSlotAssignments(assignments);

// Assign macro to slot (slot: 0-11, macroId: 0=empty, 1-50=macro)
err = macroStorage.setSlotAssignment(slot, macroId);
```

### Utility

```cpp
bool ready = macroStorage.isInitialized();   // Check init status
bool saved = macroStorage.isPersistent();    // False when running RAM-only
uint8_t count = macroStorage.getCount();     // Number of enabled macros
uint8_t max = MacroStorage::getMaxCount();               // Always 50 (constexpr)
```

## Data Structures

```cpp
namespace storage {

constexpr size_t kMacroNameMaxLength = 32;
constexpr size_t kMacroCommandMaxLength = 64;
constexpr size_t kMacroCountMax = 50;
constexpr size_t kMacroSlotCount = 12;

struct MacroDefinition {
    char name[kMacroNameMaxLength]{};
    char command[kMacroCommandMaxLength]{};
    bool enabled = false;

    void clear();  // Reset all fields
};

}  // namespace storage
```

## Command Format

Commands are stored with `|` separator:
```
FA00014074000|MD2|DA1
```

RadioMacroManager splits on `|` and appends `;` terminator if missing.

## Default Macros

When nothing usable is stored, these built-in macros are used:
1. "20M FT8": `FA00014074000|MD2|DA1`
2. "10M FT8": `FA00028074000|MD2|DA1`
3. "30M CW": `FA00010105000|MD3`
4. "CQ Call": `KY CQ CQ DE LB1TI LB1TI K`
5. "Send Call": `KY LB1TI`

F1-F5 short press (slots 0-4) are assigned to macros 1-5. F6 and all long press slots (6-11) are unassigned.

## Error Handling

Common return values:
- `ESP_OK` - Success
- `ESP_ERR_NOT_FOUND` - Macro doesn't exist or not enabled
- `ESP_ERR_INVALID_ARG` - Invalid macro ID or slot index
  - Macro operations: ID must be 1-50
  - Slot assignment: ID 0-50 (0 = clear), slot 0-11
- `ESP_ERR_INVALID_STATE` - Storage not initialized

## Dependencies

- ESP-IDF NVS Flash
