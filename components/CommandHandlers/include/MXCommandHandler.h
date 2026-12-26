#pragma once

#include "BaseCommandHandler.h"
#include "ISerialChannel.h"
#include <cstdint>
#include <optional>
#include <string_view>

namespace storage {
class MacroStorage;
}

namespace radio {
// Forward declarations
class RadioManager;

/**
     * @brief Handler for user-definable macro commands (MX protocol)
     *
     * Implements the MX protocol for querying, defining, and executing
     * user-defined CAT command macros. Macros are stored persistently in panel NVS
     * and can be assigned to F1-F6 buttons.
     *
     * Protocol:
     * - MXW<id>,<name>,<cmd>|<cmd>|...;   Write macro (id=01-50)
     * - MXR<id>;                          Read macro query
     * - MXR<id>,<name>,<cmd>|<cmd>|...;   Read response
     * - MXA;                              Get all F-key assignments
     * - MXA<s1>,<s2>,...,<s12>;           Assignments response (00=empty)
     * - MXA<slot>,<id>;                   Assign slot (1-12) to macro
     * - MXE<slot>;                        Execute slot (1-12, one or two digits)
     * - MXD<id>;                          Delete macro
     *
     * MXW/MXA/MXD update the macro cache synchronously; MacroStorage writes
     * NVS in the background. MXE queues the slot on the macro worker.
     *
     * A successful change from any source but the display is also announced to the display,
     * in the frames it reads as answers:
     * - MXW: MXR<id>,<name>,<cmds>;
     * - MXA: MXA<slot>,<id>;
     * - MXD: MXD<id>; then the MXA assignments response, as the delete empties slots
     *
     * Key features:
     * - Standard 2-char "MX" prefix (no parser workarounds needed)
     * - Pipe '|' separates commands internally (converted to ';' at execution)
     * - Standard ';' terminator throughout
     */
class MXCommandHandler final : public BaseCommandHandler {
public:
    explicit MXCommandHandler(storage::MacroStorage &macroStorage)
        : BaseCommandHandler({"MX"}, "User-Definable Macros"), macroStorage_(macroStorage)
    {}

    ~MXCommandHandler() override = default;

    bool handleCommand(const RadioCommand &command, ISerialChannel &radioSerial, ISerialChannel &usbSerial,
                       RadioManager &radioManager) override;

    /**
         * @brief Parse an MXE frame strictly
         * @param raw Frame such as "MXE7;" (trailing ';' optional)
         * @return 0-based slot index (0-11), or nullopt unless the frame is
         *         "MXE" + one or two decimal digits with value 1-12
         */
    static std::optional<uint8_t> parseExecuteSlot(std::string_view raw);

private:
    static constexpr const char *TAG = "MXCommandHandler";

    storage::MacroStorage &macroStorage_;

    // Protocol handlers
    bool handleMXW(const RadioCommand &command, ISerialChannel &usbSerial, RadioManager &radioManager);

    bool handleMXR(const RadioCommand &command, ISerialChannel &usbSerial, RadioManager &radioManager);

    bool handleMXA(const RadioCommand &command, ISerialChannel &usbSerial, RadioManager &radioManager);

    bool handleMXE(const RadioCommand &command, ISerialChannel &radioSerial, RadioManager &radioManager);

    bool handleMXD(const RadioCommand &command, ISerialChannel &usbSerial, RadioManager &radioManager);

    // Helper: Tell the display about a change it did not make itself (the source
    // already got its acknowledgment)
    static void announceToDisplay(const RadioCommand &command, std::string_view frame,
                                  const RadioManager &radioManager);

    // Helper: Build the MXA response with all slot assignments
    // Format: MXA<s1>,<s2>,...,<s12>;
    std::string buildMXAResponse() const;

    // Helper: Build MXR response for a single macro
    // Format: MXR<ID>,<name>,<commands>;
    std::string buildMXRResponse(uint8_t macro_id) const;

    // Helper: Parse macro ID from command (format: 2-digit zero-padded 01-50)
    static uint8_t parseMacroId(std::string_view param);
};

} // namespace radio
