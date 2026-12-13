
#pragma once

#include "RadioCommand.h"
#include <string_view>
#include "CatParser.h"

class ISerialChannel;

namespace radio {

class RadioManager;
class CommandDispatcher;

/**
 * @brief Unified CAT handler that processes commands from both local (USB) and remote (radio) sources
 * 
 * This replaces the old separate LocalCATHandler and RadioCATHandler with a single,
 * unified handler that uses the CatParser and CommandDispatcher system.
 */
class CATHandler {
public:
    CATHandler(CommandDispatcher& dispatcher, RadioManager& manager, 
               ISerialChannel& radioSerial, ISerialChannel& usbSerial, CommandSource source);
    ~CATHandler();

    CATHandler(const CATHandler&) = delete;
    CATHandler& operator=(const CATHandler&) = delete;
    CATHandler(CATHandler&&) = delete;
    CATHandler& operator=(CATHandler&&) = delete;

    /**
     * @brief Parse a message containing one or more CAT commands/responses
     * @param message The raw CAT message string
     * @return true if any commands in the message were handled by a command handler
     *
     * IRAM_ATTR: This is a hot-path function called for every CAT message.
     * Placing it in IRAM (vs flash) reduces latency by ~20% on ESP32-S3.
     */
    bool parseMessage(std::string_view message) __attribute__((hot));

    /**
     * @brief Command source this handler was constructed for (local/panel/macro vs Remote)
     */
    [[nodiscard]] CommandSource getSource() const { return source_; }

    /**
     * @brief Statistics maintained by the underlying CAT parser (per-source)
     */
    [[nodiscard]] const UnifiedCATStatistics& getParserStatistics() const {
        return unifiedParser_.getStatistics();
    }

private:
    CommandDispatcher& dispatcher_;
    RadioManager& manager_;
    ISerialChannel& radioSerial_;
    ISerialChannel& usbSerial_;
    CommandSource source_;
    CatParser unifiedParser_;

    void reportError(std::string_view error) const;
    void logMessage(std::string_view message) const;

    static constexpr const char* TAG = "CATHandler";
};

} // namespace radio
