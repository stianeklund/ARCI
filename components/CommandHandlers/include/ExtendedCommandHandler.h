#pragma once

#include "BaseCommandHandler.h"
#include "RadioState.h"
#include <string>
#include <string_view>

namespace radio {
    struct ExtendedMenuItem {
        std::string_view menuNumber;
        std::string_view function;
        std::string_view allowedValues; // '|' separated list; empty means unconstrained
    };

    class ExtendedCommandHandler final : public BaseCommandHandler {
    public:
        ExtendedCommandHandler();

        bool handleCommand(const RadioCommand &command,
                           ISerialChannel &radioSerial,
                           ISerialChannel &usbSerial,
                           RadioManager &radioManager) override;

    private:
        /**
         * @brief Find menu item by menu number
         * @param menuNumber Menu number as string (000-099)
         * @return Pointer to menu item, or nullptr if not found
         */
        [[nodiscard]] const ExtendedMenuItem *findMenuItem(std::string_view menuNumber) const;

        /**
         * @brief Validate parameter value for a menu item
         * @param menuItem The menu item to validate against
         * @param value The value to validate
         * @return true if value is valid for this menu item
         */
        [[nodiscard]] bool isValidParameterValue(const ExtendedMenuItem &menuItem, std::string_view value) const;

        /**
         * @brief Parse EX command parameters
         * @param command The EX command to parse
         * @param menuNumber Out parameter for menu number (000-099)
         * @param value Out parameter for value (for Set commands)
         * @return true if parsing succeeded
         */
        static bool parseEXCommand(const RadioCommand &command, std::string_view &menuNumber, std::string_view &value);

        /**
         * @brief Format EX response
         * @param menuNumber Menu number (000-099)
         * @param value Menu value
         * @return Formatted EX response string
         */
        [[nodiscard]] std::string formatEXResponse(std::string_view menuNumber, std::string_view value) const;

        // Transverter-related helpers (extracted for clarity and reuse)
        void handleEX056_UpdateTransverter(std::string_view value, RadioManager &radioManager, bool isAnswer) const;

        void handleEX059_UpdateHfLinear(std::string_view value, RadioManager &radioManager, bool isAnswer) const;

        void handleEX060_UpdateVhfLinear(std::string_view value, RadioManager &radioManager, bool isAnswer) const;

        void handleEX085_UpdateDrvConnector(std::string_view value, RadioManager &radioManager, bool isAnswer) const;
    };

    static constexpr const char *TAG_EX = "ExtendedCommandHandler";
} // namespace radio
