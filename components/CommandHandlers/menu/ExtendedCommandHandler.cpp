#include "ExtendedCommandHandler.h"
#include "CatSetFrame.h"
#include "RadioManager.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <algorithm>
#include <array>
#include <charconv>
#include <iomanip>
#include <sstream>
#include <string_view>

namespace radio {
namespace {
using namespace std::string_view_literals;

constexpr auto MENU_ITEMS = std::to_array<ExtendedMenuItem>({
    ExtendedMenuItem{"000"sv, "Version information"sv, 0, ExValueKind::ReadOnly},
    ExtendedMenuItem{"001"sv, "Power on message"sv, 0, ExValueKind::Text},
    ExtendedMenuItem{"002"sv, "Display brightness"sv, 6},
    ExtendedMenuItem{"003"sv, "Back light color"sv, 9},
    ExtendedMenuItem{"004"sv, "Panel key response for double function"sv, 2},
    ExtendedMenuItem{"005"sv, "Beep volume"sv, 20},
    ExtendedMenuItem{"006"sv, "Sidetone volume"sv, 20},
    ExtendedMenuItem{"007"sv, "Message playback volume"sv, 20},
    ExtendedMenuItem{"008"sv, "Voice guide volume"sv, 20},
    ExtendedMenuItem{"009"sv, "Voice guide speed"sv, 4},
    ExtendedMenuItem{"010"sv, "Voice guide language"sv, 1},
    ExtendedMenuItem{"011"sv, "Auto announcement"sv, 2},
    ExtendedMenuItem{"012"sv, "MHz step (MHz)"sv, 2},
    ExtendedMenuItem{"013"sv, "Tuning control adjustment rate (Hz)"sv, 2},
    ExtendedMenuItem{"014"sv, "MULTI/CH control rounding off process"sv, 1},
    ExtendedMenuItem{"015"sv, "Dedicated step change inside BC band (AM)"sv, 1},
    ExtendedMenuItem{"016"sv, "MULTI/CH control step change for SSB (kHz)"sv, 6},
    ExtendedMenuItem{"017"sv, "MULTI/CH control step change for CW/FSK (kHz)"sv, 6},
    ExtendedMenuItem{"018"sv, "MULTI/CH control step change for AM (kHz)"sv, 10},
    ExtendedMenuItem{"019"sv, "MULTI/CH control step change for FM (kHz)"sv, 10},
    ExtendedMenuItem{"020"sv, "Shiftable RX frequency during split transmission"sv, 1},
    ExtendedMenuItem{"021"sv, "Maximum number of Quick Memory channels"sv, 2},
    ExtendedMenuItem{"022"sv, "Temporary variable of the standard/extension memory frequency"sv, 1},
    ExtendedMenuItem{"023"sv, "Program Scan slow down function"sv, 1},
    ExtendedMenuItem{"024"sv, "Program Scan slow down frequency range (Hz)"sv, 4},
    ExtendedMenuItem{"025"sv, "Program Scan hold"sv, 1},
    ExtendedMenuItem{"026"sv, "Scan Resume method"sv, 1},
    ExtendedMenuItem{"027"sv, "Auto mode change"sv, 1},
    ExtendedMenuItem{"028"sv, "Low Cut / Low Cut and Width/Shift change (SSB)"sv, 1},
    ExtendedMenuItem{"029"sv, "Low Cut / Low Cut and Width/Shift change (SSB-DATA)"sv, 1},
    ExtendedMenuItem{"030"sv, "Following speed setting of AUTO NOTCH"sv, 4},
    ExtendedMenuItem{"031"sv, "SSB/AM Low Cut transmit filter (Hz)"sv, 5},
    ExtendedMenuItem{"032"sv, "SSB/AM High Cut transmit filter (Hz)"sv, 5},
    ExtendedMenuItem{"033"sv, "SSB-DATA Low Cut transmit filter (Hz)"sv, 5},
    ExtendedMenuItem{"034"sv, "SSB-DATA High Cut transmit filter (Hz)"sv, 5},
    ExtendedMenuItem{"035"sv, "Effective change of Speech Processor"sv, 1},
    ExtendedMenuItem{"036"sv, "Transmit equalizer"sv, 7},
    ExtendedMenuItem{"037"sv, "Receive equalizer"sv, 7},
    ExtendedMenuItem{"038"sv, "Electronic keyer operation mode"sv, 1},
    ExtendedMenuItem{"039"sv, "Insert keying ON/OFF"sv, 1},
    ExtendedMenuItem{"040"sv, "Side tone/pitch frequency setting (Hz)"sv, 14},
    ExtendedMenuItem{"041"sv, "CW clipping (ms)"sv, 3},
    ExtendedMenuItem{"042"sv, "Keying weight ratio"sv, 16},
    ExtendedMenuItem{"043"sv, "Reverse keying auto weight ratio"sv, 1},
    ExtendedMenuItem{"044"sv, "Bug key function"sv, 1},
    ExtendedMenuItem{"045"sv, "Paddle dot/dash replacement setting"sv, 1},
    ExtendedMenuItem{"046"sv, "Mic paddle function"sv, 1},
    ExtendedMenuItem{"047"sv, "Auto CW TX in SSB mode"sv, 1},
    ExtendedMenuItem{"048"sv, "Frequency correction for changing SSB to CW mode"sv, 1},
    ExtendedMenuItem{"049"sv, "Break-in null configuration at time of keying speed configuration"sv, 1},
    ExtendedMenuItem{"050"sv, "FSK shift"sv, 3},
    ExtendedMenuItem{"051"sv, "FSK keying polarity"sv, 1},
    ExtendedMenuItem{"052"sv, "FSK tone frequency (Hz)"sv, 1},
    ExtendedMenuItem{"053"sv, "Mic gain for FM"sv, 2},
    ExtendedMenuItem{"054"sv, "Power fine"sv, 1},
    ExtendedMenuItem{"055"sv, "Time-out Timer"sv, 5},
    ExtendedMenuItem{"056"sv, "Configuring the Transverter function and power down"sv, 2},
    ExtendedMenuItem{"057"sv, "TX hold when AT completes tuning"sv, 1},
    ExtendedMenuItem{"058"sv, "AT operation when receiving"sv, 1},
    ExtendedMenuItem{"059"sv, "HF linear amplifier control"sv, 5},
    ExtendedMenuItem{"060"sv, "50 MHz linear amplifier control"sv, 5},
    ExtendedMenuItem{"061"sv, "Constant recording"sv, 1},
    ExtendedMenuItem{"062"sv, "Voice/message playback repeat"sv, 1},
    ExtendedMenuItem{"063"sv, "Voice/message playback repeat duration (seconds)"sv, 60},
    ExtendedMenuItem{"064"sv, "Split transfer function"sv, 3},
    ExtendedMenuItem{"065"sv, "Write split transfer data to the VFO"sv, 1},
    ExtendedMenuItem{"066"sv, "Transmit inhibit"sv, 1},
    ExtendedMenuItem{"067"sv, "COM port communication speed"sv, 5},
    ExtendedMenuItem{"068"sv, "USB port communication speed"sv, 5},
    ExtendedMenuItem{"069"sv, "DATA modulation line"sv, 1},
    ExtendedMenuItem{"070"sv, "Audio source of SEND/PTT transmission for data mode"sv, 1},
    ExtendedMenuItem{"071"sv, "USB audio input level"sv, 9},
    ExtendedMenuItem{"072"sv, "USB audio output level"sv, 9},
    ExtendedMenuItem{"073"sv, "ACC2 terminal AF input level"sv, 9},
    ExtendedMenuItem{"074"sv, "ACC2 terminal AF output level"sv, 9},
    ExtendedMenuItem{"075"sv, "External AF output beep mix"sv, 1},
    ExtendedMenuItem{"076"sv, "DATA VOX"sv, 1},
    ExtendedMenuItem{"077"sv, "DATA VOX delay"sv, 20},
    ExtendedMenuItem{"078"sv, "DATA VOX gain for USB audio input"sv, 9},
    ExtendedMenuItem{"079"sv, "DATA VOX gain for ACC2 terminal input"sv, 9},
    ExtendedMenuItem{"080"sv, "PKS polarity change"sv, 1},
    ExtendedMenuItem{"081"sv, "Busy transmit inhibit"sv, 1},
    ExtendedMenuItem{"082"sv, "CTCSS mute operation change"sv, 1},
    ExtendedMenuItem{"083"sv, "PSQ control signal logic selection"sv, 1},
    ExtendedMenuItem{"084"sv, "PSQ control signal output condition"sv, 5},
    ExtendedMenuItem{"085"sv, "DRV connector output function"sv, 1},
    ExtendedMenuItem{"086"sv, "APO function (minutes)"sv, 3},
    ExtendedMenuItem{"087"sv, "Panel PF A function"sv, 255},
    ExtendedMenuItem{"088"sv, "Panel PF B function"sv, 255},
    ExtendedMenuItem{"089"sv, "RIT Key function"sv, 255},
    ExtendedMenuItem{"090"sv, "XIT Key function"sv, 255},
    ExtendedMenuItem{"091"sv, "CL Key function"sv, 255},
    ExtendedMenuItem{"092"sv, "Front panel MULTI/CH key assignment (exclude CW mode)"sv, 255},
    ExtendedMenuItem{"093"sv, "Front panel MULTI/CH key assignment (CW mode)"sv, 255},
    ExtendedMenuItem{"094"sv, "Mic PF 1 function"sv, 255},
    ExtendedMenuItem{"095"sv, "Mic PF 2 function"sv, 255},
    ExtendedMenuItem{"096"sv, "Mic PF 3 function"sv, 255},
    ExtendedMenuItem{"097"sv, "Mic PF 4 function"sv, 255},
    ExtendedMenuItem{"098"sv, "Mic PF (DWN) function"sv, 255},
    ExtendedMenuItem{"099"sv, "Mic PF (UP) function"sv, 255},
});
} // namespace


ExtendedCommandHandler::ExtendedCommandHandler() : BaseCommandHandler({"EX"}, "Extended Menu Commands") {}


bool ExtendedCommandHandler::handleCommand(const RadioCommand &command, ISerialChannel &radioSerial,
                                           ISerialChannel &usbSerial, RadioManager &radioManager)
{
    ESP_LOGV(TAG_EX, "Handling EX command: %s", command.command.c_str());

    std::string_view menuNumber;
    std::string_view value;

    if (isQuery(command)) {
        // EX[ddd]0000;  -> take the 3-digit menu number as a view
        std::string_view msg = command.originalMessage; // originalMessage is std::string
        if (msg.size() >= 5) {
            menuNumber = msg.substr(2, 3); // view into originalMessage
        } else {
            ESP_LOGW(TAG_EX, "EX READ command too short: %s", command.originalMessage.c_str());
            return false;
        }
    } else {
        // Provide an overload: bool parseEXCommand(const RadioCommand&, std::string_view&, std::string_view&);
        if (!parseEXCommand(command, menuNumber, value)) {
            ESP_LOGW(TAG_EX, "Failed to parse EX command");
            return false;
        }
    }

    // Provide an overload: const ExtendedMenuItem* findMenuItem(std::string_view);
    const ExtendedMenuItem *menuItem = findMenuItem(menuNumber);
    if (!menuItem) {
        ESP_LOGW(TAG_EX, "Unknown EX menu number: %.*s", int(menuNumber.size()), menuNumber.data());
        return false;
    }

    auto &menuState = radioManager.getExtendedMenuState();

    if (isQuery(command)) {
        if (command.isCatClient()) {
            // cacheKey = "EX" + menuNumber (no temporary allocations besides the key itself)
            std::string cacheKey;
            cacheKey.reserve(2 + menuNumber.size());
            cacheKey += "EX";
            cacheKey.append(menuNumber.data(), menuNumber.size());

            if (isCacheFresh(radioManager, cacheKey, TTL_STATIC_CONFIG)) {
                std::string_view currentValue = menuState.getValue(menuNumber);
                if (!currentValue.empty()) {
                    std::string response = formatEXResponse(menuNumber, currentValue);
                    respondToSource(command, response, usbSerial, radioManager);
                } else {
                    const uint64_t nowUs = esp_timer_get_time();
                    radioManager.noteQueryOrigin("EX", command.source, nowUs);
                    sendQuery(radioSerial, radioManager, "EX", command.originalMessage);
                }
            } else {
                std::string_view currentValue = menuState.getValue(menuNumber);
                if (!currentValue.empty()) {
                    std::string response = formatEXResponse(menuNumber, currentValue);
                    respondToSource(command, response, usbSerial, radioManager);
                    const uint64_t nowUs = esp_timer_get_time();
                    radioManager.noteQueryOrigin("EX", command.source, nowUs);
                    sendQuery(radioSerial, radioManager, "EX", command.originalMessage);
                } else {
                    const uint64_t nowUs = esp_timer_get_time();
                    radioManager.noteQueryOrigin("EX", command.source, nowUs);
                    sendQuery(radioSerial, radioManager, "EX", command.originalMessage);
                }
            }
        } else {
            const uint64_t nowUs = esp_timer_get_time();
            radioManager.noteQueryOrigin("EX", command.source, nowUs);
            sendQuery(radioSerial, radioManager, "EX", command.originalMessage);
        }
        return true;
    }

    if (isSet(command)) {
        // Spec shape first (menu 000-099, "0000", 1-8 value characters; EX...0000;
        // alone is the read form), then the per-menu values ARCI knows.
        const auto frame = cat::spec::formatSet("EX", {menuNumber, "0000", value});
        if (!frame) {
            ESP_LOGW(TAG_EX, "EX set rejected by spec: %s", command.originalMessage.c_str());
            return false;
        }
        if (!isValidParameterValue(*menuItem, value)) {
            ESP_LOGW(TAG_EX, "Invalid value '%.*s' for EX menu %.*s (%s)", int(value.size()), value.data(),
                     int(menuNumber.size()), menuNumber.data(), menuItem->function.data());
            return false;
        }

        menuState.setValue(menuNumber, value);

        // Dispatch helpers (you already updated these to take string_view)
        if (menuNumber == "056") handleEX056_UpdateTransverter(value, radioManager, /*isAnswer=*/false);

        uint64_t now = esp_timer_get_time();
        std::string cacheKey;
        cacheKey.reserve(2 + menuNumber.size());
        cacheKey += "EX";
        cacheKey.append(menuNumber.data(), menuNumber.size());
        radioManager.getState().commandCache.record(cacheKey, now);

        ESP_LOGD(TAG_EX, "Set EX menu %.*s (%s) to '%.*s'", int(menuNumber.size()), menuNumber.data(),
                 menuItem->function.data(), int(value.size()), value.data());

        if (shouldSendToRadio(command)) {
            sendToRadio(radioSerial, frame->view());
        }
        return true;
    }

    if (command.type == CommandType::Answer) {
        menuState.setValue(menuNumber, value);

        if (menuNumber == "056") handleEX056_UpdateTransverter(value, radioManager, /*isAnswer=*/true);

        uint64_t now = esp_timer_get_time();
        std::string cacheKey;
        cacheKey.reserve(2 + menuNumber.size());
        cacheKey += "EX";
        cacheKey.append(menuNumber.data(), menuNumber.size());
        radioManager.getState().commandCache.record(cacheKey, now);

        ESP_LOGD(TAG_EX, "Updated EX menu %.*s (%s) from radio: '%.*s'", int(menuNumber.size()), menuNumber.data(),
                 menuItem->function.data(), int(value.size()), value.data());

        {
            std::string response = formatEXResponse(menuNumber, value);
            routeAnswerResponse(command, response, usbSerial, radioManager);
        }
        return true;
    }

    return false;
}

const ExtendedMenuItem *ExtendedCommandHandler::findMenuItem(std::string_view menuNumber) const
{
    for (const auto &item : MENU_ITEMS) {
        if (item.menuNumber == menuNumber) {
            return &item;
        }
    }
    return nullptr;
}


bool ExtendedCommandHandler::isValidParameterValue(const ExtendedMenuItem &menuItem, const std::string_view value) const
{
    switch (menuItem.kind) {
    case ExValueKind::ReadOnly:
        return false;
    case ExValueKind::Text:
        return true; // the CAT spec frame already limits the length
    case ExValueKind::Number:
        break;
    }

    unsigned number{}; // unsigned: from_chars then refuses a sign, "-0" included
    const char *last = value.data() + value.size();
    const auto [end, error] = std::from_chars(value.data(), last, number);
    return error == std::errc{} && end == last && number <= menuItem.maxValue;
}

bool ExtendedCommandHandler::parseEXCommand(const RadioCommand &command, std::string_view &menuNumber,
                                            std::string_view &value)
{
    // Parse directly from the original message to ensure string_view lifetime safety.
    // Expected formats:
    //  - EX[ddd]0000;             (query)
    //  - EX[ddd]0000[value];      (set/answer, value up to 8 chars)
    const std::string_view msg = command.originalMessage;
    if (msg.size() < 2 + 7 + 1) { // "EX" + "ddd0000" + ";"
        ESP_LOGW(TAG_EX, "EX command too short: %.*s", int(msg.size()), msg.data());
        return false;
    }

    // Verify prefix
    if (!msg.starts_with("EX")) {
        ESP_LOGW(TAG_EX, "EX command missing prefix: %.*s", int(msg.size()), msg.data());
        return false;
    }

    // Locate terminating semicolon
    const size_t semi = msg.rfind(';');
    if (semi == std::string_view::npos || semi < 2 + 7) {
        ESP_LOGW(TAG_EX, "EX command missing terminator: %.*s", int(msg.size()), msg.data());
        return false;
    }

    // Extract menu number and padding from fixed offsets
    menuNumber = msg.substr(2, 3);
    const std::string_view padding = msg.substr(5, 4);
    if (padding != "0000") {
        ESP_LOGW(TAG_EX, "EX command invalid padding: %.*s", int(padding.size()), padding.data());
        return false;
    }

    // Extract value if present (between index 9 and the semicolon)
    if (semi == 2 + 7) {
        value = std::string_view{}; // pure query-style payload
    } else {
        value = msg.substr(2 + 7, semi - (2 + 7));
        if (value.size() > 8) {
            ESP_LOGW(TAG_EX, "EX command value too long (max 8 chars): %.*s", int(value.size()), value.data());
            return false;
        }
    }

    ESP_LOGV(TAG_EX, "Parsed EX command: menu=%.*s, value=%.*s", int(menuNumber.size()), menuNumber.data(),
             int(value.size()), value.data());
    return true;
}


std::string ExtendedCommandHandler::formatEXResponse(const std::string_view menuNumber,
                                                     const std::string_view value) const
{
    const std::string_view trunc = value.substr(0, std::min<size_t>(value.size(), 8));

    std::string out;
    out.reserve(2 + menuNumber.size() + 4 + (value.empty() ? 0 : trunc.size()) + 1);

    out += "EX";
    out += menuNumber;
    out += "0000";
    if (!value.empty()) out += trunc;
    out.push_back(';');

    return out;
}

void ExtendedCommandHandler::handleEX056_UpdateTransverter(const std::string_view value, RadioManager &radioManager,
                                                           const bool isAnswer) const
{
    // Parse decimal strictly: all chars consumed, detect overflow.
    int num{};
    bool parsed = false;
    if (!value.empty()) {
        const char *first = value.data();
        const char *last = first + value.size();
        auto res = std::from_chars(first, last, num, 10);
        parsed = (res.ec == std::errc{} && res.ptr == last);
    }

    if (!parsed) {
        ESP_LOGW(TAG_EX, "EX056: invalid value: %.*s", int(value.size()), value.data());
        return;
    }

    // Radio answers repeat on every boot sync; log at INFO only when the stored value changes.
    if (num == 1 || num == 2) {
        const bool changed = !radioManager.getState().transverter.exchange(true, std::memory_order_relaxed);
        if (isAnswer && changed)
            ESP_LOGI(TAG_EX, "Transverter enabled via EX056 answer (value: %.*s)", int(value.size()), value.data());
        else
            ESP_LOGD(TAG_EX, "Transverter enabled via EX056 (value: %.*s)", int(value.size()), value.data());
    } else if (num == 0) {
        const bool changed = radioManager.getState().transverter.exchange(false, std::memory_order_relaxed);
        if (isAnswer && changed)
            ESP_LOGI(TAG_EX, "Transverter disabled via EX056 answer (value: %.*s)", int(value.size()), value.data());
        else
            ESP_LOGD(TAG_EX, "Transverter disabled via EX056 (value: %.*s)", int(value.size()), value.data());
    } else {
        ESP_LOGW(TAG_EX, "EX056: unsupported value: %.*s", int(value.size()), value.data());
    }
}
} // namespace radio
