#include "StatusInfoCommandHandler.h"
#include "CatSpec.h"
#include "RadioManager.h"
#include "RadioState.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_err.h"
#include <algorithm>
#include <array>
#include <charconv>
#include <string>
#include <string_view>
#include "sdkconfig.h"

namespace {

constexpr size_t IF_RESPONSE_RESERVE = 48;

void appendZeroPadded(std::string &out, uint64_t value, size_t width)
{
    const uint64_t original = value;
    std::array<char, 32> buffer{};
    size_t writePos = width;
    while (writePos > 0) {
        buffer[--writePos] = static_cast<char>('0' + (value % 10));
        value /= 10;
    }

    if (value != 0) {
        std::array<char, 32> fallback{};
        auto [ptr, ec] = std::to_chars(fallback.data(), fallback.data() + fallback.size(), original);
        if (ec == std::errc()) {
            out.append(fallback.data(), ptr);
            return;
        }
    }

    out.append(buffer.data(), width);
}

// One-digit IF/XI field: the value when it is in [0, maxValue], else '0'.
char singleDigitField(const int value, const int maxValue)
{
    return (value >= 0 && value <= maxValue) ? static_cast<char>('0' + value) : '0';
}

} // namespace

namespace radio {

StatusInfoCommandHandler::StatusInfoCommandHandler()
    : BaseCommandHandler({"TY", "RS", "SM", "RM", "IF", "ID", "BY", "FV", "RI", "XI"}, "Status & Information Commands")
{}

bool StatusInfoCommandHandler::handleCommand(const RadioCommand &command, ISerialChannel &radioSerial,
                                             ISerialChannel &usbSerial, RadioManager &radioManager)
{
    ESP_LOGV(TAG, "Handling status/info command: %s", command.command.c_str());

    if (command.command == "SM") {
        return handleSM(command, radioSerial, usbSerial, radioManager);
    }
    if (command.command == "RM") {
        return handleRM(command, radioSerial, usbSerial, radioManager);
    }
    if (command.command == "IF") {
        return handleIF(command, radioSerial, usbSerial, radioManager);
    }
    if (command.command == "ID") {
        return handleID(command, radioSerial, usbSerial, radioManager);
    }
    if (command.command == "BY") {
        return handleBY(command, radioSerial, usbSerial, radioManager);
    }
    if (command.command == "RS") {
        respondToSource(command, buildCommand("RS", "0"), usbSerial, radioManager);
        return true;
    }
    if (command.command == "TC") {
        respondToSource(command, buildCommand("TC ", "1"), usbSerial, radioManager);
        return true;
    }
    if (command.command == "TY") {
        // TY: Type (undocumented) -> "TYK00;" Possibly for TYPE Kenwood or TYPE K (USA), TYPE E (Europe)?
        if (isQuery(command)) {
            // Fixed-answer: do not traverse RRC; always answer locally
            respondToSource(command, buildCommand("TYK", "00"), usbSerial, radioManager);
            return true;
        }
        if (command.type == CommandType::Answer) {
            // Normalize to expected answer format
            routeAnswerResponse(command, buildCommand("TYK", "00"), usbSerial, radioManager);
            return true;
        }
        return false;
    }
    if (command.command == "XI") {
        // XI: Transmit frequency/mode read
        if (isQuery(command)) {
            if (command.isCatClient()) {
                auto &state = radioManager.getState();

                const auto selectVfoFrequency = [&state](const int vfo) -> uint64_t {
                    switch (vfo) {
                    case 0:
                        return state.vfo.vfoAFrequency.load();
                    case 1:
                        return state.vfo.vfoBFrequency.load();
                    default:
                        break;
                    }
                    return 0ULL;
                };

                uint64_t txFrequency = selectVfoFrequency(state.vfo.currentTxVfo.load());
                if (txFrequency == 0) {
                    // Fallback to RX VFO if TX frequency is unavailable
                    txFrequency = selectVfoFrequency(state.vfo.currentRxVfo.load());
                }
                if (txFrequency == 0) {
                    // Absolute fallback to VFO A/B if state not yet populated
                    txFrequency = selectVfoFrequency(0);
                    if (txFrequency == 0) {
                        txFrequency = selectVfoFrequency(1);
                    }
                }

                const int8_t mode = state.vfo.mode.load();
                if (txFrequency == 0 || !RadioState::isValidMode(mode)) {
                    // Frequency or mode not known yet: a local XI would carry made-up
                    // fields, so ask the radio and route its answer back to this client.
                    radioManager.noteQueryOrigin("XI", command.source, esp_timer_get_time());
                    sendQuery(radioSerial, radioManager, "XI", buildCommand("XI"));
                    return true;
                }

                // Apply transverter offset for display if enabled (controlled by UIXD1/UIXD0)
                const bool offsetEnabled = state.arci.transverterOffsetEnabled.load(std::memory_order_relaxed);
                const bool transverterOn = state.transverter.load(std::memory_order_relaxed);
                if (offsetEnabled && transverterOn) {
                    const uint64_t offset = state.transverterOffsetHz.load(std::memory_order_relaxed);
                    const bool plus = state.transverterOffsetPlus.load(std::memory_order_relaxed);
                    if (offset > 0) {
                        if (plus) {
                            txFrequency += offset;
                        } else {
                            txFrequency = (txFrequency > offset) ? (txFrequency - offset) : 0ULL;
                        }
                    }
                }

                // Build XI response directly to avoid stack-heavy std::ostringstream
                std::string response;
                response.reserve(18); // "XI" + 11 freq + mode + datamode + "00" + ";"
                response.append("XI");
                // P1: 11-digit TX frequency derived from current TX VFO
                appendZeroPadded(response, txFrequency, 11);
                // P2: mode (1 digit, validated above)
                response += static_cast<char>('0' + mode);
                // P3: data mode (0/1)
                response += static_cast<char>('0' + (state.vfo.dataMode.load() ? 1 : 0));
                // P4P4: always 00
                response.append("00;");
                respondToSource(command, response, usbSerial, radioManager);
            } else if (shouldSendToRadio(command)) {
                ESP_LOGD(TAG, "XI query being sent to radio");
                sendToRadio(radioSerial, buildCommand("XI"));
            }
            return true;
        }
        if (command.type == CommandType::Answer) {
            // XIP1(11)P2P3P4P4; exactly. A malformed answer updates nothing and is not routed.
            if (!cat::spec::validate(command.originalMessage, cat::spec::FrameKind::Answer)) {
                ESP_LOGW(TAG, "XI answer rejected by spec: %s", command.originalMessage.c_str());
                return true;
            }

            // Synchronize TX-side VFO information from the radio's response
            const auto &state = radioManager.getState();
            const int txVfo = state.vfo.currentTxVfo.load();

            const std::string_view payload(command.originalMessage);
            const std::string_view freqView = payload.substr(2, 11);
            uint64_t txFrequency = 0;

            if (!freqView.empty()) {
                const auto result = std::from_chars(freqView.data(), freqView.data() + freqView.size(), txFrequency);
                if (result.ec == std::errc{} && txFrequency > 0) {
                    if (txVfo == 0) {
                        radioManager.updateVfoAFrequency(txFrequency);
                    } else if (txVfo == 1) {
                        radioManager.updateVfoBFrequency(txFrequency);
                    } else {
                        ESP_LOGW(TAG, "XI answer received but TX VFO %d is unsupported", txVfo);
                    }
                }
            }

            // Update TX mode (P2) and data mode (P3) for completeness
            const size_t modeIndex = 2 + 11;
            if (payload.length() > modeIndex) {
                const char modeChar = payload[modeIndex];
                if (modeChar >= '0' && modeChar <= '9') {
                    radioManager.updateMode(modeChar - '0');
                }
            }

            const size_t dataIndex = modeIndex + 1;
            if (payload.length() > dataIndex) {
                const char dataChar = payload[dataIndex];
                if (dataChar == '0' || dataChar == '1') {
                    // XI reports DATA state outside the normal DA handler.
                    // Preserve the PROC/DATA exclusion here as well.
                    if (dataChar == '1' && radioManager.getState().tx.processor.load()) {
                        (void)radioManager.dispatchMessage(radioManager.getPanelCATHandler(), "PR0;");
                    }
                    radioManager.updateDataMode(dataChar - '0');
                }
            }

            // Update cache to prevent unnecessary polling
            const uint64_t currentTime = esp_timer_get_time();
            radioManager.getState().commandCache.record("XI", currentTime);

            ESP_LOGD(TAG, "*** XI ANSWER RECEIVED: '%s' - CACHE UPDATED ***", command.originalMessage.c_str());

            // Route via unified policy (original formatting)
            routeAnswerResponse(command, command.originalMessage, usbSerial, radioManager);
            return true;
        }
        return false;
    }
    if (command.command == ";") {
        ESP_LOGD(TAG, "Received ; from: %d 0 local 1 remote", command.source);
        // Don't send ?; error marker to USB client - just ignore bare semicolon
        return true;
    }

    if (command.command == "FV") {
        // Firmware version
        if (isQuery(command)) {
            // Fixed-answer: do not traverse RRC; always answer locally
#ifdef CONFIG_RADIOCORE_EMULATE_TS2000
            const std::string ver = "1.20";
#else
            const std::string ver = CONFIG_RADIOCORE_FV_STRING;
#endif
            respondToSource(command, buildCommand("FV", ver), usbSerial, radioManager);
            return true;
        }
        if (command.type == CommandType::Answer) {
            std::string ver;
#ifdef CONFIG_RADIOCORE_EMULATE_TS2000
            ver = "1.20";
#else
            ver = getStringParam(command, 0, CONFIG_RADIOCORE_FV_STRING);
#endif
            routeAnswerResponse(command, buildCommand("FV", ver), usbSerial, radioManager);
            return true;
        }
        return false;
    } else if (command.command == "RI") {
        return handleRI(command, radioSerial, usbSerial, radioManager);
    }

    return false;
}

bool StatusInfoCommandHandler::handleSM(const RadioCommand &command, ISerialChannel &radioSerial,
                                        ISerialChannel &usbSerial, RadioManager &radioManager) const
{
    // SM: S-meter reading
    if (isQuery(command)) {
        // The only spec read is SM0;. A real TS-590SG answers a bare SM; with ?;
        if (!isSpecRead(command)) {
            return false;
        }
        const auto &state = radioManager.getState();

        // Polling is determined by the PHYSICAL radio's AI collector mode, not by
        // the requesting interface's virtual AI preference. In AI2/AI4 the radio
        // supplies unsolicited SM updates, so every client reads the latest received
        // value from ARCI's cache and must never generate an SM0; radio poll.
        const uint8_t radioAiMode = state.aiMode.load();
        if (radioAiMode == 2 || radioAiMode == 4) {
            respondToSource(command, formatSMeterResponse(state.meters.meterSmRaw.load()), usbSerial, radioManager);
            ESP_LOGV(TAG, "SM query served from physical AI%d stream cache (%d)", radioAiMode,
                     state.meters.meterSmRaw.load());
            return true;
        }

        // Physical AI is off: use the normal cache/refresh path, which may issue
        // a coalesced SM0; read when the cached value is stale or missing.
        return handleLocalQueryStandard(
            command, radioSerial, usbSerial, radioManager, "SM", TTL_REALTIME,
            [this](const RadioState &state) {
                // Return real cached SM value from radio
                return formatSMeterResponse(state.meters.meterSmRaw);
            },
            "0" // SM READ requires parameter 0
        );
    }

    if (command.type == CommandType::Answer) {
        ESP_LOGV(TAG, "SM ANSWER HANDLER called: originalMsg='%s', source=%d", command.originalMessage.c_str(),
                 (int)command.source);

        // SMP1P2P2P2P2;: P2 is the number of meter dots, 0-30, zero-padded to four digits.
        // A frame outside the spec stores nothing and is not routed.
        if (!cat::spec::validate(command.originalMessage, cat::spec::FrameKind::Answer)) {
            ESP_LOGW(TAG, "SM answer rejected by spec: %s", command.originalMessage.c_str());
            return true;
        }
        if (const auto smValue =
                cat::ParserUtils::parseNumber<int>(std::string_view(command.originalMessage).substr(3, 4))) {
            radioManager.getState().meters.meterSmRaw = *smValue;
            ESP_LOGV(TAG, "SM value stored: %d", *smValue);
        }

        // Always update cache timestamp when we receive answer from radio
        radioManager.getState().commandCache.record("SM", esp_timer_get_time());

        // Use unified routing for SM answers
        routeAnswerResponse(command, command.originalMessage, usbSerial, radioManager);
        return true;
    }

    return false;
}

bool StatusInfoCommandHandler::handleRM(const RadioCommand &command, ISerialChannel &radioSerial,
                                        ISerialChannel &usbSerial, RadioManager &radioManager) const
{
    // RM: Meter function (set) and reading (query)
    if (isSet(command)) {
        int func = getIntParam(command, 0, -1);
        if (func < 0 || func > 3) {
            ESP_LOGW(TAG, "Invalid RM function: %d", func);
            return false;
        }
        radioManager.getState().meters.meterFunction = func;

        // Update cache timestamp when state changes
        uint64_t currentTime = esp_timer_get_time();
        radioManager.getState().commandCache.record("RM", currentTime);

        // Forward set to radio if local
        if (shouldSendToRadio(command)) {
            std::string cmdStr = buildCommand("RM", std::to_string(func));
            sendToRadio(radioSerial, cmdStr);
        }
        return true;
    }

    // Query: return current meter selection with meter reading
    if (isQuery(command)) {
        const auto &state = radioManager.getState();

        // Helper lambda to build RM response
        auto buildRmResponse = [](const RadioState &state) {
            int currentFunc = state.meters.meterFunction;
            int meterValue = 0;
            switch (currentFunc) {
            case 1:
                meterValue = state.meters.meterSwr;
                break;
            case 2:
                meterValue = state.meters.meterComp;
                break;
            case 3:
                meterValue = state.meters.meterAlc;
                break;
            default:
                meterValue = 0;
                break;
            }
            // Build RM parameter directly to avoid stack-heavy std::ostringstream
            std::string param;
            param.reserve(5); // func(1) + meter(4)
            param += static_cast<char>('0' + currentFunc);
            appendZeroPadded(param, static_cast<uint64_t>(meterValue), 4);
            return BaseCommandHandler::buildCommand("RM", param);
        };

        // Polling is controlled by the physical radio's collector mode. Client AI
        // modes only decide which unsolicited frames each interface receives.
        const uint8_t radioAiMode = state.aiMode.load();
        if (radioAiMode == 2 || radioAiMode == 4) {
            const std::string response = buildRmResponse(state);
            respondToSource(command, response, usbSerial, radioManager);
            ESP_LOGD(TAG, "RM query served from physical AI%d stream cache", radioAiMode);
            return true;
        }

        // For AI0/AI1: use standard cache+refresh logic with appropriate TTL
        return handleLocalQueryStandard(command, radioSerial, usbSerial, radioManager, "RM", TTL_STATUS,
                                        buildRmResponse);
    }

    // Handle Answer commands from radio
    if (command.type == CommandType::Answer) {
        auto &state = radioManager.getState();

        // Parse meter function (P1) and meter value (P2: meter dots 0-30, zero-padded to 4 digits)
        if (command.paramSize() >= 2) {
            int func = getIntParam(command, 0, -1);
            std::string valueStr = getStringParam(command, 1, "");

            if (func >= 0 && func <= 3) {
                state.meters.meterFunction = func;

                // Store meter value in appropriate field based on function
                if (!valueStr.empty() && valueStr.length() <= 4) {
                    const auto meterValueOpt = cat::ParserUtils::parseNumber<int>(valueStr);
                    if (!meterValueOpt) {
                        ESP_LOGW(TAG, "RM answer: invalid meter value '%s'", valueStr.c_str());
                    } else {
                        const int meterValue = *meterValueOpt;
                        switch (func) {
                        case 1:
                            state.meters.meterSwr = meterValue;
                            ESP_LOGV(TAG, "RM SWR value stored: %d", meterValue);
                            break;
                        case 2:
                            state.meters.meterComp = meterValue;
                            ESP_LOGV(TAG, "RM COMP value stored: %d", meterValue);
                            break;
                        case 3:
                            state.meters.meterAlc = meterValue;
                            ESP_LOGV(TAG, "RM ALC value stored: %d", meterValue);
                            break;
                        default:
                            break;
                        }
                    }
                }
            }
        }

        // Update cache timestamp for AI mode compatibility
        uint64_t currentTime = esp_timer_get_time();
        radioManager.getState().commandCache.record("RM", currentTime);

        // Use unified routing for RM answers
        routeAnswerResponse(command, command.originalMessage, usbSerial, radioManager);
        return true;
    }

    return false;
}

bool StatusInfoCommandHandler::handleIF(const RadioCommand &command, ISerialChannel &radioSerial,
                                        ISerialChannel &usbSerial, RadioManager &radioManager) const
{
    // IF: Information (frequency, mode, RIT/XIT, etc.)

    // Handle queries
    if (isQuery(command)) {
        const auto &state = radioManager.getState();
        const uint64_t nowUs = esp_timer_get_time();
        const uint64_t lastIfUpdateUs = state.commandCache.get("IF");
        [[maybe_unused]] const uint64_t ageMs = lastIfUpdateUs ? (nowUs - lastIfUpdateUs) / 1000 : 0;
        ESP_LOGD(TAG, "IF QUERY: src=%d tx=%d knob=%d vfoA=%llu vfoB=%llu age=%llums", static_cast<int>(command.source),
                 state.transmitOwnership.isTransmitting(), state.panelActivity.vfoKnobActive.load(),
                 static_cast<unsigned long long>(state.vfo.vfoAFrequency.load()),
                 static_cast<unsigned long long>(state.vfo.vfoBFrequency.load()),
                 static_cast<unsigned long long>(ageMs));

        return handleLocalQueryStandard(command, radioSerial, usbSerial, radioManager, "IF", TTL_HIGH_FREQ,
                                        [this](const RadioState &st) { return formatIFResponse(st); });
    }

    if (command.type == CommandType::Answer) {
        // IF answer fields are parsed on demand from the raw frame (the parser no
        // longer materialises them as generic params, avoiding a per-frame heap
        // allocation). Layout per TS-590SG: 15 fixed-width fields after the 2-char
        // "IF" prefix and before the ';' terminator.
        const std::string_view ifFrame = command.originalMessage;
        const std::string_view ifParams =
            (ifFrame.size() >= 3 && ifFrame.back() == ';') ? ifFrame.substr(2, ifFrame.size() - 3) : std::string_view{};
        const size_t ifFieldCount = (ifParams.size() >= 34) ? 15u : 0u;
        const auto ifField = [ifParams](size_t idx) -> std::string_view {
            switch (idx) {
            case 0:
                return ifParams.substr(0, 11); // P1: frequency (11 digits)
            case 1:
                return ifParams.substr(11, 5); // P2: 5 spaces
            case 2:
                return ifParams.substr(16, 5); // P3: RIT/XIT offset (signed)
            case 3:
                return ifParams.substr(21, 1); // P4: RIT status
            case 4:
                return ifParams.substr(22, 1); // P5: XIT status
            case 5:
                return ifParams.substr(23, 1); // P6: mem ch hundreds
            case 6:
                return ifParams.substr(24, 2); // P7: mem ch tens+ones
            case 7:
                return ifParams.substr(26, 1); // P8: TX/RX status
            case 8:
                return ifParams.substr(27, 1); // P9: mode
            case 9:
                return ifParams.substr(28, 1); // P10: VFO/Memory
            case 10:
                return ifParams.substr(29, 1); // P11: scan
            case 11:
                return ifParams.substr(30, 1); // P12: split
            case 12:
                return ifParams.substr(31, 1); // P13: tone status
            case 13:
                return ifParams.substr(32, 2); // P14: tone freq idx
            case 14:
                return ifParams.substr(34, 1); // P15: reserved
            default:
                return std::string_view{};
            }
        };
        // Mirror BaseCommandHandler::getStringParam/getIntParam semantics for IF fields.
        const auto ifStr = [&](size_t idx) -> std::string {
            return (idx < ifFieldCount) ? std::string(ifField(idx)) : std::string();
        };
        const auto ifInt = [&](size_t idx, int def) -> int {
            if (idx >= ifFieldCount) return def;
            const std::string_view sv = ifField(idx);
            int result = 0;
            const auto [ptr, ec] = std::from_chars(sv.data(), sv.data() + sv.size(), result);
            return (ec == std::errc{} && ptr == sv.data() + sv.size()) ? result : def;
        };

        // Parse IF answer parameters and update state
        if (ifFieldCount >= 5) {
            auto &state = radioManager.getState();

            const int txRxState = ifInt(7, -1); // P8: 0=RX, 1=TX
            const bool isTransmitFrame = (txRxState == 1);
            const int reportedVfo = ifInt(9, -1); // P10: VFO/Memory selection (0=A,1=B,2=Memory)

            // P1: 11-digit frequency (skip state update while local tuning is active)
            if (std::string freqStr = ifStr(0); !freqStr.empty() && freqStr.length() >= 11) {
                uint64_t frequency = 0;
                const auto freqParseResult =
                    std::from_chars(freqStr.data(), freqStr.data() + freqStr.size(), frequency);

                if (freqParseResult.ec == std::errc{} && frequency > 0) {
                    int targetVfo = reportedVfo;

                    if (!state.panelActivity.vfoKnobActive.load()) {

                        if (targetVfo < 0 || targetVfo > 2) {
                            const int fallbackVfo =
                                isTransmitFrame ? state.vfo.currentTxVfo.load() : state.vfo.currentRxVfo.load();
                            targetVfo = fallbackVfo;
                        }

                        [[maybe_unused]] bool updated = false;
                        switch (targetVfo) {
                        case 0:
                            updated = radioManager.updateVfoAFrequency(frequency);
                            break;
                        case 1:
                            updated = radioManager.updateVfoBFrequency(frequency);
                            break;
                        default:
                            ESP_LOGD(TAG, "IF answer frequency for unsupported VFO %d - skipping cache update",
                                     targetVfo);
                            break;
                        }

                        ESP_LOGV(TAG, "IF answer: vfo%c=%llu %s", targetVfo == 0 ? 'A' : 'B',
                                 static_cast<unsigned long long>(frequency), updated ? "(changed)" : "(unchanged)");
                    } else {
                        ESP_LOGV(TAG, "IF ANSWER ignored due to tuning (freq=%s, targetVfo=%d)", freqStr.c_str(),
                                 targetVfo);
                    }
                } else {
                    ESP_LOGW(TAG, "IF answer contained invalid frequency payload: %s", freqStr.c_str());
                }
            }

            if (reportedVfo >= 0 && reportedVfo <= 2) {
                if (isTransmitFrame) {
                    radioManager.updateTxVfo(reportedVfo);
                } else {
                    radioManager.updateRxVfo(reportedVfo);
                }
            }

            // P3: RIT/XIT offset (5 chars, signed)
            if (std::string offsetStr = ifStr(2); offsetStr.length() == 5) {
                const auto magnitude = cat::ParserUtils::parseNumber<int>(std::string_view(offsetStr).substr(1));
                if (!magnitude) {
                    ESP_LOGW(TAG, "IF answer: invalid RIT/XIT offset field '%s'", offsetStr.c_str());
                } else if (offsetStr[0] == ' ') {
                    radioManager.updateRitOffset(*magnitude);
                } else if (offsetStr[0] == '-') {
                    radioManager.updateRitOffset(-*magnitude);
                }
            }

            // P4: RIT status
            if (std::string ritStr = ifStr(3); !ritStr.empty()) {
                bool ritOn = ritStr == "1";
                radioManager.updateRitEnabled(ritOn);
            }

            // P5: XIT status
            if (std::string xitStr = ifStr(4); !xitStr.empty()) {
                bool xitOn = xitStr == "1";
                radioManager.updateXitEnabled(xitOn);
            }
        }

        // Process additional parameters if available (P6-P15)
        if (ifFieldCount >= 15) {
            auto &state = radioManager.getState();

            // P6+P7: Memory channel (P6=hundreds, P7=tens+ones)
            std::string hundredsStr = ifStr(5);
            if (std::string tensOnesStr = ifStr(6); !hundredsStr.empty() && !tensOnesStr.empty()) {
                if (const auto channel = cat::ParserUtils::parseNumber<int>(hundredsStr + tensOnesStr)) {
                    state.memory.memoryChannel.store(*channel);
                } else {
                    ESP_LOGW(TAG, "IF answer: invalid memory channel '%s%s'", hundredsStr.c_str(), tensOnesStr.c_str());
                }
            }

            // P8: TX/RX status. The radio is the authority; TransmitOwnership applies its
            // report under the same lock as the local TX/RX paths and the tx_timeout task.
            if (std::string txRxStr = ifStr(7); !txRxStr.empty()) {
                if (txRxStr == "1") {
                    // Decided only by whether anyone owns TX, never by whether IF was queried:
                    // the tx_timeout task polls IF; while transmitting, so a TX answer is then
                    // always solicited, and reassigning on it would reset the TX timeout.
                    state.transmitOwnership.onRadioReportedTx(esp_timer_get_time());
                } else if (const auto rx = state.transmitOwnership.onRadioReportedRx(); rx.wasTransmitting) {
                    const bool expected = rx.previousOwner == CommandSource::Remote ||
                                          state.queryTracker.wasRecentlyQueried("IF", esp_timer_get_time());
                    if (expected) {
                        ESP_LOGI(TAG, "IF: radio reports RX, TX of source %d ended", sourceLogId(rx.previousOwner));
                    } else {
                        ESP_LOGW(TAG, "IF: unsolicited RX while source %d owned TX, TX ended",
                                 sourceLogId(rx.previousOwner));
                    }

                    // Broadcast RX; so external controllers (e.g. Remoterig front-ends) release PTT
                    const std::string rxMsg = buildCommand("RX");
                    if (const esp_err_t err = usbSerial.sendMessage(rxMsg); err != ESP_OK && err != ESP_ERR_NO_MEM) {
                        // ESP_ERR_NO_MEM is backpressure, already logged by CdcSerialHandler
                        ESP_LOGW(TAG, "IF: Failed to echo RX; to USB0: %s", esp_err_to_name(err));
                    }
                    radioManager.sendToDisplay(rxMsg);
                }
            }

            // P9: Operating mode
            if (std::string modeStr = ifStr(8); !modeStr.empty()) {
                if (const auto mode = cat::ParserUtils::parseNumber<int>(modeStr)) {
                    radioManager.updateMode(*mode);
                } else {
                    ESP_LOGW(TAG, "IF answer: invalid mode field '%s'", modeStr.c_str());
                }
            }

            // P10: VFO/Memory selection (0=VFO, 1=Memory)
            // No additional action required here; VFO selection is handled earlier.

            // P11: Scan status
            if (std::string scanStr = ifStr(10); !scanStr.empty()) {
                if (const auto scanStatus = cat::ParserUtils::parseNumber<int>(scanStr)) {
                    state.memory.scanStatus.store(*scanStatus);
                } else {
                    ESP_LOGW(TAG, "IF answer: invalid scan status field '%s'", scanStr.c_str());
                }
            }

            // P12: Split status
            if (std::string splitStr = ifStr(11); !splitStr.empty()) {
                bool split = splitStr == "1";
                radioManager.updateSplitEnabled(split);
            }

            // P13: tone function (off / Tone / CTCSS / Cross Tone)
            std::optional<ToneFunction> frameToneFunction;
            if (std::string toneStr = ifStr(12); !toneStr.empty()) {
                const auto p13 = cat::ParserUtils::parseNumber<int>(toneStr);
                frameToneFunction = p13 ? toneFunctionFromIf(*p13) : std::nullopt;
                if (frameToneFunction) {
                    state.tone.function.store(*frameToneFunction);
                    const uint64_t nowUs = esp_timer_get_time();
                    state.commandCache.record("TO", nowUs);
                    state.commandCache.record("CT", nowUs);
                } else {
                    ESP_LOGW(TAG, "IF answer: invalid tone status field '%s'", toneStr.c_str());
                }
            }

            // P14: frequency index of the Tone or CTCSS frequency, chosen by this frame's P13
            if (std::string toneFreqStr = ifStr(13); !toneFreqStr.empty()) {
                const auto index = cat::ParserUtils::parseNumber<int>(toneFreqStr);
                if (index && *index >= 0 && *index <= 42 && frameToneFunction) {
                    switch (ifToneFrequency(*frameToneFunction)) {
                    case IfToneFrequency::Tone:
                        state.tone.toneFrequency.store(static_cast<uint8_t>(*index));
                        break;
                    case IfToneFrequency::Ctcss:
                        state.tone.ctcssFrequency.store(static_cast<uint8_t>(*index));
                        break;
                    case IfToneFrequency::Unspecified:
                        break;
                    }
                } else {
                    ESP_LOGW(TAG, "IF answer: cannot apply tone frequency field '%s'", toneFreqStr.c_str());
                }
            }

            // P15: Reserved/constant - no action needed
        }

        // Update cache timestamp when IF answer is received
        uint64_t currentTime = esp_timer_get_time();
        radioManager.getState().commandCache.record("IF", currentTime);

        // Handle transverter offset before routing using centralized helper
        std::string responseMessage = command.originalMessage;

        if (radioManager.isTransverterOffsetActive()) {
            // Parse frequency from original message and apply offset
            if (responseMessage.length() >= 13) { // "IF" + 11 digit frequency
                std::string freqStr = responseMessage.substr(2, 11);
                uint64_t baseFreq = 0;
                auto res = std::from_chars(freqStr.data(), freqStr.data() + 11, baseFreq);
                if (res.ec == std::errc{}) {
                    const uint64_t displayFreq = radioManager.baseToDisplayFrequency(baseFreq);
                    if (displayFreq != baseFreq) {
                        // Build frequency string directly to avoid stack-heavy std::ostringstream
                        std::string newFreqStr;
                        newFreqStr.reserve(11);
                        appendZeroPadded(newFreqStr, displayFreq, 11);

                        // Replace frequency in original message
                        responseMessage.replace(2, 11, newFreqStr);
                    }
                }
            }
        }

        // Use unified routing for IF answers (with transverter offset applied)
        routeAnswerResponse(command, responseMessage, usbSerial, radioManager);
        return true;
    }

    return false;
}


bool StatusInfoCommandHandler::handleID(const RadioCommand &cmd, ISerialChannel &radioSerial, ISerialChannel &usbSerial,
                                        const RadioManager &rm)
{
    // ID: Radio identification
    ESP_LOGV("StatusInfo", "ID handler: type=%s source=%s", cmd.type == CommandType::Read ? "Read" : "Answer",
             cmd.isLocal() ? "Local" : "Remote");

    const std::string idStr = CONFIG_RADIOCORE_ID_STRING;

    if (isQuery(cmd)) {
        // Return configured identifier immediately
        ESP_LOGV("StatusInfo", "ID query handled locally");
        const std::string response = buildCommand("ID", idStr);
        respondToSource(cmd, response, usbSerial, rm);
        ESP_LOGV("StatusInfo", "ID response sent to origin: %s", response.c_str());
        return true;
    }

    if (cmd.type == CommandType::Answer) {
        const std::string response = buildCommand("ID", idStr);
        routeAnswerResponse(cmd, response, usbSerial, rm);
        return true;
    }
    return false;
}

// =============================================================================
// Helper functions
// =============================================================================

std::string StatusInfoCommandHandler::formatSMeterResponse(int level)
{
    // Clamp to valid range
    level = std::max(MIN_SMETER, std::min(MAX_SMETER, level));

    // Build SM response directly to avoid stack-heavy std::ostringstream
    std::string response;
    response.reserve(8); // "SM" + P1(0) + P2(4 digits) + ";"
    response.append("SM0");
    appendZeroPadded(response, static_cast<uint64_t>(level), 4);
    response.push_back(';');
    return response;
}

std::string StatusInfoCommandHandler::formatIFResponse(const RadioState &state)
{
    std::string response;
    response.reserve(IF_RESPONSE_RESERVE);
    response.append("IF");

    auto selectVfoFrequency = [&state](int vfo) -> uint64_t {
        switch (vfo) {
        case 0:
            return state.vfo.vfoAFrequency.load();
        case 1:
            return state.vfo.vfoBFrequency.load();
        default:
            break;
        }
        if (const uint64_t rxFreq = state.vfo.vfoAFrequency.load(); rxFreq > 0) {
            return rxFreq;
        }
        return state.vfo.vfoBFrequency.load();
    };

    const bool isTx = state.transmitOwnership.isTransmitting();
    const int rxVfo = state.vfo.currentRxVfo.load();
    const int txVfo = state.vfo.currentTxVfo.load();

    int activeVfo = isTx ? txVfo : rxVfo;
    uint64_t activeFrequency = selectVfoFrequency(activeVfo);

    if (activeFrequency == 0) {
        if (const uint64_t vfoAFreq = selectVfoFrequency(0); vfoAFreq > 0) {
            activeFrequency = vfoAFreq;
            activeVfo = 0;
        } else if (const uint64_t vfoBFreq = selectVfoFrequency(1); vfoBFreq > 0) {
            activeFrequency = vfoBFreq;
            activeVfo = 1;
        }
    }

    // Apply transverter offset for display if enabled (controlled by UIXD1/UIXD0)
    // NOTE: This mirrors RadioManager::baseToDisplayFrequency() logic - keep in sync
    const bool offsetEnabledIF = state.arci.transverterOffsetEnabled.load(std::memory_order_relaxed);
    const bool transverterOnIF = state.transverter.load(std::memory_order_relaxed);
    const uint64_t offsetHzIF = state.transverterOffsetHz.load(std::memory_order_relaxed);
    const bool offsetActive = offsetEnabledIF && transverterOnIF && offsetHzIF > 0;
    if (offsetActive) {
        if (state.transverterOffsetPlus.load(std::memory_order_relaxed)) {
            activeFrequency += offsetHzIF;
        } else {
            activeFrequency = (activeFrequency > offsetHzIF) ? (activeFrequency - offsetHzIF) : 0ULL;
        }
    }

    appendZeroPadded(response, activeFrequency, 11);

    response.append("     ");

    int ritOffset = state.vfo.ritXitOffset.load();
    if (ritOffset > 9990) {
        ritOffset = 9990;
    } else if (ritOffset < -9990) {
        ritOffset = -9990;
    }
    if (ritOffset >= 0) {
        response.push_back(' ');
        appendZeroPadded(response, static_cast<uint64_t>(ritOffset), 4);
    } else {
        response.push_back('-');
        appendZeroPadded(response, static_cast<uint64_t>(-ritOffset), 4);
    }

    response.push_back(state.vfo.ritOn.load() ? '1' : '0');
    response.push_back(state.vfo.xitOn.load() ? '1' : '0');

    // P6+P7: memory channel as 3 digits (P6 hundreds 0-9, P7 tens+ones)
    constexpr uint16_t MAX_IF_MEMORY_CHANNEL = 999;
    const uint16_t memChannel = std::min(state.memory.memoryChannel.load(), MAX_IF_MEMORY_CHANNEL);
    appendZeroPadded(response, memChannel, 3);

    response.push_back(isTx ? '1' : '0');

    // P9: mode (MD table 0-9)
    response.push_back(singleDigitField(state.vfo.mode.load(), 9));

    if (activeVfo < 0 || activeVfo > 2) {
        activeVfo = 0;
    }
    response.push_back(static_cast<char>('0' + activeVfo));

    response.push_back('0');

    response.push_back(state.vfo.split.load() ? '1' : '0');

    // P13: tone function 0-3
    const ToneFunction function = state.tone.function.load();
    response.push_back(singleDigitField(ifValue(function), 3));

    // P14: the CTCSS frequency while CTCSS is on, otherwise the Tone frequency
    // (use the transmit Tone index for synthesized Cross Tone replies).
    const int toneIdx = ifToneFrequency(function) == IfToneFrequency::Ctcss ? state.tone.ctcssFrequency.load()
                                                                            : state.tone.toneFrequency.load();
    appendZeroPadded(response, static_cast<uint64_t>(std::min(toneIdx, 42)), 2);

    response.push_back('0');
    response.push_back(';');
    return response;
}

bool StatusInfoCommandHandler::handleBY(const RadioCommand &cmd, ISerialChannel &radioSerial, ISerialChannel &usbSerial,
                                        RadioManager &rm) const
{
    // BY: BUSY status (Sky Command)
    if (isQuery(cmd)) {
        if (cmd.isCatClient()) {
            // Return busy status - typically 0 (not busy) for testing
            const auto response = buildCommand("BY", "00"); // P1=0 (not busy), P2=0 (reserved)
            respondToSource(cmd, response, usbSerial, rm);
        } else {
            const uint64_t timestamp = esp_timer_get_time();
            rm.noteQueryOrigin("BY", cmd.source, timestamp);
            sendQuery(radioSerial, rm, "BY", buildCommand("BY"));
        }
        return true;
    }

    if (cmd.type == CommandType::Answer) {
        if (rm.shouldForwardTo(CatPort::UsbCdc0, cmd.originalMessage)) {
            // Forward the answer from radio to USB
            const int busy = getIntParam(cmd, 0, 0);
            const int reserved = getIntParam(cmd, 1, 0);
            const std::string params = std::to_string(busy) + std::to_string(reserved);
            const auto response = buildCommand("BY", params);
            respondToSource(cmd, response, usbSerial, rm);
        }
        return true;
    }

    return false;
}

bool StatusInfoCommandHandler::handleRI(const RadioCommand &command, ISerialChannel &radioSerial,
                                        ISerialChannel &usbSerial, RadioManager &radioManager) const
{
    // RI: RX frequency and mode (read)
    if (isQuery(command)) {
        // For RI queries, respond from cached state when the source is Usb.
        // Only forward to radio when the query originated from the radio side.
        if (command.source == CommandSource::Remote) {
            sendToRadio(radioSerial, buildCommand("RI"));
        } else {
            // Build RI response from current state - avoid stack-heavy std::ostringstream
            const auto &state = radioManager.getState();
            std::string response;
            response.reserve(17); // "RI" + 11 freq + mode + datamode + "00" + ";"
            response.append("RI");

            // P1: RX frequency (11 digits in Hz)
            const uint64_t rxFreq =
                state.vfo.split.load() ? state.vfo.vfoBFrequency.load() : state.vfo.vfoAFrequency.load();
            appendZeroPadded(response, rxFreq, 11);

            // P2: RX mode (1=LSB, 2=USB, 3=CW, etc.)
            response += static_cast<char>('0' + static_cast<int>(state.vfo.mode.load()));

            // P3: Data mode (0=OFF, 1=ON)
            response += static_cast<char>('0' + (state.vfo.dataMode.load() ? 1 : 0));

            // P4: Data sub mode (00-03) - use 00 as default since dataSubMode not implemented
            response.append("00;");

            respondToSource(command, response, usbSerial, radioManager);
        }
        return true;
    }

    if (command.type == CommandType::Answer) {
        // Forward the answer via unified policy
        const std::string paramStr = getStringParam(command, 0, "");
        const std::string response = buildCommand("RI", paramStr);
        routeAnswerResponse(command, response, usbSerial, radioManager);

        // Update state from RI answer
        if (!command.paramsEmpty()) {
            if (const std::string paramStr = getStringParam(command, 0, ""); paramStr.length() >= 11) {
                if (const auto frequency =
                        cat::ParserUtils::parseNumber<uint64_t>(std::string_view(paramStr).substr(0, 11));
                    frequency && *frequency > 0) {
                    // Update RX frequency (which VFO depends on split state)
                    if (const auto &state = radioManager.getState(); state.vfo.split.load()) {
                        radioManager.updateVfoBFrequency(*frequency);
                    } else {
                        radioManager.updateVfoAFrequency(*frequency);
                    }
                } else if (!frequency) {
                    ESP_LOGW(TAG, "RI answer: invalid frequency field '%s'", paramStr.substr(0, 11).c_str());
                }

                if (paramStr.length() >= 12) {
                    if (const auto mode =
                            cat::ParserUtils::parseNumber<int>(std::string_view(paramStr).substr(11, 1))) {
                        radioManager.updateMode(*mode);
                    } else {
                        ESP_LOGW(TAG, "RI answer: invalid mode field '%s'", paramStr.substr(11, 1).c_str());
                    }
                }
            }
        }
        return true;
    }

    return false;
}

} // namespace radio
