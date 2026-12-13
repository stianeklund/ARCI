#include "CatParser.h"
#include "CatReadForms.h"
#include "esp_log.h"
#include <algorithm>

namespace radio {
    CatParser::CatParser() {
        ESP_LOGD(CatParser::CatParser::TAG, "CatParser initialized");
    }

    void CatParser::parseMessage(const std::string_view message, CommandSource source, CommandCallback callback) {
        if (message.empty()) {
            ESP_LOGW(CatParser::TAG, "parseMessage called with empty message");
            return;
        }

        stats_.totalMessagesParsed++;
        if (RadioCommand::isLocalSource(source)) {
            stats_.localCommandsParsed++;
        } else {
            stats_.remoteCommandsParsed++;
        }

        ESP_LOGV(CatParser::TAG, "Parsing %s message: '%.*s' (length=%zu)",
                 (source == CommandSource::UsbCdc0 ? "Usb0" :
                  source == CommandSource::UsbCdc1 ? "Usb1" :
                  source == CommandSource::Tcp0 ? "Tcp0" :
                  source == CommandSource::Tcp1 ? "Tcp1" :
                  source == CommandSource::Display ? "Display" :
                  source == CommandSource::Panel ? "Panel" :
                  source == CommandSource::Macro ? "Macro" : "Remote"),
                 static_cast<int>(message.length()), message.data(), message.length());

        // Split message into individual CAT frames
        // ReSharper disable once CppDFAUnusedValue
        size_t frameCount = cat::ParserUtils::splitCATMessage(
            message, [this, source, &callback](const std::string_view frame) {
                if (const auto command = parseFrame(frame, source)
                    ; command.has_value()) {
                    callback(command.value());
                }
            });

        ESP_LOGV(CatParser::TAG, "Parsed %zu frames from message", frameCount);
    }

    std::optional<RadioCommand> CatParser::parseFrame(std::string_view frame, const CommandSource source) {
        // Sanitize frame by removing radio firmware quirks (e.g., "?;FA;" or "FA?;")
        // This is now handled at the protocol layer, not the transport layer
        frame = cat::ParserUtils::sanitizeFrame(frame);

        // Handle special cases first
        if (frame.empty()) {
            return std::nullopt;
        }

        // Handle wakeup/terminator
        if (frame == ";") {
            RadioCommand command("", CommandType::Set, source, std::string(frame));
            command.command = ";";
            return command;
        }

        // Handle error responses (?;, E;, O;) — route to CommandDispatcher
        // which decides per-interface forwarding based on pending query context.
        if (isErrorResponse(frame)) {
            RadioCommand command(std::string(frame.substr(0, frame.length() - 1)), CommandType::Answer, source,
                                 std::string(frame));
            return command;
        }

        // Validate basic CAT format
        if (!cat::ParserUtils::isValidCAT(frame)) {
            reportError("Invalid CAT format: " + std::string(frame));
            stats_.parseErrors++;
            return std::nullopt;
        }

        // Extract command prefix
        std::string_view prefix = cat::ParserUtils::getPrefix(frame);
        if (prefix.empty()) {
            reportError("Missing command prefix: " + std::string(frame));
            stats_.parseErrors++;
            return std::nullopt;
        }

        // UI meta commands use 4-character prefixes (e.g., UIPC, UIXD)
        // Extend prefix if this is a UI command with at least 4 chars before semicolon
        if (prefix == "UI" && frame.length() >= 5) {
            prefix = frame.substr(0, 4);
        }

        // Extract the parameter substring exactly once and thread it through the
        // helpers below (they previously re-extracted prefix/params 2-3x per frame).
        // isValidCAT() above guarantees the frame ends with ';', so getParameters()
        // always takes its substr branch and the UI form matches the legacy paths.
        std::string_view params;
        if (prefix.length() == 4 && prefix.starts_with("UI")) {
            params = frame.substr(4, frame.length() - 5);  // after 4-char UI prefix, before ';'
        } else {
            params = cat::ParserUtils::getParameters(frame);
        }

        // Determine command type based on content and source
        const CommandType type = determineCommandType(prefix, params, source);

        // Create RadioCommand with original message
        RadioCommand command(std::string(prefix), type, source, std::string(frame));

        if (type == CommandType::Read) {
            // A parameterised read keeps its selector block intact as one string
            // param (e.g. "0" for SQ0;, "005" for AS005;, "0 05" for MR0 05;).
            if (!params.empty()) {
                command.addParam(params);
            }
        } else {
            parseParameters(command, params, prefix);
        }

        // Update statistics
        switch (type) {
            case CommandType::Set:
                stats_.setCommands++;
                break;
            case CommandType::Read:
                stats_.readCommands++;
                break;
            case CommandType::Answer:
                stats_.answerCommands++;
                break;
            default:
                break;
        }

        ESP_LOGV(CatParser::TAG, "Parsed command: %s", command.describe().c_str());
        return command;
    }

    /**
     * @brief Checks whether command prefix should be treated as SET even without parameters
     * @ref ts590sg_cat_commands_v3.json
     *
     * Two categories:
     * 1. Pure set-only commands (no read/answer in spec): BD, BU, CH, DN, EM, MK, MW, QD, QI, RC, SR, SV, UP, VV
     * 2. Action commands where no-params still triggers action: RX (receive), TX (transmit)
     *
     * Note: VS1/VS2 are set-only but 3-char prefixes not handled here
     */
    CommandType CatParser::setOnlyCommandPrefixes(const std::string_view prefix) {
        // Pure set-only commands per JSON spec
        if (prefix == "BD" || prefix == "BU" || prefix == "CH" || prefix == "DN" ||
            prefix == "EM" || prefix == "MK" || prefix == "MW" || prefix == "QD" ||
            prefix == "QI" || prefix == "RC" || prefix == "SR" || prefix == "SV" ||
            prefix == "UP" || prefix == "VV") {
            return CommandType::Set;
        }
        // Action commands - sending without params triggers the action
        if (prefix == "RX" || prefix == "TX") {
            return CommandType::Set;
        }
        return CommandType::Unknown;
    }

    CommandType CatParser::determineCommandType(const std::string_view prefix, const std::string_view params,
                                                const CommandSource source) {
        // prefix/params are pre-extracted by parseFrame (incl. the UI 4-char prefix
        // adjustment), so no re-extraction is done here.

        // Query format: command with no parameters (e.g., "FA;", "UIDE;")
        // Exception: some commands are action commands that should be Set even without params
        if (params.empty()) {
            // For LOCAL sources: Action commands that only support SET operations 
            if (RadioCommand::isLocalSource(source)) {
                if (setOnlyCommandPrefixes(prefix) == CommandType::Set) {
                    return CommandType::Set;
                }
                // Empty parameters from local sources are READ/query commands
                return CommandType::Read;
            }
            
            // For REMOTE sources: Empty parameters are typically ANSWER responses
            // (Radio sending status updates like "RX;", "TX0;", "FA14070000;" etc.)
            // EXCEPTION: PS; from RRC-1258 is a QUERY, not an answer!
            if (prefix == "PS") {
                return CommandType::Read;
            }
            return CommandType::Answer;
        }

        // Spec read forms that carry a selector (SQ0;, EQ00;, MR0 05;, EX0060000;, ...).
        // From the radio only the selector reads that were already reads (AG0;, CD0;,
        // SM0;, EX...0000;) stay Read; every other Remote frame remains an Answer.
        if (cat::isParameterizedRead(prefix, params, source == CommandSource::Remote)) {
            return CommandType::Read;
        }

        // Any other frame with parameters is a SET from a local source and an ANSWER
        // from the radio.
        if (RadioCommand::isLocalSource(source)) {
            return CommandType::Set;
        }
        return CommandType::Answer;
    }

    void CatParser::parseParameters(RadioCommand& command, const std::string_view params,
                                     const std::string_view commandPrefix) {
        // params is pre-extracted by parseFrame (incl. the UI 4-char-prefix handling).
        const std::string_view paramStr = params;

        if (paramStr.empty()) {
            return;
        }

        // Every parameter is stored as the raw wire text so fixed-width digit fields
        // keep their width ("010" stays "010"). Handlers that need a number use
        // getIntParam(), which parses the string. Prefixes listed here split the block
        // into the spec's fields; all others keep it as a single string param.
        if (commandPrefix == "SM" || commandPrefix == "RM") {
            // SM/RM answers have fixed-width P1(1) + P2(4) fields. Preserve
            // P2 as a string so its four-digit wire width is not lost.
            command.addParam(paramStr.substr(0, 1));
            if (paramStr.length() > 1) {
                command.addParam(paramStr.substr(1, 4));
            }
        } else if (commandPrefix == "CD") {
            // CD: Compact subcommand format CDx<value> - split selector and value
            command.addParam(paramStr.substr(0, 1)); // Selector ('0','1','2')
            if (paramStr.length() > 1) {
                command.addParam(paramStr.substr(1));
            }
        } else if (commandPrefix == "LM") {
            // LM: VGS-1 recorder - LMP1P2; (P1=mode, P2=channel)
            if (paramStr.length() >= 2) {
                command.addParam(paramStr.substr(0, 1));
                command.addParam(paramStr.substr(1, 1));
            } else if (paramStr.length() == 1) {
                command.addParam(paramStr);
            }
        } else if (commandPrefix == "PA" || commandPrefix == "NT") {
            // PA: Pre-amplifier - SET=PAP1; ANSWER=PAP1P2; (P1=on/off, P2=always 0)
            // NT: Notch Filter - SET=NTP1P2; ANSWER=NTP1P2; (P1=mode, P2=bandwidth)
            // Both have width-1 P1 and P2, total 2 chars in answer
            if (paramStr.length() >= 2) {
                command.addParam(paramStr.substr(0, 1)); // P1
                command.addParam(paramStr.substr(1, 1)); // P2
            } else if (paramStr.length() == 1) {
                command.addParam(paramStr); // SET format with single param
            }
        } else if (commandPrefix == "RA") {
            // RA: RF Attenuator - SET=RAP1P1; ANSWER=RAP1P1P2P2; (P1=2 chars, P2=2 chars)
            if (paramStr.length() >= 4) {
                command.addParam(paramStr.substr(0, 2)); // P1 (width 2)
                command.addParam(paramStr.substr(2, 2)); // P2 (width 2)
            } else if (paramStr.length() >= 2) {
                command.addParam(paramStr); // SET format
            }
        } else if (commandPrefix == "IS") {
            // IS: ISP1P2P2P2P2; P1 is a literal space, P2 the 4-digit shift.
            // Store P2 alone so getIntParam() can parse it.
            command.addParam(paramStr.front() == ' ' ? paramStr.substr(1) : paramStr);
        } else if (commandPrefix == "AS") {
            // AS: Auto Mode channel - SET(16 chars) or READ(3 chars) format
            if (paramStr.length() >= 16) {
                command.addParam(paramStr.substr(0, 1));   // P1: const
                command.addParam(paramStr.substr(1, 2));   // P2: channel
                command.addParam(paramStr.substr(3, 11));  // P3: frequency
                command.addParam(paramStr.substr(14, 1));  // P4: mode
                command.addParam(paramStr.substr(15, 1));  // P5: data (uses overflow + params)
            } else if (paramStr.length() >= 3) {
                command.addParam(paramStr.substr(0, 1));
                command.addParam(paramStr.substr(1, 2));
            } else {
                command.addParam(paramStr);
            }
        } else if (commandPrefix == "PL") {
            // PL: Speech Processor levels - PLP1P1P1P2P2P2;
            if (paramStr.length() >= 6) {
                command.addParam(paramStr.substr(0, 3));
                command.addParam(paramStr.substr(3, 3));
            } else {
                command.addParam(paramStr);
            }
        } else if (commandPrefix == "IF") {
            // IF is parsed on demand from the raw frame in
            // StatusInfoCommandHandler::handleIF (fixed-width 15-field layout).
            // Materialising those 15 fields as generic params here spilled 11 of
            // them into RadioCommand's heap overflow vector on every IF frame, so
            // we intentionally store nothing for IF and leave the fields to the
            // zero-allocation, on-demand parse in the handler.
        } else {
            command.addParam(paramStr);
        }
    }

    bool CatParser::isErrorResponse(const std::string_view frame) {
        return frame == "?;" || frame == "E;" || frame == "O;";
    }

    void CatParser::reportError(const std::string_view error) const {
        ESP_LOGW(CatParser::TAG, "%s", error.data());
        if (errorCallback_) {
            errorCallback_(error);
        }
    }
} // namespace radio
