#pragma once

#include "ICommandHandler.h"
#include "ISerialChannel.h"
#include "ParserUtils.h"
#include <algorithm>
#include <string>
#include <string_view>
#include <initializer_list>
#include <vector>
#include <functional>
#include "esp_timer.h"

namespace radio {

// Forward declarations
class RadioManager;
struct RadioState;

/**
 * @brief Base implementation for command handlers
 * 
 * Provides common functionality used by most command handlers including
 * command prefix matching, parameter parsing, and radio/USB communication.
 */
class BaseCommandHandler : public ICommandHandler {
public:
    /**
     * @brief Constructor
     * @param supportedCommands List of command prefixes this handler supports (e.g., {"FA", "FB"})
     * @param description Human-readable description of what this handler does
     */
    BaseCommandHandler(std::initializer_list<std::string_view> supportedCommands, std::string_view description);

    virtual ~BaseCommandHandler() = default;

    // ICommandHandler interface
    bool canHandle(const RadioCommand &command) const override;
    std::string_view getDescription() const override { return description_; }
    std::vector<std::string_view> getPrefixes() const override;

protected:
    /**
     * @brief Check if command should be sent to radio
     * Uses the new CommandSource information to make the decision
     * @param command The command to check
     * @return true if should be sent to radio
     */
    static bool shouldSendToRadio(const RadioCommand &command) { return command.shouldSendToRadio(); }


    /**
     * @brief Send a command string to the radio
     * @param radioSerial Radio serial interface
     * @param commandStr The command string to send (including semicolon)
     * @return ESP_OK on success, ESP_ERR_INVALID_ARG for an empty command, or
     *         the underlying channel's error (e.g. ESP_ERR_NO_MEM if the paced
     *         radio TX queue was full). Existing callers use this in void
     *         context and are unaffected.
     */
    static esp_err_t sendToRadio(ISerialChannel &radioSerial, std::string_view commandStr);

    /**
     * @brief Send a query frame to the radio and log it in RadioState::queryTracker
     *
     * Every query sent to the radio is logged, whatever its source: the log answers
     * "was this already asked of the radio", which the refresh debounce reads. Which
     * client asked is tracked separately (noteQueryOrigin and the per-port trackers).
     * @param key Command prefix the log is keyed on (e.g. "FA", "VS3")
     * @param frame The full query frame (including semicolon)
     */
    static esp_err_t sendQuery(ISerialChannel &radioSerial, const RadioManager &radioManager, std::string_view key,
                               std::string_view frame);

    /**
     * @brief Validate a Set against the CAT spec and send the frame rebuilt from its
     * parsed fields (never the client's bytes as typed).
     * @return false when the spec rejects the frame: nothing is sent and the
     *         dispatcher replies "?;" to the local source.
     */
    static bool forwardSpecSet(const RadioCommand &command, ISerialChannel &radioSerial);

    /**
     * @brief True when the frame is one of the command's spec read forms.
     *
     * For reads that are forwarded to the radio as typed (MR, EQ, SS, SU, AS): a
     * frame the spec does not list as a read, such as a bare "MR;" for a command
     * whose read needs a selector, is rejected here instead of drawing "?;" from
     * the radio. Logs the rejection.
     */
    static bool isSpecRead(const RadioCommand &command);

    /**
     * @brief Send a response to USB/host
     * @param usbSerial USB serial interface
     * @param responseStr The response string to send (including semicolon)
     */
    static void sendToUSB(ISerialChannel &usbSerial, std::string_view responseStr);

    /**
     * @brief Send response to originating interface based on command source
     * Routes response back to the interface that sent the original command
     * @param command Original command to determine source interface
     * @param response Response string to send (including semicolon)
     * @param usbSerial USB serial interface
     * @param radioManager Radio manager for display interface access
     */
    static void respondToSource(const RadioCommand &command, std::string_view response, ISerialChannel &usbSerial,
                                const RadioManager &radioManager);

    /**
     * @brief Unified response routing for Answer commands using ForwardingPolicy
     * Handles all forwarding logic for radio responses in one place
     * @param command Original command (should be Answer type from Remote source)
     * @param response Response string to send (including semicolon)
     * @param usbSerial USB serial interface
     * @param radioManager Radio manager for state and display access
     */
    static void routeAnswerResponse(const RadioCommand &command, std::string_view response, ISerialChannel &usbSerial,
                                    const RadioManager &radioManager);

    /**
     * @brief Build a CAT command string from prefix and parameters
     * @param prefix Command prefix (e.g., "FA")
     * @param params Command parameters (will be concatenated)
     * @return Complete command string with semicolon
     */
    static std::string buildCommand(std::string_view prefix, std::string_view params = "");

    /**
     * @brief Parse an integer parameter from the command
     * @param command The RadioCommand containing parameters
     * @param index Parameter index (0-based)
     * @param defaultValue Value to return if parameter missing or invalid
     * @return Parsed integer value
     */
    int getIntParam(const RadioCommand &command, size_t index, int defaultValue = -1) const;

    /**
     * @brief Parse a string parameter from the command
     * @param command The RadioCommand containing parameters
     * @param index Parameter index (0-based)
     * @param defaultValue Value to return if parameter missing
     * @return String parameter value
     */
    static std::string getStringParam(const RadioCommand &command, size_t index, std::string_view defaultValue = "");

    /**
     * @brief Check if command is a query (Read type)
     */
    static bool isQuery(const RadioCommand &command) { return command.type == CommandType::Read; }

    /**
     * @brief Check if command is a set operation (Set type)
     */
    static bool isSet(const RadioCommand &command) { return command.type == CommandType::Set; }

    /**
     * @brief Parse an on/off (0/1) parameter from the command
     * @param command The RadioCommand containing parameters
     * @return 0 for off, 1 for on, -1 for invalid/missing
     */
    int parseOnOffValue(const RadioCommand &command) const { return getIntParam(command, 0, -1); }

    /**
     * @brief Route SET command responses to AI-enabled interfaces
     * Mimics radio Answer behavior for local SET commands to maintain UI sync.
     * Call this after processing a SET command to notify other interfaces.
     * @param originCommand Original command (to avoid echoing back to origin)
     * @param response Response string to route (including semicolon)
     * @param usbSerial USB serial interface
     * @param radioManager Radio manager for state and display access
     */
    static void routeSetCommandToAIInterfaces(const RadioCommand &originCommand, std::string_view response,
                                              ISerialChannel &usbSerial, const RadioManager &radioManager);

    /**
     * @brief Append @p value as a zero-padded field of @p width digits
     *
     * Fixed-width CAT fields must never carry a sign or extra digits, so the value
     * is clamped to [0, 10^width - 1] first (e.g. -1 -> "000", 1234 -> "999").
     */
    static void appendClampedDigits(std::string &out, const int value, const size_t width)
    {
        int maxValue = 1;
        for (size_t i = 0; i < width; ++i) {
            maxValue *= 10;
        }
        int remaining = std::clamp(value, 0, maxValue - 1);
        const size_t start = out.size();
        out.append(width, '0');
        for (size_t i = width; i > 0 && remaining > 0; --i) {
            out[start + i - 1] = static_cast<char>('0' + remaining % 10);
            remaining /= 10;
        }
    }

    /**
     * @brief Format a CAT response with prefix and 2-digit zero-padded value
     * @param prefix Command prefix (e.g., "TN", "CN")
     * @param value Integer value to format (clamped to 0-99)
     * @return Formatted response string with semicolon
     */
    static std::string formatResponse2D(std::string_view prefix, int value)
    {
        std::string result;
        result.reserve(prefix.size() + 3); // 2 digits + semicolon
        result.append(prefix);
        appendClampedDigits(result, value, 2);
        result.push_back(';');
        return result;
    }

    /**
     * @brief Format a CAT response with prefix and 3-digit zero-padded value
     * @param prefix Command prefix (e.g., "AG", "RG")
     * @param value Integer value to format (clamped to 0-999)
     * @return Formatted response string with semicolon
     */
    static std::string formatResponse3D(const std::string_view prefix, const int value)
    {
        std::string result;
        result.reserve(prefix.size() + 4); // 3 digits + semicolon
        result.append(prefix);
        appendClampedDigits(result, value, 3);
        result.push_back(';');
        return result;
    }

    /**
     * @brief Format a CAT response with prefix, subcode, and 3-digit value (e.g., AG0255;)
     * @param prefix Command prefix
     * @param subcode Single digit subcode (clamped to 0-9)
     * @param value Integer value to format (clamped to 0-999)
     * @return Formatted response string with semicolon
     */
    static std::string formatResponseSub3D(const std::string_view prefix, const int subcode, const int value)
    {
        std::string result;
        result.reserve(prefix.size() + 5); // 1 subcode + 3 digits + semicolon
        result.append(prefix);
        appendClampedDigits(result, subcode, 1);
        appendClampedDigits(result, value, 3);
        result.push_back(';');
        return result;
    }

    /**
     * @brief Format a CAT response with prefix and signed 4-digit zero-padded value
     * @param prefix Command prefix
     * @param value Signed integer value (magnitude clamped to 9999)
     * @return Formatted response string with sign and semicolon
     */
    static std::string formatResponseSigned4D(const std::string_view prefix, const int value)
    {
        std::string result;
        result.reserve(prefix.size() + 6); // sign + 4 digits + semicolon
        result.append(prefix);
        result.push_back(value >= 0 ? '+' : '-');
        appendClampedDigits(result, value >= 0 ? value : -std::max(value, -9999), 4);
        result.push_back(';');
        return result;
    }

    /**
     * @brief Format a CAT response with prefix and two 3-digit zero-padded values
     * @param prefix Command prefix
     * @param value1 First integer value (clamped to 0-999)
     * @param value2 Second integer value (clamped to 0-999)
     * @return Formatted response string with semicolon
     */
    static std::string formatResponseDual3D(const std::string_view prefix, const int value1, const int value2)
    {
        std::string result;
        result.reserve(prefix.size() + 7); // 3 + 3 digits + semicolon
        result.append(prefix);
        appendClampedDigits(result, value1, 3);
        appendClampedDigits(result, value2, 3);
        result.push_back(';');
        return result;
    }

    /**
     * @brief Format a CAT response with prefix and 4-digit zero-padded value
     * @param prefix Command prefix
     * @param value Integer value to format (clamped to 0-9999)
     * @return Formatted response string with semicolon
     */
    static std::string formatResponse4D(const std::string_view prefix, const int value)
    {
        std::string result;
        result.reserve(prefix.size() + 5); // 4 digits + semicolon
        result.append(prefix);
        appendClampedDigits(result, value, 4);
        result.push_back(';');
        return result;
    }

    /**
     * @brief Check if cached data for a command is fresh (within TTL)
     * @param radioManager Reference to radio manager for state access
     * @param command CAT command prefix (e.g., "FA", "FB", "MD")  
     * @param ttlUs TTL in microseconds (default: 3 seconds)
     * @return true if cache is fresh (within TTL)
     */
    static bool isCacheFresh(const RadioManager &radioManager, std::string_view command, uint64_t ttlUs = 3000000);

    /**
     * @brief Standardized local READ handling (Option A):
     *        - If cache is fresh: reply immediately using provided builder
     *        - If cache is stale/missing: record query and send READ to radio; no immediate reply
     *        For non-local sources, forwards the READ to radio when appropriate.
     * @param command Incoming READ command
     * @param radioSerial Radio serial interface
     * @param usbSerial USB serial interface
     * @param radioManager Radio manager reference
     * @param key Cache key/prefix (e.g., "IF", "RM")
     * @param ttlUs TTL in microseconds to consider cache fresh
     * @param buildResponse Functor that builds a response string from current RadioState
     * @param readParam Optional parameter for the READ command (e.g., "0" for SM0;)
     * @return true when handled (always returns true)
     */
    static bool handleLocalQueryStandard(const RadioCommand &command, ISerialChannel &radioSerial,
                                         ISerialChannel &usbSerial, RadioManager &radioManager, std::string_view key,
                                         uint64_t ttlUs,
                                         const std::function<std::string(const RadioState &)> &buildResponse,
                                         std::string_view readParam = {});

public:
    // TTL constants for different command categories (in microseconds)
    // Internal polling has been removed; these are retained only to guide
    // cache freshness decisions for local USB responses.
    static constexpr uint64_t TTL_STATIC_CONFIG = 30000000; // 30s - Menu/config commands (EX, MF, AN)
    static constexpr uint64_t TTL_STATUS = 5000000;         // 5s - Status commands (RM, TO, TP, TS, MG, ML)
    static constexpr uint64_t TTL_DYNAMIC = 2000000;        // 2s - Dynamic operational (SD, MK)
    static constexpr uint64_t TTL_MID_FREQ = 950000;        // 0.95s - Mid-frequency polling (MD)
    static constexpr uint64_t TTL_REALTIME = 500000;        // 0.5s - Real-time data (SM meters)
    static constexpr uint64_t TTL_HIGH_FREQ = 450000;       // 0.45s - High-frequency polling (IF)
    static constexpr uint64_t TTL_BURST = 20000;            // 0.02s - kept for compatibility

    // When the radio is in AI2/AI4 it auto-reports state changes, which refresh the
    // cache the instant they arrive. Client-triggered TTL refresh polling is then
    // redundant for auto-reported state, so in AI mode the effective freshness window
    // is widened to this safety-net TTL: cached state is served without re-polling the
    // radio, while worst-case staleness stays bounded. Does NOT apply to TTL_REALTIME
    // meters (e.g. SM), which are handled according to the physical radio's AI mode.
    static constexpr uint64_t AI_BROADCAST_SAFETY_TTL = 30000000; // 30s

private:
    static constexpr size_t MAX_COMMANDS = 32; // Maximum commands per handler (ensure no truncation)
    std::string_view supportedCommands_[MAX_COMMANDS];
    size_t numCommands_;
    std::string description_;

    static constexpr const char *TAG = "BaseCommandHandler";
};

} // namespace radio
