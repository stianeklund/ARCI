#include "BaseCommandHandler.h"
#include "CatSetFrame.h"
#include "DisplayLatencyProfiler.h"
#include "DropLogThrottle.h"
#include "RadioManager.h"
#include "ForwardingPolicy.h"
#include "esp_log.h"
#include <algorithm>
#include <array>
#include <charconv>
#include <string>
#include <vector>
#include "ISerialChannel.h"

namespace radio {
BaseCommandHandler::BaseCommandHandler(const std::initializer_list<std::string_view> supportedCommands,
                                       const std::string_view description)
    : numCommands_(std::min(supportedCommands.size(), static_cast<size_t>(MAX_COMMANDS))), description_(description)
{
    // Copy string_views to our array - bounds already checked
    std::copy_n(supportedCommands.begin(), numCommands_, std::begin(supportedCommands_));

    ESP_LOGD(BaseCommandHandler::TAG, "Created handler: %.*s with %zu commands", static_cast<int>(description_.size()),
             description_.data(), numCommands_);
}

bool BaseCommandHandler::canHandle(const RadioCommand &command) const
{
    ESP_LOGV(TAG, "canHandle checking for %.*s in %.*s", static_cast<int>(command.command.size()),
             command.command.data(), static_cast<int>(description_.size()), description_.data());

    // ReSharper disable twice CppTooWideScopeInitStatement
    const auto *end = supportedCommands_ + numCommands_;
    const auto *found = std::find(supportedCommands_, end, command.command);

    if (found != end) {
        ESP_LOGV(TAG, "canHandle: FOUND %.*s in %.*s", static_cast<int>(command.command.size()), command.command.data(),
                 static_cast<int>(description_.size()), description_.data());
        return true;
    }
    return false;
}

std::vector<std::string_view> BaseCommandHandler::getPrefixes() const
{
    std::vector<std::string_view> prefixes;
    prefixes.reserve(numCommands_);
    for (size_t i = 0; i < numCommands_; ++i) {
        prefixes.push_back(supportedCommands_[i]);
    }
    return prefixes;
}

esp_err_t BaseCommandHandler::sendQuery(ISerialChannel &radioSerial, const RadioManager &radioManager,
                                        const std::string_view key, const std::string_view frame)
{
    radioManager.getState().queryTracker.recordQuery(key, esp_timer_get_time());
    return sendToRadio(radioSerial, frame);
}

esp_err_t BaseCommandHandler::sendToRadio(ISerialChannel &radioSerial, const std::string_view commandStr)
{
    if (commandStr.empty()) [[unlikely]] {
        ESP_LOGW(BaseCommandHandler::TAG, "Attempted to send empty command to radio");
        return ESP_ERR_INVALID_ARG;
    }
    ESP_LOGD(BaseCommandHandler::TAG, "Sending to radio: %.*s", static_cast<int>(commandStr.size()), commandStr.data());
    const esp_err_t result = radioSerial.sendMessage(commandStr);
    if (result != ESP_OK) {
        // A full radio-TX queue drops frames in bursts: log one line per second that
        // carries the number of drops it stands for (DisplayLatencyProfiler keeps
        // counting every drop separately). Debug level: RadioManager::recordRadioTxDrop
        // owns the user-visible warning; the throttle still bounds this line when D is on.
        static DropLogThrottle dropLog;
        if (const uint32_t drops = dropLog.recordDrop(esp_timer_get_time()); drops > 0) {
            ESP_LOGD(BaseCommandHandler::TAG,
                     "Dropped radio frame (%.*s): %s (%lu dropped since last report, %lu radio send failures total)",
                     static_cast<int>(commandStr.size()), commandStr.data(), esp_err_to_name(result),
                     static_cast<unsigned long>(drops), static_cast<unsigned long>(radioSerial.getSendFailureCount()));
        }
    }
    return result;
}

bool BaseCommandHandler::forwardSpecSet(const RadioCommand &command, ISerialChannel &radioSerial)
{
    const auto fields = cat::spec::parseSet(command.originalMessage);
    const auto frame = fields ? cat::spec::formatSet(*fields) : std::nullopt;
    if (!frame) {
        ESP_LOGW(BaseCommandHandler::TAG, "%s set rejected by spec: %s", command.command.c_str(),
                 command.originalMessage.c_str());
        return false;
    }
    if (command.shouldSendToRadio()) {
        sendToRadio(radioSerial, frame->view());
    }
    return true;
}

bool BaseCommandHandler::isSpecRead(const RadioCommand &command)
{
    if (cat::spec::validate(command.originalMessage, cat::spec::FrameKind::Read)) {
        return true;
    }
    ESP_LOGW(BaseCommandHandler::TAG, "%s read rejected by spec: %s", command.command.c_str(),
             command.originalMessage.c_str());
    return false;
}

void BaseCommandHandler::sendToUSB(ISerialChannel &usbSerial, const std::string_view responseStr)
{
    if (responseStr.empty()) [[unlikely]] {
        ESP_LOGW(BaseCommandHandler::TAG, "Attempted to send empty response to USB");
        return;
    }
    ESP_LOGV(BaseCommandHandler::TAG, "Sending to USB: %.*s", static_cast<int>(responseStr.size()), responseStr.data());

    const esp_err_t result = usbSerial.sendMessage(responseStr);

    if (result != ESP_OK) {
        // Rate-limit backpressure errors to avoid log spam during USB buffer congestion
        static uint32_t backpressureErrorCount = 0;
        static uint64_t lastBackpressureLogUs = 0;
        constexpr uint64_t BACKPRESSURE_LOG_INTERVAL_US = 5000000; // Log once per 5 seconds max

        if (result == ESP_ERR_NO_MEM) {
            // Backpressure - CDC buffer full. Rate-limit logging.
            backpressureErrorCount++;
            const uint64_t nowUs = esp_timer_get_time();
            if (nowUs - lastBackpressureLogUs > BACKPRESSURE_LOG_INTERVAL_US) {
                ESP_LOGW(BaseCommandHandler::TAG,
                         "USB backpressure: dropped %lu responses in last %.1f seconds (buffer full)",
                         backpressureErrorCount, (nowUs - lastBackpressureLogUs) / 1000000.0);
                backpressureErrorCount = 0;
                lastBackpressureLogUs = nowUs;
            }
        } else {
            // Other errors are unexpected and should always be logged
            ESP_LOGE(BaseCommandHandler::TAG, "Failed to send to USB: %s", esp_err_to_name(result));
        }
    }
}

void BaseCommandHandler::respondToSource(const RadioCommand &command, const std::string_view response,
                                         ISerialChannel &usbSerial, const RadioManager &radioManager)
{
    if (response.empty()) [[unlikely]] {
        ESP_LOGW(BaseCommandHandler::TAG, "Attempted to send empty response to source");
        return;
    }

    switch (command.source) {
    case CommandSource::UsbCdc0:
    case CommandSource::UsbCdc1:
        // Usb commands come from USB interface
        ESP_LOGD(BaseCommandHandler::TAG, "Responding to USB: %.*s", static_cast<int>(response.size()),
                 response.data());
        sendToUSB(usbSerial, response);
        break;

    case CommandSource::Tcp0:
        // TCP port 0 commands go back to TCP0
        ESP_LOGD(BaseCommandHandler::TAG, "Responding to TCP0: %.*s", static_cast<int>(response.size()),
                 response.data());
        radioManager.sendToSource(CommandSource::Tcp0, response);
        break;

    case CommandSource::Tcp1:
        // TCP port 1 commands go back to TCP1
        ESP_LOGD(BaseCommandHandler::TAG, "Responding to TCP1: %.*s", static_cast<int>(response.size()),
                 response.data());
        radioManager.sendToSource(CommandSource::Tcp1, response);
        break;

    case CommandSource::Display:
        // Display commands go back to display
        ESP_LOGD(BaseCommandHandler::TAG, "Responding to Display: %.*s", static_cast<int>(response.size()),
                 response.data());
        radioManager.sendToDisplay(response);
        break;

    case CommandSource::Panel:
        // Panel-origin commands: forward to USB to keep host CAT apps in sync
        ESP_LOGD(BaseCommandHandler::TAG, "Responding to USB (Panel-origin): %.*s", static_cast<int>(response.size()),
                 response.data());
        sendToUSB(usbSerial, response);
        break;

    case CommandSource::Macro:
        // Macro commands: no direct response forwarding
        // Macro-initiated responses update internal state only
        // AI policy will forward to USB when AI mode is 2/4
        ESP_LOGV(BaseCommandHandler::TAG, "Macro query response (internal-only): %.*s",
                 static_cast<int>(response.size()), response.data());
        break;

    case CommandSource::Remote:
        // For Remote/Radio responses, the handler has already made the policy decision
        // to call respondToSource, so we trust that decision and send directly
        // This avoids double policy checks that can fail due to rate limiting
        ESP_LOGD(BaseCommandHandler::TAG, "Sending Remote->USB: %.*s", static_cast<int>(response.size()),
                 response.data());
        sendToUSB(usbSerial, response);
        break;
    }

    // Query served directly (e.g. from cache) — invalidate the local query tracker
    // entry so the forwarding policy won't route subsequent radio answers (unsolicited
    // updates, encoder changes) to this AI0 interface as spurious extra responses.
    if (const auto port = toCatPort(command.source);
        response.size() >= 2 && port && RadioCommand::isCatClientSource(command.source)) {
        radioManager.getState().catPorts[*port].forward.localQueryTracker.invalidate(response.substr(0, 2));
    }
}

void BaseCommandHandler::routeAnswerResponse(const RadioCommand &command, const std::string_view response,
                                             ISerialChannel &usbSerial, const RadioManager &radioManager)
{
    if (response.empty()) [[unlikely]] {
        ESP_LOGW(BaseCommandHandler::TAG, "Attempted to route empty response");
        return;
    }

    // This method should only be called for Answer commands from radio
    if (command.type != CommandType::Answer || command.source != CommandSource::Remote) {
        ESP_LOGW(BaseCommandHandler::TAG, "routeAnswerResponse called for non-Answer command: type=%d, source=%d",
                 (int)command.type, (int)command.source);
        return;
    }

    const uint64_t currentTime = esp_timer_get_time();

    // Try strict pairing first: route to the interface that initiated the READ
    std::optional<CommandSource> strictPairedSource = std::nullopt;
    if (response.size() >= 2) {
        const std::string_view prefix = response.substr(0, 2);
        strictPairedSource = radioManager.routeMatchedAnswerWithSource(prefix, response, currentTime);
    }

    // AI forwarding for every port except a duplicate to the one strict pairing answered.
    const std::string_view prefix = response.substr(0, std::min<size_t>(2, response.size()));
    for (const CatPort port : ALL_CAT_PORTS) {
        const CommandSource destination = toCommandSource(port);
        const bool answeredByPairing = strictPairedSource == destination;
        // A USB/TCP port that was just answered still runs the policy: that consumes its
        // pending AI0 query (else unsolicited updates of this command leak to it for the
        // tracker TTL, see 9503bca) and records the value for dedup. The display has no
        // pending queries (CommandDispatcher records USB/TCP only), and the policy's dedup
        // commit would land after DisplaySink rolled back a failed write (e457811), so a
        // paired display answer skips it.
        if (answeredByPairing && port == CatPort::Display) {
            continue;
        }
        if (!ForwardingPolicy::shouldForwardTo(port, response, radioManager.getState(), currentTime) ||
            answeredByPairing) {
            continue;
        }
        ESP_LOGD(BaseCommandHandler::TAG, "Routing answer to %.*s: %.*s",
                 static_cast<int>(RadioCommand::sourceName(destination).size()),
                 RadioCommand::sourceName(destination).data(), static_cast<int>(response.size()), response.data());
        switch (port) {
        case CatPort::UsbCdc0:
            sendToUSB(usbSerial, response);
            if (prefix == "FA") {
                DisplayLatencyProfiler::instance().markUsbCdc0Forwarded();
            }
            break;
        case CatPort::Display:
            radioManager.sendToDisplay(response);
            if (prefix == "FA") {
                auto &profiler = DisplayLatencyProfiler::instance();
                profiler.markDisplayForwarded();
                profiler.markDisplayForwardInterval();
            }
            break;
        default:
            radioManager.sendToSource(destination, response);
            break;
        }
    }
}

void BaseCommandHandler::routeSetCommandToAIInterfaces(const RadioCommand &originCommand,
                                                       const std::string_view response, ISerialChannel &usbSerial,
                                                       const RadioManager &radioManager)
{
    if (response.empty()) [[unlikely]] {
        return;
    }

    const uint64_t currentTime = esp_timer_get_time();

    // Don't echo back to the originating interface to avoid loops, but keep the other
    // AI-enabled CAT clients in sync. The display is handled below.
    for (const CatPort port : ALL_CAT_PORTS) {
        const CommandSource destination = toCommandSource(port);
        if (port == CatPort::Display || originCommand.source == destination ||
            !ForwardingPolicy::shouldForwardTo(port, response, radioManager.getState(), currentTime)) {
            continue;
        }
        ESP_LOGD(BaseCommandHandler::TAG, "Routing SET to %.*s: %.*s",
                 static_cast<int>(RadioCommand::sourceName(destination).size()),
                 RadioCommand::sourceName(destination).data(), static_cast<int>(response.size()), response.data());
        radioManager.sendToSource(destination, response);
    }

    // Always send to display for UI updates (unless display is the origin)
    if (originCommand.source != CommandSource::Display) {
        ESP_LOGD(BaseCommandHandler::TAG, "Routing SET to Display: %.*s", static_cast<int>(response.size()),
                 response.data());
        radioManager.sendToDisplay(response);
    }
}

std::string BaseCommandHandler::buildCommand(const std::string_view prefix, const std::string_view params)
{
    // Reserve space to avoid reallocations and use safe string concatenation
    std::string result;
    result.reserve(prefix.size() + params.size() + 1); // +1 for semicolon
    result.append(prefix);
    result.append(params);
    result.append(";");
    return result;
}

int BaseCommandHandler::getIntParam(const RadioCommand &command, size_t index, int defaultValue) const
{
    // Read from SSO inline params first, then overflow
    if (index < command.paramCount && index < RadioCommand::INLINE_PARAM_CAPACITY) {
        const auto &p = command.inlineParams[index];
        if (p.isInt()) {
            return p.asInt();
        }
        if (p.isString()) {
            int result = 0;
            const auto sv = p.asStringView();
            const auto [ptr, ec] = std::from_chars(sv.data(), sv.data() + sv.size(), result);
            if (ec == std::errc{} && ptr == sv.data() + sv.size()) [[likely]] {
                return result;
            }
            ESP_LOGW(BaseCommandHandler::TAG, "Failed to parse int parameter %zu: invalid format", index);
            return defaultValue;
        }
        return defaultValue;
    }

    // Check overflow params
    const size_t overflowIndex = index - command.paramCount;
    if (index >= command.paramCount && overflowIndex < command.overflowParams.size()) {
        return std::visit(
            [this, index, defaultValue]<typename T0>(const T0 &value) -> int {
                using T = std::decay_t<T0>;
                if constexpr (std::is_same_v<T, int>) {
                    return value;
                } else if constexpr (std::is_same_v<T, std::string>) {
                    int result = 0;
                    const auto [ptr, ec] = std::from_chars(value.data(), value.data() + value.size(), result);
                    if (ec == std::errc{} && ptr == value.data() + value.size()) [[likely]] {
                        return result;
                    }
                    ESP_LOGW(BaseCommandHandler::TAG, "Failed to parse int parameter %zu: invalid format", index);
                    return defaultValue;
                } else {
                    return defaultValue;
                }
            },
            command.overflowParams[overflowIndex]);
    }

    return defaultValue;
}

std::string BaseCommandHandler::getStringParam(const RadioCommand &command, const size_t index,
                                               std::string_view defaultValue)
{
    // Read from SSO inline params first, then overflow
    if (index < command.paramCount && index < RadioCommand::INLINE_PARAM_CAPACITY) {
        const auto &p = command.inlineParams[index];
        if (p.isString()) {
            return p.asString();
        }
        if (p.isInt()) {
            return std::to_string(p.asInt());
        }
        return std::string{defaultValue};
    }

    // Check overflow params
    const size_t overflowIndex = index - command.paramCount;
    if (index >= command.paramCount && overflowIndex < command.overflowParams.size()) {
        return std::visit(
            []<typename T0>(const T0 &value) -> std::string {
                using T = std::decay_t<T0>;
                if constexpr (std::is_same_v<T, std::string>) {
                    return value;
                } else if constexpr (std::is_same_v<T, int>) {
                    return std::to_string(value);
                } else {
                    return std::string{};
                }
            },
            command.overflowParams[overflowIndex]);
    }

    return std::string{defaultValue};
}

bool BaseCommandHandler::isCacheFresh(const RadioManager &radioManager, std::string_view command, const uint64_t ttlUs)
{
    const uint64_t currentTime = esp_timer_get_time();
    return radioManager.getState().commandCache.isFresh(command, currentTime, ttlUs);
}

bool BaseCommandHandler::handleLocalQueryStandard(const RadioCommand &command, ISerialChannel &radioSerial,
                                                  ISerialChannel &usbSerial, RadioManager &radioManager,
                                                  const std::string_view key, const uint64_t ttlUs,
                                                  const std::function<std::string(const RadioState &)> &buildResponse,
                                                  const std::string_view readParam)
{
    if (command.isLocal()) {
        const auto &state = radioManager.getState();

        // When user has requested power off, don't forward queries to radio
        // This prevents keeping the radio "awake" with ongoing communication
        // (RadioManager::sendRadioCommand gates all other radio traffic as a backstop)
        if (state.powerOffRequestTime.load() > 0) {
            // Return cached value if available, otherwise return empty/error
            const uint64_t lastUpdateUs = state.commandCache.get(key);
            if (lastUpdateUs != 0U) {
                const std::string response = buildResponse(state);
                respondToSource(command, response, usbSerial, radioManager);
                ESP_LOGD(BaseCommandHandler::TAG, "Power off: Serving cached %.*s (not forwarding to radio)",
                         static_cast<int>(key.size()), key.data());
            } else {
                ESP_LOGD(BaseCommandHandler::TAG, "Power off: Ignoring %.*s query (no cache, not forwarding to radio)",
                         static_cast<int>(key.size()), key.data());
            }
            return true;
        }

        const uint64_t lastUpdateUs = state.commandCache.get(key);
        const bool hasCachedValue = lastUpdateUs != 0U;

        // During transmission, respond from known state without a radio round-trip.
        // Without a cached value the state is a default, not the radio's: fall
        // through and forward the query like any other cache miss.
        if (state.transmitOwnership.isTransmitting() && hasCachedValue) {
            const std::string response = buildResponse(state);
            respondToSource(command, response, usbSerial, radioManager);
            ESP_LOGD(BaseCommandHandler::TAG, "TX Mode: Responding with current state for %.*s",
                     static_cast<int>(key.size()), key.data());
            return true;
        }

        // In AI2/AI4 the radio auto-reports state changes, which refresh the cache
        // the instant they arrive; client-triggered TTL refresh polling is then
        // redundant for auto-reported state. Widen the effective freshness window
        // to a safety-net TTL so cached state is served without re-polling the radio
        // on every client read, while keeping worst-case staleness bounded. Live
        // meters (TTL_REALTIME, e.g. SM) are excluded here and are handled by
        // their command handler according to the physical radio's AI mode.
        uint64_t effectiveTtlUs = ttlUs;
        if (ttlUs != TTL_REALTIME) {
            const uint8_t radioAiMode = state.aiMode.load();
            if (radioAiMode == 2 || radioAiMode == 4) {
                effectiveTtlUs = std::max(ttlUs, AI_BROADCAST_SAFETY_TTL);
            }
        }

        const bool cacheFresh = !command.bypassCache && isCacheFresh(radioManager, key, effectiveTtlUs);
        const bool shouldRefresh = command.bypassCache || !cacheFresh;

        if (cacheFresh && hasCachedValue) {
            const std::string response = buildResponse(state);
            respondToSource(command, response, usbSerial, radioManager);
            return true;
        }

        if (hasCachedValue) {
            const std::string response = buildResponse(state);
            respondToSource(command, response, usbSerial, radioManager);
            // Invalidate per-interface query tracker so the background refresh
            // response from the radio is NOT also forwarded by ForwardingPolicy
            // (avoids duplicate response to the client that already got cached data).
            if (const auto port = toCatPort(command.source); port && command.isCatClient()) {
                radioManager.getState().catPorts[*port].forward.localQueryTracker.invalidate(key);
            }
            ESP_LOGD(BaseCommandHandler::TAG, "Cache stale for %.*s (last=%llu us) - served cached data and refreshing",
                     static_cast<int>(key.size()), key.data(), static_cast<unsigned long long>(lastUpdateUs));
            // NOTE: Don't record query origin here - we already sent cached response
            // Recording origin would cause radio response to be routed back as duplicate
        } else {
            // Rate-limit "Cache empty" logs to prevent spam during cache stampedes
            // (e.g., after TX/RX transitions that invalidate IF cache while CAT clients poll aggressively)
            // Use fixed-size array with hash for O(1) lookup, no heap allocation
            static constexpr size_t LOG_THROTTLE_SLOTS = 64; // Power of 2 for fast modulo
            static std::array<uint64_t, LOG_THROTTLE_SLOTS> lastCacheEmptyLogTime{};
            constexpr uint64_t CACHE_EMPTY_LOG_INTERVAL_US = 2000000; // Log once per 2 seconds per command
            const uint64_t nowUs = esp_timer_get_time();

            // Simple hash for 2-char command prefixes
            const size_t slot =
                (key.size() >= 2)
                    ? ((static_cast<size_t>(key[0]) * 31 + static_cast<size_t>(key[1])) & (LOG_THROTTLE_SLOTS - 1))
                    : 0;
            const uint64_t lastLogTime = lastCacheEmptyLogTime[slot];

            if (lastLogTime == 0 || (nowUs - lastLogTime) > CACHE_EMPTY_LOG_INTERVAL_US) {
                ESP_LOGD(BaseCommandHandler::TAG, "Cache empty for %.*s - forwarding query to radio (source=%d)",
                         static_cast<int>(key.size()), key.data(), static_cast<int>(command.source));
                lastCacheEmptyLogTime[slot] = nowUs;
            } else {
                ESP_LOGV(BaseCommandHandler::TAG, "Cache empty for %.*s (rate-limited, source=%d)",
                         static_cast<int>(key.size()), key.data(), static_cast<int>(command.source));
            }
        }

        if (shouldRefresh) {
            // Record local query and capture origin for strict pairing
            const uint64_t nowUs = esp_timer_get_time();
            constexpr uint64_t MIN_RESEND_DELAY_US = 200000; // 200 ms guard between refreshes
            const bool recentRefresh = state.queryTracker.wasRecentlyQueried(key, nowUs, MIN_RESEND_DELAY_US);

            if (recentRefresh) {
                ESP_LOGD(BaseCommandHandler::TAG, "Refresh for %.*s already in-flight (last=%llu us); skipping resend",
                         static_cast<int>(key.size()), key.data(),
                         static_cast<unsigned long long>(state.queryTracker.lastQueryUs(key)));
            } else {
                ESP_LOGD(BaseCommandHandler::TAG, "Refreshing %.*s (TTL=%llu us) after local request (source=%d)",
                         static_cast<int>(key.size()), key.data(), static_cast<unsigned long long>(ttlUs),
                         static_cast<int>(command.source));
                // Macro queries take no origin slot, so they cannot steal a client's answer
                if (command.source != CommandSource::Macro) {
                    radioManager.noteQueryOrigin(key, command.source, nowUs, hasCachedValue);
                }
                sendQuery(radioSerial, radioManager, key,
                          readParam.empty() ? buildCommand(key) : buildCommand(key, readParam));
            }
        }

        // If we do not have any cached value yet, we rely on the radio’s response.
        // The refresh path above will forward the first real answer once available.
        return true;
    }

    if (shouldSendToRadio(command)) {
        if (!readParam.empty()) {
            sendToRadio(radioSerial, buildCommand(key, readParam));
        } else {
            sendToRadio(radioSerial, buildCommand(key));
        }
        return true;
    }

    return true;
}
} // namespace radio
