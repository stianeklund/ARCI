#pragma once

#include <string_view>
#include <string>
#include <charconv>
#include <cstdint>
#include <cctype>
#include <optional>
#include <concepts>

#include "esp_log.h"

namespace radio::cat {
    /**
     * @brief Shared CAT parsing utilities for ESP32S3 optimized performance
     *
     * This header-only library provides common parsing functions used by both
     * LocalCATHandler and RadioCATHandler. All functions are inline for optimal
     * performance and minimal memory overhead.
     */
    class ParserUtils {
    public:
        /**
         * @brief Strict integer parse: whole string must be digits (leading '-' allowed for signed T).
         * @return parsed value, or std::nullopt on empty/invalid/overflow input. Never throws.
         */
        template <std::integral T>
        static inline std::optional<T> parseNumber(std::string_view text) {
            T value{};
            const auto result = std::from_chars(text.data(), text.data() + text.size(), value);
            if (result.ec != std::errc{} || result.ptr != text.data() + text.size()) return std::nullopt;
            return value;
        }

        /**
         * @brief Validate basic CAT command/response format
         * @param cmd Command string to validate
         * @return true if valid format (2+ chars, ends with ';', starts with letters)
         */
        static inline bool isValidCAT(std::string_view cmd) {
            if (cmd == ";") {
                return true;
            }
            // Handle error responses (these are valid responses from radio)
            if (cmd == "?;" || cmd == "E;" || cmd == "O;") {
                return true;
            }

            // Standard CAT command validation (minimum 3 chars: 2 letters + semicolon)
            if (cmd.length() < 3) {
                return false;
            }

            if (!cmd.ends_with(";")) {
                return false;
            }

            // Check that first two characters are letters for standard CAT commands
            return std::isalpha(static_cast<unsigned char>(cmd[0])) &&
                   std::isalpha(static_cast<unsigned char>(cmd[1]));
        }

        /**
         * @brief Sanitize CAT frame by removing a radio firmware quirk
         *
         * The TS-590SG sometimes emits a malformed error marker like "RESPONSE?;",
         * a protocol-level quirk handled at the parser layer, not the transport layer.
         * The trailing "?;" is stripped entirely (both '?' and ';'), producing an
         * unterminated frame that will fail CAT validation and be dropped.
         * This is intentional: trailing "?;" indicates a radio error condition.
         * (A leading "?;" never reaches here: splitCATMessage ends a frame at each ';'.)
         *
         * Examples:
         *   "FA14070000?;" -> "FA14070000"   (error frame, will fail validation)
         *   "FA14070000;" -> "FA14070000;"   (unchanged)
         *
         * @param frame CAT frame to sanitize
         * @return Sanitized frame view (may point into original frame)
         */
        static inline std::string_view sanitizeFrame(std::string_view frame) {
            // Strip trailing "?;" quirk from radio responses
            // Removes both '?' and ';', producing an unterminated frame that will
            // fail CAT validation. This effectively drops error-tagged responses.
            if (frame.length() > 2 && frame.ends_with("?;")) {
                frame.remove_suffix(2);
            }

            return frame;
        }

        /**
         * @brief Extract command prefix (first 2 characters)
         * @param cmd Command string
         * @return Prefix as string_view, or empty if invalid
         */
        static inline std::string_view getPrefix(std::string_view cmd) {
            return (cmd.length() >= 2) ? cmd.substr(0, 2) : std::string_view{};
        }

        /**
         * @brief Extract parameters between command prefix and semicolon
         * @param cmd Command string
         * @return Parameters as string_view, or empty if invalid
         */
        static inline std::string_view getParameters(std::string_view cmd) {
            if (cmd.length() < 3 || !cmd.ends_with(";")) {
                return std::string_view{};
            }
            return cmd.substr(2, cmd.length() - 3);
        }

        /**
         * @brief Remove trailing whitespace from string_view
         * @param str String to trim
         * @return Trimmed string_view
         */
        static inline std::string_view trimTrailing(std::string_view str) {
            while (!str.empty() && (str.back() == '\n' || str.back() == '\r' || str.back() == ' ' || str.back() ==
                                    '\t')) {
                str.remove_suffix(1);
            }
            return str;
        }

        /**
         * @brief Split CAT message into individual commands/responses
         * @param message The complete message containing one or more CAT commands
         * @param callback Function to call for each parsed command
         * @return Number of commands found
         */
        template<typename Callback>
        static size_t splitCATMessage(std::string_view message, Callback &&callback) {
            size_t start = 0;
            size_t commandCount = 0;

            while (start < message.length()) {
                // Skip any leading whitespace/control bytes (treat anything <= ' ' as skippable),
                // but do not skip a leading ';' which is a valid wakeup command.
                while (start < message.length()) {
                    unsigned char c = static_cast<unsigned char>(message[start]);
                    if (c == ';') break;
                    if (c <= ' ') {
                        start++;
                        continue;
                    }
                    break;
                }

                if (start >= message.length()) break;

                // Find the end of current command (look for ';')
                size_t end = message.find(';', start);
                if (end == std::string_view::npos) {
                    // No semicolon found, treat rest as single command
                    end = message.length();
                } else {
                    end++; // Include the semicolon
                }

                // Extract command
                std::string_view command = message.substr(start, end - start);

                // Skip empty commands and whitespace-only, but allow ";" (wakeup command)
                if (!command.empty() && command != "\n" && command != "\r\n") {
                    // Trim trailing whitespace before processing
                    command = trimTrailing(command);
                    // Process non-empty commands, including ";" wakeup command
                    if (!command.empty()) {
                        callback(command);
                        commandCount++;
                    }
                }

                start = end;
            }

            return commandCount;
        }
    };
} // namespace radio::cat
