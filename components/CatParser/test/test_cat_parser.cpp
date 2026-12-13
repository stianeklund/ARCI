#include <string>
#include <vector>
#include "unity.h"
#include "test_hooks.h"
#include "../include/ParserUtils.h"
#include "esp_log.h"

using namespace radio::cat;

static const char *TAG = "CAT_PARSER_TEST";


// ============== PARSER UTILITY TESTS ==============

void test_isValidCAT_valid_commands() {

    // Test valid CAT command formats
    TEST_ASSERT_TRUE(ParserUtils::isValidCAT("FA;"));
    TEST_ASSERT_TRUE(ParserUtils::isValidCAT("FA00014150000;"));
    TEST_ASSERT_TRUE(ParserUtils::isValidCAT("MD1;"));
    TEST_ASSERT_TRUE(ParserUtils::isValidCAT("IF00014150000      000000003020010080;"));

}

void test_isValidCAT_invalid_commands() {

    // Test invalid CAT command formats
    TEST_ASSERT_FALSE(ParserUtils::isValidCAT(""));
    TEST_ASSERT_FALSE(ParserUtils::isValidCAT("F"));
    TEST_ASSERT_FALSE(ParserUtils::isValidCAT("FA"));
    TEST_ASSERT_FALSE(ParserUtils::isValidCAT("FA00014150000"));  // No semicolon
    TEST_ASSERT_FALSE(ParserUtils::isValidCAT("1A;"));         // First char not letter
    TEST_ASSERT_FALSE(ParserUtils::isValidCAT("F1;"));         // Second char not letter

}

void test_getPrefix_valid_commands() {
    
    // Test valid command prefixes
    TEST_ASSERT_TRUE(ParserUtils::getPrefix("FA;") == "FA");
    TEST_ASSERT_TRUE(ParserUtils::getPrefix("MD1;") == "MD");
    TEST_ASSERT_TRUE(ParserUtils::getPrefix("TX;") == "TX");
    TEST_ASSERT_TRUE(ParserUtils::getPrefix("IF00014150000      000000003020010080;") == "IF");
    
}

void test_getPrefix_invalid_commands() {
    
    // Test invalid cases should return empty
    TEST_ASSERT_TRUE(ParserUtils::getPrefix("").empty());
    TEST_ASSERT_TRUE(ParserUtils::getPrefix("F").empty());
    
}

void test_getParameters_with_params() {

    // Test commands with parameters
    TEST_ASSERT_TRUE(ParserUtils::getParameters("FA00014150000;") == "00014150000");
    TEST_ASSERT_TRUE(ParserUtils::getParameters("MD1;") == "1");
    TEST_ASSERT_TRUE(ParserUtils::getParameters("AG0255;") == "0255");

}

void test_getParameters_without_params() {
    
    // Test commands without parameters
    TEST_ASSERT_TRUE(ParserUtils::getParameters("FA;").empty());
    TEST_ASSERT_TRUE(ParserUtils::getParameters("MD;").empty());
    TEST_ASSERT_TRUE(ParserUtils::getParameters("TX;").empty());
    
}

// ============== COMMAND VALIDATION TESTS ==============

void test_validate_FA_parameters(void) {
    // FA carries an 11-digit frequency; ParserUtils must round-trip it and preserve
    // leading zeros in the extracted parameter substring.
    const std::string_view params = ParserUtils::getParameters("FA00014150000;");
    TEST_ASSERT_TRUE(params == "00014150000");
    const auto frequency = ParserUtils::parseNumber<uint64_t>(params);
    TEST_ASSERT_TRUE(frequency.has_value());
    TEST_ASSERT_EQUAL_UINT32(14150000UL, static_cast<uint32_t>(*frequency));

    // Non-numeric frequency payloads are rejected.
    TEST_ASSERT_FALSE(ParserUtils::parseNumber<uint64_t>("14150ABC").has_value());
}

void test_validate_MD_parameters() {
    // MD carries a single-digit mode; ParserUtils::getParameters extracts it and
    // parseNumber converts each valid mode 1-9 to its integer value.
    for (int mode = 1; mode <= 9; ++mode) {
        const std::string frame = "MD" + std::to_string(mode) + ";";
        const std::string_view params = ParserUtils::getParameters(frame);
        TEST_ASSERT_EQUAL_INT(1, static_cast<int>(params.length()));
        TEST_ASSERT_EQUAL_INT(mode, ParserUtils::parseNumber<int>(params).value_or(-1));
    }

    // A bare "MD;" is a query with no parameter.
    TEST_ASSERT_TRUE(ParserUtils::getParameters("MD;").empty());
    // Non-numeric mode payloads fail integer parsing.
    TEST_ASSERT_FALSE(ParserUtils::parseNumber<int>("X").has_value());
}

// ============== EDGE CASE TESTS ==============

void test_handle_long_commands() {
    
    // Test handling of very long commands
    std::string longCommand = "MR0 0500014074000200000000000000000000000PSK31 20;";
    TEST_ASSERT_TRUE(ParserUtils::isValidCAT(longCommand));
    
}

void test_handle_special_characters() {
    
    // Test handling of commands with spaces and special characters
    std::string ifCommand = "IF00014150000     +000000003020010080;";
    TEST_ASSERT_TRUE(ParserUtils::isValidCAT(ifCommand));
    
}

void test_case_sensitivity() {
    // isValidCAT() validates STRUCTURE, not case: it accepts any two leading letters
    // (std::isalpha matches both cases), so a lowercase prefix passes format validation.
    // The parser does not fold case either (see test_frame_lowercase_prefix_not_aliased);
    // any normalization happens upstream of CatParser.
    TEST_ASSERT_TRUE(ParserUtils::isValidCAT("FA;"));
    TEST_ASSERT_TRUE(ParserUtils::isValidCAT("fa;"));
    // Non-letter leading characters are still rejected.
    TEST_ASSERT_FALSE(ParserUtils::isValidCAT("1A;"));
}

// ============== UI META COMMAND TESTS ==============

void test_ui_command_prefix_extraction() {
    // UI meta commands should have 4-character prefixes
    // These tests verify the parser correctly identifies UI commands

    // Standard 2-char commands
    TEST_ASSERT_TRUE(ParserUtils::getPrefix("FA;") == "FA");
    TEST_ASSERT_TRUE(ParserUtils::getPrefix("MD1;") == "MD");

    // UI commands - getPrefix still returns 2 chars (extended in CatParser)
    TEST_ASSERT_TRUE(ParserUtils::getPrefix("UIXD1;") == "UI");
    TEST_ASSERT_TRUE(ParserUtils::getPrefix("UIPC050;") == "UI");
    TEST_ASSERT_TRUE(ParserUtils::getPrefix("UIBL128;") == "UI");
}

void test_ui_command_parameters() {
    // UI commands should extract parameters after 4-char prefix
    // getParameters uses 2-char offset, so raw call returns wrong value
    // CatParser handles this specially for UI commands

    // Raw getParameters (2-char offset) - shows what CatParser must fix
    TEST_ASSERT_TRUE(ParserUtils::getParameters("UIXD1;") == "XD1");
    TEST_ASSERT_TRUE(ParserUtils::getParameters("UIPC050;") == "PC050");

    // Query format (no params after 4-char prefix)
    // UIXD; has length 5, getParameters returns "XD" which is not the intent
    // CatParser checks frame.length() > 5 for UI param extraction
}

extern "C" void run_cat_parser_tests(void) {
    RUN_TEST(test_isValidCAT_valid_commands);
    RUN_TEST(test_isValidCAT_invalid_commands);
    
    RUN_TEST(test_getPrefix_valid_commands);
    RUN_TEST(test_getPrefix_invalid_commands);
    
    RUN_TEST(test_getParameters_with_params);
    RUN_TEST(test_getParameters_without_params);

    RUN_TEST(test_validate_FA_parameters);
    RUN_TEST(test_validate_MD_parameters);
    
    RUN_TEST(test_handle_long_commands);
    RUN_TEST(test_handle_special_characters);
    RUN_TEST(test_case_sensitivity);

    // UI meta command tests
    RUN_TEST(test_ui_command_prefix_extraction);
    RUN_TEST(test_ui_command_parameters);
}
