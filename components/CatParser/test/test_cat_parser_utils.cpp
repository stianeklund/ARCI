#include "unity.h"
#include "test_hooks.h"
#include "ParserUtils.h"
#include "CatSpec.h"
#include <cstddef>
#include <string>
#include <string_view>

using namespace radio::cat;

// Note: Using global Unity setUp/tearDown from another suite.

// Test ParserUtils::isValidCAT
void test_isValidCAT() {
    // Valid CAT commands
    TEST_ASSERT_TRUE(ParserUtils::isValidCAT("FA;"));
    TEST_ASSERT_TRUE(ParserUtils::isValidCAT("FA14074000;"));
    TEST_ASSERT_TRUE(ParserUtils::isValidCAT("MD1;"));
    TEST_ASSERT_TRUE(ParserUtils::isValidCAT("IF00014074000     +0000000000003000000;"));
    
    // Invalid cases
    TEST_ASSERT_FALSE(ParserUtils::isValidCAT(""));
    TEST_ASSERT_FALSE(ParserUtils::isValidCAT("F"));
    TEST_ASSERT_FALSE(ParserUtils::isValidCAT("FA"));
    TEST_ASSERT_FALSE(ParserUtils::isValidCAT("FA14074000"));  // No semicolon
    TEST_ASSERT_FALSE(ParserUtils::isValidCAT("1A;"));         // First char not letter
    TEST_ASSERT_FALSE(ParserUtils::isValidCAT("F1;"));         // Second char not letter
}

// Test ParserUtils::getPrefix
void test_getPrefix() {
    // Valid prefixes
    TEST_ASSERT_TRUE(ParserUtils::getPrefix("FA;") == "FA");
    TEST_ASSERT_TRUE(ParserUtils::getPrefix("MD1;") == "MD");
    TEST_ASSERT_TRUE(ParserUtils::getPrefix("TX;") == "TX");
    TEST_ASSERT_TRUE(ParserUtils::getPrefix("IF00014074000;") == "IF");
    
    // Invalid cases should return empty
    TEST_ASSERT_TRUE(ParserUtils::getPrefix("").empty());
    TEST_ASSERT_TRUE(ParserUtils::getPrefix("F").empty());
}

// Test ParserUtils::getParameters
void test_getParameters() {
    // Commands with parameters
    TEST_ASSERT_TRUE(ParserUtils::getParameters("FA14074000;") == "14074000");
    TEST_ASSERT_TRUE(ParserUtils::getParameters("MD1;") == "1");
    TEST_ASSERT_TRUE(ParserUtils::getParameters("AG0123;") == "0123");
    
    // Query commands (no parameters)
    TEST_ASSERT_TRUE(ParserUtils::getParameters("FA;").empty());
    TEST_ASSERT_TRUE(ParserUtils::getParameters("MD;").empty());
    
    // Invalid cases
    TEST_ASSERT_TRUE(ParserUtils::getParameters("").empty());
    TEST_ASSERT_TRUE(ParserUtils::getParameters("FA").empty());  // No semicolon
    TEST_ASSERT_TRUE(ParserUtils::getParameters("F;").empty());  // Too short
}

// Test ParserUtils::trimTrailing
void test_trimTrailing() {
    // With trailing whitespace
    TEST_ASSERT_TRUE(ParserUtils::trimTrailing("test\n") == "test");
    TEST_ASSERT_TRUE(ParserUtils::trimTrailing("test\r\n") == "test");
    TEST_ASSERT_TRUE(ParserUtils::trimTrailing("test ") == "test");
    TEST_ASSERT_TRUE(ParserUtils::trimTrailing("test \n \r") == "test");
    
    // Without trailing whitespace
    TEST_ASSERT_TRUE(ParserUtils::trimTrailing("test") == "test");
    TEST_ASSERT_TRUE(ParserUtils::trimTrailing("") == "");
    
    // Only whitespace
    TEST_ASSERT_TRUE(ParserUtils::trimTrailing("\n\r ").empty());
}


// Test ParserUtils::sanitizeFrame - trailing quirk
void test_sanitizeFrame_trailing_quirk() {
    // Test stripping trailing "?;" quirk
    // Note: Results in frames without terminator, which will fail validation
    TEST_ASSERT_TRUE(ParserUtils::sanitizeFrame("FA14070000?;") == "FA14070000");
    TEST_ASSERT_TRUE(ParserUtils::sanitizeFrame("MD1?;") == "MD1");
    TEST_ASSERT_TRUE(ParserUtils::sanitizeFrame("TX0?;") == "TX0");
}

// Test ParserUtils::sanitizeFrame - no quirk
void test_sanitizeFrame_no_quirk() {
    // Test frames without quirks remain unchanged
    TEST_ASSERT_TRUE(ParserUtils::sanitizeFrame("FA14070000;") == "FA14070000;");
    TEST_ASSERT_TRUE(ParserUtils::sanitizeFrame("MD1;") == "MD1;");
    TEST_ASSERT_TRUE(ParserUtils::sanitizeFrame("TX;") == "TX;");
    TEST_ASSERT_TRUE(ParserUtils::sanitizeFrame("IF00014070000;") == "IF00014070000;");
}

// Test ParserUtils::sanitizeFrame - edge cases
void test_sanitizeFrame_edge_cases() {
    // Test edge cases
    TEST_ASSERT_TRUE(ParserUtils::sanitizeFrame("").empty());
    TEST_ASSERT_TRUE(ParserUtils::sanitizeFrame(";") == ";");
    TEST_ASSERT_TRUE(ParserUtils::sanitizeFrame("FA") == "FA");  // No terminator
    // A bare error reply is left for CatParser's error-response path.
    TEST_ASSERT_TRUE(ParserUtils::sanitizeFrame("?;") == "?;");
}

// ============== CatSpec: generated spec table + validate() ==============

using radio::cat::spec::CommandSpec;
using radio::cat::spec::Form;
using radio::cat::spec::FrameKind;
using radio::cat::spec::ParamSpec;
using radio::cat::spec::ParamType;

// A valid value for one parameter: its lowest value (high == false) or its highest.
// PaddedNumber lows are space-padded and Text lows use the minimum width, so both
// paddings and variable widths are exercised.
static std::string exampleValue(const ParamSpec& param, const bool high) {
    switch (param.type) {
        case ParamType::Number:
        case ParamType::PaddedNumber: {
            const std::string digits = std::to_string(high ? param.max : param.min);
            const char pad = (param.type == ParamType::PaddedNumber && !high) ? ' ' : '0';
            return std::string(param.width - digits.size(), pad) + digits;
        }
        case ParamType::Digits:
            return std::string(param.width, high ? '9' : '0');
        case ParamType::Enum: {
            const std::size_t at = high ? param.values.size() - param.width : 0;
            return std::string(param.values.substr(at, param.width));
        }
        case ParamType::Const:
            return std::string(param.values);
        case ParamType::Signed:
            return (high ? "-" : " ") + std::string(param.width - 1U, high ? '9' : '0');
        case ParamType::Text:
            return high ? std::string(param.width, '~') : std::string(param.minWidth, 'A');
    }
    return {};
}

static std::string exampleFrame(const CommandSpec& command, const Form& form, const bool high) {
    std::string frame(command.prefix());
    for (const char element : form.layout) {
        frame += radio::cat::spec::isParamRef(element)
                     ? exampleValue(command.params[radio::cat::spec::paramIndex(element)], high)
                     : std::string(1, element);
    }
    return frame + ';';
}

// Every format of every spec command, filled with its lowest and its highest values,
// must validate as its own kind.
void test_spec_every_format_example_validates() {
    std::size_t checked = 0;
    for (const CommandSpec& command : radio::cat::spec::COMMANDS) {
        for (const Form& form : command.forms) {
            for (const bool high : {false, true}) {
                const std::string frame = exampleFrame(command, form, high);
                TEST_ASSERT_TRUE_MESSAGE(radio::cat::spec::validate(frame, form.kind), frame.c_str());
                ++checked;
            }
        }
    }
    TEST_ASSERT_TRUE(checked > 2U * radio::cat::spec::COMMANDS.size());
}

// CatParser tells a parameterised read from a set/answer by shape alone, which only
// works if no set or answer example is also a read form.
void test_spec_read_forms_are_distinct_from_set_and_answer() {
    for (const CommandSpec& command : radio::cat::spec::COMMANDS) {
        for (const Form& form : command.forms) {
            for (const bool high : {false, true}) {
                const std::string frame = exampleFrame(command, form, high);
                const bool isRead = radio::cat::spec::validate(frame, FrameKind::Read);
                TEST_ASSERT_EQUAL_MESSAGE(form.kind == FrameKind::Read, isRead, frame.c_str());
            }
        }
    }
}

void test_spec_validate_rejects_wrong_width() {
    TEST_ASSERT_TRUE(radio::cat::spec::validate("AG0128;", FrameKind::Set));
    TEST_ASSERT_FALSE(radio::cat::spec::validate("AG012;", FrameKind::Set));
    TEST_ASSERT_FALSE(radio::cat::spec::validate("AG01280;", FrameKind::Set));
    TEST_ASSERT_FALSE(radio::cat::spec::validate("FA0001407400;", FrameKind::Set));    // 10 digits
    TEST_ASSERT_FALSE(radio::cat::spec::validate("FA000140740000;", FrameKind::Set));  // 12 digits
    TEST_ASSERT_FALSE(radio::cat::spec::validate("MD12;", FrameKind::Set));
    TEST_ASSERT_TRUE(radio::cat::spec::validate("EX006000012345678;", FrameKind::Set));    // value 8
    TEST_ASSERT_FALSE(radio::cat::spec::validate("EX0060000123456789;", FrameKind::Set));  // value 9
    TEST_ASSERT_FALSE(radio::cat::spec::validate("KY CQ;", FrameKind::Set));  // text must be 24 wide
}

void test_spec_validate_rejects_out_of_range() {
    TEST_ASSERT_TRUE(radio::cat::spec::validate("AG0255;", FrameKind::Set));
    TEST_ASSERT_FALSE(radio::cat::spec::validate("AG0256;", FrameKind::Set));
    TEST_ASSERT_TRUE(radio::cat::spec::validate("PC005;", FrameKind::Set));
    TEST_ASSERT_FALSE(radio::cat::spec::validate("PC004;", FrameKind::Set));
    TEST_ASSERT_FALSE(radio::cat::spec::validate("PC101;", FrameKind::Set));
    TEST_ASSERT_FALSE(radio::cat::spec::validate("EX1000000;", FrameKind::Read));  // menu 000-099
    TEST_ASSERT_FALSE(radio::cat::spec::validate("AS032;", FrameKind::Read));      // channel 00-31
    TEST_ASSERT_FALSE(radio::cat::spec::validate("MR0310;", FrameKind::Read));     // channel 000-309
}

void test_spec_validate_rejects_wrong_type() {
    TEST_ASSERT_FALSE(radio::cat::spec::validate("AG0A55;", FrameKind::Set));        // digit field
    TEST_ASSERT_FALSE(radio::cat::spec::validate("AG1128;", FrameKind::Set));        // const P1 = 0
    TEST_ASSERT_FALSE(radio::cat::spec::validate("AI3;", FrameKind::Set));           // enum 0/2/4
    TEST_ASSERT_FALSE(radio::cat::spec::validate("FA0001407400X;", FrameKind::Set));
    TEST_ASSERT_FALSE(radio::cat::spec::validate("TC1;", FrameKind::Set));           // needs "TC 1;"
    TEST_ASSERT_FALSE(radio::cat::spec::validate("MR0 a5;", FrameKind::Read));
    TEST_ASSERT_FALSE(radio::cat::spec::validate("MR0   ;", FrameKind::Read));       // no digit at all
    TEST_ASSERT_FALSE(radio::cat::spec::validate("CD2\x01;", FrameKind::Answer));   // control character
}

void test_spec_validate_rejects_wrong_kind_and_framing() {
    TEST_ASSERT_FALSE(radio::cat::spec::validate("FA;", FrameKind::Set));
    TEST_ASSERT_FALSE(radio::cat::spec::validate("FA00014074000;", FrameKind::Read));
    TEST_ASSERT_FALSE(radio::cat::spec::validate("IF;", FrameKind::Set));    // read/answer only
    TEST_ASSERT_FALSE(radio::cat::spec::validate("CD2;", FrameKind::Read));  // answer only
    TEST_ASSERT_FALSE(radio::cat::spec::validate("ES;", FrameKind::Read));   // not on the TS-590SG
    TEST_ASSERT_FALSE(radio::cat::spec::validate("AG0128", FrameKind::Set));
    TEST_ASSERT_FALSE(radio::cat::spec::validate("", FrameKind::Read));
    TEST_ASSERT_FALSE(radio::cat::spec::validate("ZZ;", FrameKind::Read));
    TEST_ASSERT_FALSE(radio::cat::spec::validate("fa;", FrameKind::Read));
}

// Shapes that only work because the generator handles a spec quirk.
void test_spec_validate_accepts_spec_quirks() {
    TEST_ASSERT_TRUE(radio::cat::spec::validate("MR0  5;", FrameKind::Read));    // space-padded channel
    TEST_ASSERT_TRUE(radio::cat::spec::validate("MR1309;", FrameKind::Read));    // section channels
    TEST_ASSERT_TRUE(radio::cat::spec::validate("EX0060000;", FrameKind::Read)); // [0000] padding
    TEST_ASSERT_TRUE(radio::cat::spec::validate("EX00600005;", FrameKind::Set));
    TEST_ASSERT_TRUE(radio::cat::spec::validate("RX;", FrameKind::Set));         // filed under read
    TEST_ASSERT_TRUE(radio::cat::spec::validate("RS1;", FrameKind::Answer));     // missing ';'
    TEST_ASSERT_TRUE(radio::cat::spec::validate("TYK00;", FrameKind::Answer));   // const "0" x2
    TEST_ASSERT_TRUE(radio::cat::spec::validate("RU00010;", FrameKind::Set));    // 5-digit P1
    TEST_ASSERT_TRUE(radio::cat::spec::validate("CD2A;", FrameKind::Answer));    // 1..2 chars
    TEST_ASSERT_TRUE(radio::cat::spec::validate("CD2SK;", FrameKind::Answer));
    TEST_ASSERT_TRUE(radio::cat::spec::validate("KY0;", FrameKind::Set));        // second set form
    TEST_ASSERT_TRUE(radio::cat::spec::validate("KY CQ CQ DE LA1ABC LA1ABC K;", FrameKind::Set));
    TEST_ASSERT_TRUE(radio::cat::spec::validate("TC 1;", FrameKind::Set));       // literal space
    // IF: P14 is two digits; the RIT/XIT sign may be ' ', '+' or '-'.
    TEST_ASSERT_TRUE(radio::cat::spec::validate("IF00014074000     +001000000000000000;", FrameKind::Answer));
    TEST_ASSERT_TRUE(radio::cat::spec::validate("IF00014074000     -001000000000000000;", FrameKind::Answer));
    TEST_ASSERT_FALSE(radio::cat::spec::validate("IF00014074000     *001000000000000000;", FrameKind::Answer));
    TEST_ASSERT_FALSE(radio::cat::spec::validate("IF00014074000     +00100000000000000;", FrameKind::Answer));
}

void test_spec_lookups() {
    TEST_ASSERT_EQUAL_INT(3, static_cast<int>(radio::cat::spec::commandsWithPrefix("CD").size()));
    TEST_ASSERT_EQUAL_INT(5, static_cast<int>(radio::cat::spec::commandsWithPrefix("VS").size()));
    TEST_ASSERT_TRUE(radio::cat::spec::commandsWithPrefix("ZZ").empty());
    TEST_ASSERT_NOT_NULL(radio::cat::spec::findCommand("CD1"));
    TEST_ASSERT_NULL(radio::cat::spec::findCommand("CD"));
    TEST_ASSERT_TRUE(radio::cat::spec::fixedReadFrame("FA") == "FA;");
    TEST_ASSERT_TRUE(radio::cat::spec::fixedReadFrame("AG") == "AG0;");
    TEST_ASSERT_TRUE(radio::cat::spec::fixedReadFrame("SQ") == "SQ0;");
    TEST_ASSERT_TRUE(radio::cat::spec::fixedReadFrame("MR").empty());  // needs a channel
    TEST_ASSERT_TRUE(radio::cat::spec::fixedReadFrame("TX").empty());  // no read form
    TEST_ASSERT_TRUE(radio::cat::spec::isSetOnly("QD"));
    TEST_ASSERT_FALSE(radio::cat::spec::isSetOnly("VS"));
    TEST_ASSERT_FALSE(radio::cat::spec::isSetOnly("RX"));
}

// Register test functions
extern "C" void run_cat_parser_utils_tests(void) {
    RUN_TEST(test_isValidCAT);
    RUN_TEST(test_getPrefix);
    RUN_TEST(test_getParameters);
    RUN_TEST(test_trimTrailing);
    RUN_TEST(test_sanitizeFrame_trailing_quirk);
    RUN_TEST(test_sanitizeFrame_no_quirk);
    RUN_TEST(test_sanitizeFrame_edge_cases);

    RUN_TEST(test_spec_every_format_example_validates);
    RUN_TEST(test_spec_read_forms_are_distinct_from_set_and_answer);
    RUN_TEST(test_spec_validate_rejects_wrong_width);
    RUN_TEST(test_spec_validate_rejects_out_of_range);
    RUN_TEST(test_spec_validate_rejects_wrong_type);
    RUN_TEST(test_spec_validate_rejects_wrong_kind_and_framing);
    RUN_TEST(test_spec_validate_accepts_spec_quirks);
    RUN_TEST(test_spec_lookups);
}
