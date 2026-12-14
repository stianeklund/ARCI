#include "ToneFunction.h"
#include "unity.h"

using radio::ToneFunction;

namespace {

void test_tone_function_from_if_p13()
{
    TEST_ASSERT_TRUE(radio::toneFunctionFromIf(0) == ToneFunction::Off);
    TEST_ASSERT_TRUE(radio::toneFunctionFromIf(1) == ToneFunction::Tone);
    TEST_ASSERT_TRUE(radio::toneFunctionFromIf(2) == ToneFunction::Ctcss);
    TEST_ASSERT_TRUE(radio::toneFunctionFromIf(3) == ToneFunction::CrossTone);
    TEST_ASSERT_FALSE(radio::toneFunctionFromIf(4).has_value());
    TEST_ASSERT_FALSE(radio::toneFunctionFromIf(-1).has_value());
}

// TO and CT only ever report their own spec values, whatever the function
void test_tone_function_to_and_ct_views()
{
    TEST_ASSERT_EQUAL_INT(0, radio::toValue(ToneFunction::Off));
    TEST_ASSERT_EQUAL_INT(1, radio::toValue(ToneFunction::Tone));
    TEST_ASSERT_EQUAL_INT(0, radio::toValue(ToneFunction::Ctcss));
    TEST_ASSERT_EQUAL_INT(0, radio::toValue(ToneFunction::CrossTone));

    TEST_ASSERT_EQUAL_INT(0, radio::ctValue(ToneFunction::Off));
    TEST_ASSERT_EQUAL_INT(0, radio::ctValue(ToneFunction::Tone));
    TEST_ASSERT_EQUAL_INT(1, radio::ctValue(ToneFunction::Ctcss));
    TEST_ASSERT_EQUAL_INT(2, radio::ctValue(ToneFunction::CrossTone));
}

void test_tone_function_apply_to()
{
    TEST_ASSERT_TRUE(radio::applyTo(ToneFunction::Ctcss, 1) == ToneFunction::Tone);
    TEST_ASSERT_TRUE(radio::applyTo(ToneFunction::Tone, 0) == ToneFunction::Off);
    TEST_ASSERT_TRUE_MESSAGE(radio::applyTo(ToneFunction::Ctcss, 0) == ToneFunction::Ctcss,
                             "TO0 must not turn CTCSS off");
    TEST_ASSERT_FALSE(radio::applyTo(ToneFunction::Off, 2).has_value());
}

void test_tone_function_apply_ct()
{
    TEST_ASSERT_TRUE(radio::applyCt(ToneFunction::Tone, 1) == ToneFunction::Ctcss);
    TEST_ASSERT_TRUE(radio::applyCt(ToneFunction::Tone, 2) == ToneFunction::CrossTone);
    TEST_ASSERT_TRUE(radio::applyCt(ToneFunction::Ctcss, 0) == ToneFunction::Off);
    TEST_ASSERT_TRUE(radio::applyCt(ToneFunction::CrossTone, 0) == ToneFunction::Off);
    TEST_ASSERT_TRUE_MESSAGE(radio::applyCt(ToneFunction::Tone, 0) == ToneFunction::Tone, "CT0 must not turn Tone off");
    TEST_ASSERT_FALSE(radio::applyCt(ToneFunction::Off, 3).has_value());
}

void test_tone_function_if_p14_selection()
{
    TEST_ASSERT_TRUE(radio::ifToneFrequency(ToneFunction::Off) == radio::IfToneFrequency::Tone);
    TEST_ASSERT_TRUE(radio::ifToneFrequency(ToneFunction::Tone) == radio::IfToneFrequency::Tone);
    TEST_ASSERT_TRUE(radio::ifToneFrequency(ToneFunction::Ctcss) == radio::IfToneFrequency::Ctcss);
    TEST_ASSERT_TRUE(radio::ifToneFrequency(ToneFunction::CrossTone) == radio::IfToneFrequency::Unspecified);
}

} // namespace

extern "C" void run_tone_function_tests(void)
{
    RUN_TEST(test_tone_function_from_if_p13);
    RUN_TEST(test_tone_function_to_and_ct_views);
    RUN_TEST(test_tone_function_apply_to);
    RUN_TEST(test_tone_function_apply_ct);
    RUN_TEST(test_tone_function_if_p14_selection);
}
