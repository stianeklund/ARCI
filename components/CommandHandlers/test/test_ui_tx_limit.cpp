#include "CATHandler.h"
#include "RadioManager.h"
#include "unity.h"
#include "../../SerialHandler/mock/include/MockSerialHandler.h"
#include <memory>

using radio::CATHandler;
using radio::CommandSource;
using radio::RadioManager;

// UITL: the TX time limit, set by the display (UITLnnn;) and asked by anyone (UITL;).

namespace {

struct LimitFixture {
    LimitFixture()
        : radioSerial(std::make_unique<MockSerialHandler>()), usbSerial(std::make_unique<MockSerialHandler>()),
          display(std::make_unique<MockSerialHandler>()), rm(std::make_unique<RadioManager>(*radioSerial, *usbSerial)),
          displayCat(std::make_unique<CATHandler>(rm->getCommandDispatcher(), *rm, *radioSerial, rm->displayChannel(),
                                                  CommandSource::Display))
    {
        rm->getState().powerOn.store(true);
        rm->setDisplaySerial(display.get());
        clearSent(); // Only what a test's own frame causes is of interest
    }
    ~LimitFixture() { rm->setDisplaySerial(nullptr); }

    uint32_t limit() const { return rm->getState().transmitOwnership.commandedLimitSeconds(); }
    void clearSent()
    {
        radioSerial->clearSentMessages();
        usbSerial->clearSentMessages();
        display->clearSentMessages();
    }

    std::unique_ptr<MockSerialHandler> radioSerial;
    std::unique_ptr<MockSerialHandler> usbSerial;
    std::unique_ptr<MockSerialHandler> display;
    std::unique_ptr<RadioManager> rm;
    std::unique_ptr<CATHandler> displayCat;
};

void test_uitl_query_answers_the_default()
{
    LimitFixture f;
    f.displayCat->parseMessage("UITL;");
    TEST_ASSERT_EQUAL(1, f.display->sentMessages.size());
    TEST_ASSERT_EQUAL_STRING("UITL030;", f.display->sentMessages.back().c_str());
    TEST_ASSERT_TRUE(f.radioSerial->sentMessages.empty());
}

void test_uitl_set_from_display()
{
    LimitFixture f;
    f.displayCat->parseMessage("UITL180;");
    TEST_ASSERT_EQUAL_UINT32(180, f.limit());
    TEST_ASSERT_EQUAL(1, f.display->sentMessages.size());
    TEST_ASSERT_EQUAL_STRING("UITL180;", f.display->sentMessages.back().c_str());
    TEST_ASSERT_TRUE(f.radioSerial->sentMessages.empty());
    TEST_ASSERT_TRUE(f.usbSerial->sentMessages.empty());

    f.displayCat->parseMessage("UITL600;");
    TEST_ASSERT_EQUAL_UINT32(600, f.limit());
    f.displayCat->parseMessage("UITL030;");
    TEST_ASSERT_EQUAL_UINT32(30, f.limit());
}

void test_uitl_set_refused_from_usb()
{
    LimitFixture f;
    f.rm->getLocalCATHandler().parseMessage("UITL600;");
    TEST_ASSERT_EQUAL_UINT32(30, f.limit());
    TEST_ASSERT_EQUAL(1, f.usbSerial->sentMessages.size());
    TEST_ASSERT_EQUAL_STRING("?;", f.usbSerial->sentMessages.back().c_str());
    TEST_ASSERT_TRUE_MESSAGE(f.display->sentMessages.empty(), "a refused set is not mirrored to the display");
    TEST_ASSERT_TRUE(f.radioSerial->sentMessages.empty());
}

void test_uitl_query_from_usb_answers_usb()
{
    LimitFixture f;
    f.displayCat->parseMessage("UITL240;");
    f.clearSent();

    f.rm->getLocalCATHandler().parseMessage("UITL;");
    TEST_ASSERT_EQUAL(1, f.usbSerial->sentMessages.size());
    TEST_ASSERT_EQUAL_STRING("UITL240;", f.usbSerial->sentMessages.back().c_str());
    TEST_ASSERT_TRUE(f.display->sentMessages.empty());
    TEST_ASSERT_TRUE(f.radioSerial->sentMessages.empty());
}

void test_uitl_rejects_malformed_and_out_of_range()
{
    LimitFixture f;
    f.displayCat->parseMessage("UITL120;");
    for (const char *frame : {"UITL029;", "UITL000;", "UITL601;", "UITL999;", "UITL60;", "UITL0060;", "UITL+60;",
                              "UITL-60;", "UITL 60;", "UITL6a0;", "UITLabc;"}) {
        f.clearSent();
        f.displayCat->parseMessage(frame);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(120, f.limit(), frame);
        for (const auto &sent : f.display->sentMessages) {
            TEST_ASSERT_EQUAL_STRING_MESSAGE("?;", sent.c_str(), frame);
        }
        TEST_ASSERT_TRUE_MESSAGE(f.radioSerial->sentMessages.empty(), frame);
    }
}

} // namespace

extern "C" void run_ui_tx_limit_tests(void)
{
    RUN_TEST(test_uitl_query_answers_the_default);
    RUN_TEST(test_uitl_set_from_display);
    RUN_TEST(test_uitl_set_refused_from_usb);
    RUN_TEST(test_uitl_query_from_usb_answers_usb);
    RUN_TEST(test_uitl_rejects_malformed_and_out_of_range);
}
