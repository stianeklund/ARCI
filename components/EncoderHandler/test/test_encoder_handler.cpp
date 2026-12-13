// test_encoder_handler.cpp

#include "../include/EncoderHandler.h"
#include "../../RadioCore/include/RadioManager.h"
#include "../../SimpleQuadratureEncoder/include/QuadratureDetentFilter.h"
#include "freertos/FreeRTOS.h"
#include <memory>
#include <stdio.h>
#include <string.h>

#include "../../SerialHandler/mock/include/MockSerialHandler.h"
#include "../../../components/unity/unity/src/unity.h"
#include "test_hooks.h"

// **************************************************************
// Hardware Stubs and Global Variables for Testing
// **************************************************************

// Test variables - simplified since we're not simulating GPIO interrupts

#define UART_OUTPUT_BUFFER_SIZE 256
static char uart_output_buffer[UART_OUTPUT_BUFFER_SIZE];
static size_t uart_output_index = 0;

extern "C" {
    // Helper functions for test output - these don't conflict with ESP-IDF
    void reset_uart_buffer(void) {
        uart_output_index = 0;
        uart_output_buffer[0] = '\0';
    }

    const char *get_uart_output(void) {
        return uart_output_buffer;
    }
}

// **************************************************************
// TestEncoderHandler Class (Derived from EncoderHandler)
// **************************************************************

class TestEncoderHandler : public EncoderHandler {
public:
    static std::unique_ptr<MockSerialHandler> mockRadioSerial;
    static std::unique_ptr<MockSerialHandler> mockUsbSerial;
    static std::unique_ptr<radio::RadioManager> mockRadioManager;

    TestEncoderHandler(const gpio_num_t pinA, const gpio_num_t pinB)
        : EncoderHandler(pinA, pinB, mockRadioManager.get()) {
    }

    // Test the public interface only - no private access needed
    bool testIsTuning() const {
        return isTuning();
    }
};

// **************************************************************
// Static member definitions
// **************************************************************
std::unique_ptr<MockSerialHandler> TestEncoderHandler::mockRadioSerial;
std::unique_ptr<MockSerialHandler> TestEncoderHandler::mockUsbSerial;
std::unique_ptr<radio::RadioManager> TestEncoderHandler::mockRadioManager;

// **************************************************************
// Global Objects and Setup/Teardown Functions
// **************************************************************

static std::unique_ptr<TestEncoderHandler> encoderHandler;
static bool gpio_isr_service_installed = false;

void encoderHandlerSetUp(void) {
    // Install GPIO ISR service only once for all tests
    if (!gpio_isr_service_installed) {
        esp_err_t install_err = gpio_install_isr_service(0);
        if (install_err == ESP_OK || install_err == ESP_ERR_INVALID_STATE) {
            gpio_isr_service_installed = true;
        } else {
            ESP_LOGE("TEST", "Failed to install ISR service: %s", esp_err_to_name(install_err));
        }
    }

    // Create fresh mock serial handlers
    TestEncoderHandler::mockRadioSerial = std::make_unique<MockSerialHandler>();
    TestEncoderHandler::mockUsbSerial = std::make_unique<MockSerialHandler>();

    // Initialize mock RadioManager object
    TestEncoderHandler::mockRadioManager = std::make_unique<radio::RadioManager>(
        *TestEncoderHandler::mockRadioSerial,
        *TestEncoderHandler::mockUsbSerial
    );

    // Create an instance of TestEncoderHandler
    encoderHandler = std::make_unique<TestEncoderHandler>(GPIO_NUM_0, GPIO_NUM_1);
    // A leaked PCNT unit from an earlier test shows up here as ESP_ERR_NOT_FOUND.
    TEST_ASSERT_EQUAL(ESP_OK, encoderHandler->setup());
}

void encoderHandlerTearDown(void) {
    encoderHandler.reset();
    TestEncoderHandler::mockRadioManager.reset();
    // Give FreeRTOS IDLE task time to clean up deleted tasks
    vTaskDelay(pdMS_TO_TICKS(1100));
    TestEncoderHandler::mockRadioSerial.reset();
    TestEncoderHandler::mockUsbSerial.reset();
    reset_uart_buffer();
}

// **************************************************************
// Unit Test Cases
// **************************************************************

// Test 1: Basic setup and teardown test
void test_encoder_setup(void) {
    encoderHandlerSetUp();
    // Verify encoder was created and setup completed without crash
    TEST_ASSERT_NOT_NULL(encoderHandler.get());
    // Verify initial tuning state
    TEST_ASSERT_FALSE(encoderHandler->testIsTuning());
    encoderHandlerTearDown();
}

// Test 2: Test task execution with no position changes
void test_encoder_task_no_change(void) {
    encoderHandlerSetUp();
    // Call task when no encoder movement has occurred
    encoderHandler->task(false);
    // Should complete without crash and tuning should be false
    TEST_ASSERT_FALSE(encoderHandler->testIsTuning());
    encoderHandlerTearDown();
}

// Test 3: Test multiple task calls
void test_encoder_multiple_tasks(void) {
    encoderHandlerSetUp();
    // Call task multiple times to verify stability
    encoderHandler->task(false);
    encoderHandler->task(false);
    encoderHandler->task(false);
    // Should complete without crash
    TEST_ASSERT_FALSE(encoderHandler->testIsTuning());
    encoderHandlerTearDown();
}

// Test 4: Test repeated task calls for stability
void test_encoder_repeated_calls(void) {
    encoderHandlerSetUp();
    
    // Call task repeatedly to test stability
    for (int i = 0; i < 10; i++) {
        encoderHandler->task(false);
    }
    
    // Should complete without crash
    TEST_ASSERT_FALSE(encoderHandler->testIsTuning());
    encoderHandlerTearDown();
}

// Test 5: Test tuning state
void test_encoder_tuning_state(void) {
    encoderHandlerSetUp();
    // Initially should not be tuning
    TEST_ASSERT_FALSE(encoderHandler->testIsTuning());
    
    // Call task - should still not be tuning when no movement
    encoderHandler->task(false);
    TEST_ASSERT_FALSE(encoderHandler->testIsTuning());
    
    encoderHandlerTearDown();
}

// **************************************************************
// quadrature::DetentFilter (SimpleQuadratureEncoder multi-knob filter, I2a)
//
// CW Gray sequence 00 -> 10 -> 11 -> 01 -> 00 (states 0, 2, 3, 1); two
// transitions per detent. Times in microseconds.
// **************************************************************

static constexpr quadrature::DetentFilter::Config kKnobFilter{
    .minTransitionUs = 500,
    .burstThreshold = 3,
    .burstWindowUs = 10000,
    .detentThreshold = 2,
};

struct FilterEdge {
    uint8_t state;
    uint64_t timeUs;
    bool lockedOut;
};

template <size_t N>
static int feedEdges(quadrature::DetentFilter &filter, const FilterEdge (&edges)[N]) {
    int detents = 0;
    for (const auto &edge : edges) {
        detents += filter.step(edge.state, edge.timeUs, edge.lockedOut).detents;
    }
    return detents;
}

void test_detent_filter_counts_clean_rotation(void) {
    quadrature::DetentFilter cw(kKnobFilter, 0);
    const FilterEdge cwEdges[] = {{2, 1000, false}, {3, 2000, false}, {1, 3000, false}, {0, 4000, false}};
    TEST_ASSERT_EQUAL_INT(2, feedEdges(cw, cwEdges));

    quadrature::DetentFilter ccw(kKnobFilter, 0);
    const FilterEdge ccwEdges[] = {{1, 1000, false}, {3, 2000, false}, {2, 3000, false}, {0, 4000, false}};
    TEST_ASSERT_EQUAL_INT(-2, feedEdges(ccw, ccwEdges));
}

// Old code stored the rate-limited glitch state, so the glitch's return edge was
// counted as a reverse step and the knob lost a transition (count drift).
void test_detent_filter_rate_limited_glitch_cancels(void) {
    quadrature::DetentFilter filter(kKnobFilter, 0);
    const FilterEdge edges[] = {
        {2, 1000, false},  // real CW step
        {3, 1200, false},  // glitch 200 us later: rejected, accepted state stays 2
        {2, 1900, false},  // glitch returns: no change
        {3, 3000, false},  // real CW steps continue
        {1, 4000, false},
        {0, 5000, false},
    };
    TEST_ASSERT_EQUAL_INT(2, feedEdges(filter, edges));
    TEST_ASSERT_EQUAL_UINT8(0, filter.state());
}

// Old code stored the burst-rejected state, so the burst's next edge was counted
// as a fresh same-direction step: a spurious detent from a knob at rest.
void test_detent_filter_emi_burst_on_idle_knob_reports_nothing(void) {
    quadrature::DetentFilter filter(kKnobFilter, 0);
    const FilterEdge edges[] = {
        {2, 10000, false}, {0, 11000, false}, {2, 12000, false},  // accepted alternations
        {0, 13000, false},                                         // 3rd reversal: rejected
        {2, 14000, false}, {0, 15000, false},                      // burst continues
    };
    TEST_ASSERT_EQUAL_INT(0, feedEdges(filter, edges));
}

// After a burst the filter must not stay stuck rejecting one direction.
void test_detent_filter_burst_ends_after_quiet_gap(void) {
    quadrature::DetentFilter filter(kKnobFilter, 0);
    const FilterEdge burst[] = {{2, 1000, false}, {0, 2000, false}, {2, 3000, false}, {0, 4000, false}};
    TEST_ASSERT_EQUAL_INT(0, feedEdges(filter, burst));

    // User turns CCW two detents, well after the burst.
    const FilterEdge ccw[] = {
        {1, 30000, false}, {3, 31000, false}, {2, 32000, false}, {0, 33000, false},
        {1, 34000, false}, {3, 35000, false}, {2, 36000, false}, {0, 37000, false},
    };
    TEST_ASSERT_LESS_THAN_INT(0, feedEdges(filter, ccw));
}

// Sustained chatter on one pin (an edge every 1 ms: slower than the rate limit, inside
// the burst window). Once the burst rejects, the accepted state must hold for as long
// as the chatter lasts. Old code wrapped the uint8_t reversal count after 256
// reversals and let transitions through again.
void test_detent_filter_sustained_chatter_stays_rejected(void) {
    quadrature::DetentFilter filter(kKnobFilter, 0);
    const FilterEdge start[] = {{2, 1000, false}, {0, 2000, false}, {2, 3000, false}, {0, 4000, false}};
    TEST_ASSERT_EQUAL_INT(0, feedEdges(filter, start));
    const uint8_t heldState = filter.state();

    int detents = 0;
    for (uint32_t n = 0; n < 1200; ++n) {
        const uint8_t pins = (n % 2 == 0) ? 2 : 0;
        detents += filter.step(pins, 5000 + n * 1000ULL, false).detents;
        TEST_ASSERT_EQUAL_UINT8(heldState, filter.state());
    }
    TEST_ASSERT_EQUAL_INT(0, detents);
}

// Old code skipped the state update during the switch lockout, so the first edge
// after it decoded from a stale state (wrong direction).
void test_detent_filter_follows_pins_during_lockout(void) {
    quadrature::DetentFilter filter(kKnobFilter, 0);
    const auto locked = filter.step(2, 1000, true);
    TEST_ASSERT_TRUE(locked.rejected);
    TEST_ASSERT_EQUAL_INT8(0, locked.detents);
    filter.step(3, 2000, true);
    TEST_ASSERT_EQUAL_UINT8(3, filter.state());

    const FilterEdge afterLockout[] = {{1, 3000, false}, {0, 4000, false}};
    TEST_ASSERT_EQUAL_INT(1, feedEdges(filter, afterLockout));
}

void test_detent_filter_resyncs_on_missed_edge(void) {
    quadrature::DetentFilter filter(kKnobFilter, 0);
    const FilterEdge edges[] = {{3, 1000, false}, {1, 2000, false}, {0, 3000, false}};
    TEST_ASSERT_EQUAL_INT(1, feedEdges(filter, edges));
}

// The S3 has 4 PCNT units; more set-up/destroy cycles than that only succeed
// if the destructor gives the unit and its channels back.
void test_encoder_releases_pcnt_on_destroy(void) {
    TestEncoderHandler::mockRadioSerial = std::make_unique<MockSerialHandler>();
    TestEncoderHandler::mockUsbSerial = std::make_unique<MockSerialHandler>();
    TestEncoderHandler::mockRadioManager = std::make_unique<radio::RadioManager>(
        *TestEncoderHandler::mockRadioSerial, *TestEncoderHandler::mockUsbSerial);

    for (int cycle = 0; cycle < 6; ++cycle) {
        TestEncoderHandler handler(GPIO_NUM_0, GPIO_NUM_1);
        TEST_ASSERT_EQUAL_MESSAGE(ESP_OK, handler.setup(), "PCNT unit not released by previous instance");
    }
    encoderHandlerTearDown();
}

void test_encoder_setup_twice_rejected(void) {
    encoderHandlerSetUp();
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_STATE, encoderHandler->setup());
    encoderHandlerTearDown();
}

void test_encoder_setup_without_radio_manager_rejected(void) {
    EncoderHandler handler(GPIO_NUM_0, GPIO_NUM_1, nullptr);
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, handler.setup());
}

// Destroying a running handler must join the task, not leave it on freed memory.
void test_encoder_destroy_while_running(void) {
    encoderHandlerSetUp();
    encoderHandler->start();
    vTaskDelay(pdMS_TO_TICKS(120)); // a few 50 ms wake cycles
    encoderHandler->stop();
    encoderHandler->start(); // restart after a join must work
    vTaskDelay(pdMS_TO_TICKS(60));
    encoderHandlerTearDown(); // destructor stops the running task
}

// **************************************************************
// Run EncoderHandler Tests
// **************************************************************

extern "C" void run_encoder_handler_tests(void) {
    RUN_TEST(test_encoder_setup);
    RUN_TEST(test_encoder_task_no_change);
    RUN_TEST(test_encoder_multiple_tasks);
    RUN_TEST(test_encoder_repeated_calls);
    RUN_TEST(test_encoder_tuning_state);
    RUN_TEST(test_encoder_releases_pcnt_on_destroy);
    RUN_TEST(test_encoder_setup_twice_rejected);
    RUN_TEST(test_encoder_setup_without_radio_manager_rejected);
    RUN_TEST(test_encoder_destroy_while_running);

    RUN_TEST(test_detent_filter_counts_clean_rotation);
    RUN_TEST(test_detent_filter_rate_limited_glitch_cancels);
    RUN_TEST(test_detent_filter_emi_burst_on_idle_knob_reports_nothing);
    RUN_TEST(test_detent_filter_burst_ends_after_quiet_gap);
    RUN_TEST(test_detent_filter_sustained_chatter_stays_rejected);
    RUN_TEST(test_detent_filter_follows_pins_during_lockout);
    RUN_TEST(test_detent_filter_resyncs_on_missed_edge);
}
