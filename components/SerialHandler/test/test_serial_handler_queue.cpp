#include "unity.h"
#include "test_hooks.h"
#include "../include/SerialHandler.h"
#include "../include/CatErrorScan.h"
#include "CatFrameAssembler.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <vector>
#include <string>
#include <cstring>

static const char* TAG = "test_serial_handler_queue";

namespace {
// Small capacity so over-length cases stay readable: frames of up to 8 bytes,
// ';' included.
using SmallAssembler = CatFrameAssembler<8>;

struct FrameLog {
    std::vector<std::string> frames;
    int overflows = 0;
};

void pushChunk(SmallAssembler& assembler, FrameLog& log, const char* chunk) {
    for (const char* p = chunk; *p != '\0'; ++p) {
        const CatFrameEvent event = assembler.push(static_cast<uint8_t>(*p),
            [&log](std::string_view frame) { log.frames.emplace_back(frame); });
        if (event == CatFrameEvent::Overflow) {
            log.overflows++;
        }
    }
}

void assertFrames(const FrameLog& log, std::initializer_list<const char*> expected) {
    TEST_ASSERT_EQUAL_size_t(expected.size(), log.frames.size());
    size_t i = 0;
    for (const char* frame : expected) {
        TEST_ASSERT_EQUAL_STRING(frame, log.frames[i++].c_str());
    }
}
} // namespace

extern "C" {

// Test SerialHandler queue capacity and timeout behavior
static SerialHandler* testHandler = nullptr;

void setUp_SerialHandlerQueue() {
    testHandler = new SerialHandler(UART_NUM_0);  // Use dummy UART port for testing
}

void tearDown_SerialHandlerQueue() {
    delete testHandler;
    testHandler = nullptr;
}

// Queue is a fixed-capacity ring; SerialHandler::QUEUE_CAPACITY is 64 (private, so
// the literal is used here). Enqueue more than capacity and confirm the ring caps
// at 64 by dropping the oldest frames.
static constexpr int QUEUE_CAPACITY = 64;

void test_queue_capacity_caps_at_64(void) {
    TEST_ASSERT_NOT_NULL(testHandler);

    // Enqueue more than capacity in a tight loop (all fresh, none expire).
    const int sent = QUEUE_CAPACITY + 20;
    for (int i = 0; i < sent; i++) {
        std::string msg = "FA" + std::to_string(i) + ";";
        testHandler->processReceivedData(
            reinterpret_cast<const uint8_t*>(msg.c_str()),
            msg.length()
        );
    }

    // Count how many messages are actually queued
    int messageCount = 0;
    while (testHandler->hasMessage()) {
        auto [status, message] = testHandler->getMessage();
        if (status == ESP_OK) {
            messageCount++;
        }
    }

    // Ring keeps at most QUEUE_CAPACITY (64), dropping the oldest on overflow.
    TEST_ASSERT_EQUAL(QUEUE_CAPACITY, messageCount);
    ESP_LOGI(TAG, "Queue capacity correctly capped at %d messages", messageCount);
}

// Overflow drops the OLDEST frame and is counted in QueueStats.overflowDrops.
void test_overflow_drops_counted_in_stats(void) {
    TEST_ASSERT_NOT_NULL(testHandler);

    // Clear any counters accumulated during setup.
    testHandler->resetQueueStats();

    const int overflow = 12;
    const int sent = QUEUE_CAPACITY + overflow;
    for (int i = 0; i < sent; i++) {
        std::string msg = "FA" + std::to_string(i) + ";";
        testHandler->processReceivedData(
            reinterpret_cast<const uint8_t*>(msg.c_str()),
            msg.length()
        );
    }

    const auto stats = testHandler->resetQueueStats();
    // Exactly `overflow` frames were dropped to make room; depth is capped at 64.
    TEST_ASSERT_EQUAL_UINT32(static_cast<uint32_t>(overflow), stats.overflowDrops);
    TEST_ASSERT_EQUAL(static_cast<size_t>(QUEUE_CAPACITY), stats.currentDepth);
    TEST_ASSERT_EQUAL_UINT32(static_cast<uint32_t>(QUEUE_CAPACITY), stats.highWatermark);
    ESP_LOGI(TAG, "Overflow drops correctly counted: %lu", (unsigned long)stats.overflowDrops);
}

// H1 regression: getMessageView() copies the frame into a per-instance scratch
// buffer, so the returned view must stay valid even after the producer overwrites
// the ring slot it originally occupied. The view is only invalidated by the NEXT
// getMessageView() call, not by further enqueues.
void test_view_survives_slot_overwrite(void) {
    TEST_ASSERT_NOT_NULL(testHandler);

    const std::string first = "FA14074000;";
    testHandler->processReceivedData(
        reinterpret_cast<const uint8_t*>(first.c_str()),
        first.length()
    );

    auto [status, view] = testHandler->getMessageView();
    TEST_ASSERT_EQUAL(ESP_OK, status);
    TEST_ASSERT_EQUAL(first.length(), view.length());
    TEST_ASSERT_EQUAL_STRING(first.c_str(), std::string(view).c_str());

    // Flood the ring with more than a full lap of fresh frames so the slot that
    // originally held `first` is definitely overwritten by the producer.
    for (int i = 0; i < QUEUE_CAPACITY + 20; i++) {
        std::string msg = "FB" + std::to_string(i) + ";";
        testHandler->processReceivedData(
            reinterpret_cast<const uint8_t*>(msg.c_str()),
            msg.length()
        );
    }

    // The held view must still reflect the original frame (copied into scratch).
    TEST_ASSERT_EQUAL(first.length(), view.length());
    TEST_ASSERT_EQUAL_STRING(first.c_str(), std::string(view).c_str());
    ESP_LOGI(TAG, "Held view survived slot overwrite: %s", std::string(view).c_str());
}

// Test that messages expire after timeout period
void test_message_timeout_expiry(void) {
    TEST_ASSERT_NOT_NULL(testHandler);
    
    // Add a message to the queue
    std::string testMsg = "FB14074000;";
    testHandler->processReceivedData(
        reinterpret_cast<const uint8_t*>(testMsg.c_str()), 
        testMsg.length()
    );
    
    // Verify message is queued
    TEST_ASSERT_TRUE(testHandler->hasMessage());
    
    // Wait for timeout period (1.5 seconds + margin)
    vTaskDelay(pdMS_TO_TICKS(1600));
    
    // Try to get message - should trigger clearExpiredMessages()
    auto [status, message] = testHandler->getMessage();
    
    // Message should have expired and been cleared
    TEST_ASSERT_EQUAL(ESP_FAIL, status);
    TEST_ASSERT_FALSE(testHandler->hasMessage());
    ESP_LOGI(TAG, "Message correctly expired after timeout");
}

// Test that fresh messages are not cleared
void test_fresh_messages_not_cleared(void) {
    TEST_ASSERT_NOT_NULL(testHandler);
    
    // Add a fresh message
    std::string testMsg = "IF00014074000000000000000000000030000000;";
    testHandler->processReceivedData(
        reinterpret_cast<const uint8_t*>(testMsg.c_str()), 
        testMsg.length()
    );
    
    // Small delay (much less than timeout)
    vTaskDelay(pdMS_TO_TICKS(100));
    
    // Message should still be available
    TEST_ASSERT_TRUE(testHandler->hasMessage());
    
    auto [status, message] = testHandler->getMessage();
    TEST_ASSERT_EQUAL(ESP_OK, status);
    TEST_ASSERT_EQUAL_STRING("IF00014074000000000000000000000030000000;", message.c_str());
    ESP_LOGI(TAG, "Fresh message correctly preserved: %s", message.c_str());
}

// Test mixed age messages - only old ones are cleared
void test_mixed_age_message_clearing(void) {
    TEST_ASSERT_NOT_NULL(testHandler);
    
    // Add an old message
    std::string oldMsg = "RM1;";
    testHandler->processReceivedData(
        reinterpret_cast<const uint8_t*>(oldMsg.c_str()), 
        oldMsg.length()
    );
    
    // Wait to make it stale
    vTaskDelay(pdMS_TO_TICKS(1600));
    
    // Add a fresh message
    std::string freshMsg = "SM0050;";
    testHandler->processReceivedData(
        reinterpret_cast<const uint8_t*>(freshMsg.c_str()), 
        freshMsg.length()
    );
    
    // Try to get messages - should clear old but keep fresh
    auto [status1, message1] = testHandler->getMessage();
    
    // Should get the fresh message (old one cleared automatically)
    TEST_ASSERT_EQUAL(ESP_OK, status1);
    TEST_ASSERT_EQUAL_STRING("SM0050;", message1.c_str());
    
    // No more messages should be available
    TEST_ASSERT_FALSE(testHandler->hasMessage());
    ESP_LOGI(TAG, "Old message cleared, fresh message preserved: %s", message1.c_str());
}

// Test that queue doesn't accumulate stale commands during high traffic
void test_high_traffic_queue_behavior(void) {
    TEST_ASSERT_NOT_NULL(testHandler);
    
    // Simulate rapid CAT command traffic
    std::vector<std::string> commands = {
        "FA14074000;", "FB14074000;", "SM0040;", "RM1;", "IF00014074000000000000000000000030000000;",
        "FA14075000;", "FB14075000;", "SM0045;", "RM2;", "IF00014075000000000000000000000030000000;",
        "FA14076000;", "FB14076000;", "SM0050;", "RM1;", "IF00014076000000000000000000000030000000;",
        "FA14077000;", "FB14077000;", "SM0055;", "RM2;", "IF00014077000000000000000000000030000000;"
    };
    
    // Rapidly add commands
    for (const auto& cmd : commands) {
        testHandler->processReceivedData(
            reinterpret_cast<const uint8_t*>(cmd.c_str()), 
            cmd.length()
        );
        vTaskDelay(pdMS_TO_TICKS(50));  // 50ms between commands
    }
    
    // Wait for some to expire
    vTaskDelay(pdMS_TO_TICKS(1600));
    
    // Add one more fresh command
    std::string finalCmd = "PS1;";
    testHandler->processReceivedData(
        reinterpret_cast<const uint8_t*>(finalCmd.c_str()), 
        finalCmd.length()
    );
    
    // Count remaining messages
    int remainingCount = 0;
    std::vector<std::string> remainingMessages;
    while (testHandler->hasMessage()) {
        auto [status, message] = testHandler->getMessage();
        if (status == ESP_OK) {
            remainingMessages.push_back(message);
            remainingCount++;
        }
    }
    
    // Should have fewer messages than we sent (old ones cleared)
    TEST_ASSERT_LESS_THAN(commands.size(), remainingCount);
    TEST_ASSERT_GREATER_THAN(0, remainingCount);
    
    // Last message should be the fresh one we added
    bool foundFreshMessage = false;
    for (const auto& msg : remainingMessages) {
        if (msg == finalCmd) {
            foundFreshMessage = true;
            break;
        }
    }
    TEST_ASSERT_TRUE(foundFreshMessage);
    
    ESP_LOGI(TAG, "High traffic test: %zu commands sent, %d remain after cleanup", 
             commands.size(), remainingCount);
}

// Fix 12 regression: a frame that overflows the 64-byte accumulator without a
// terminator in one chunk sets m_discardUntilTerminator, so every byte of the
// next chunk (the garbage remainder of that oversized frame) is skipped until
// the next ';' resyncs - it must never be parsed as a fresh, valid command.
void test_oversized_frame_suffix_not_parsed_as_command(void) {
    TEST_ASSERT_NOT_NULL(testHandler);

    // Overflow the accumulator: 64 bytes, no terminator in this chunk.
    const std::string overflow(SerialHandler::MAX_MESSAGE_LENGTH, 'A');
    testHandler->processReceivedData(
        reinterpret_cast<const uint8_t*>(overflow.c_str()),
        overflow.length()
    );
    TEST_ASSERT_FALSE(testHandler->hasMessage());

    // The garbage suffix of the discarded frame must not be parsed as TX1.
    const std::string suffix = "TX1;";
    testHandler->processReceivedData(
        reinterpret_cast<const uint8_t*>(suffix.c_str()),
        suffix.length()
    );
    TEST_ASSERT_FALSE(testHandler->hasMessage());

    // A real frame arriving after the discarding ';' must parse normally.
    const std::string realFrame = "FA00014074000;";
    testHandler->processReceivedData(
        reinterpret_cast<const uint8_t*>(realFrame.c_str()),
        realFrame.length()
    );
    TEST_ASSERT_TRUE(testHandler->hasMessage());
    auto [status, message] = testHandler->getMessage();
    TEST_ASSERT_EQUAL(ESP_OK, status);
    TEST_ASSERT_EQUAL_STRING(realFrame.c_str(), message.c_str());
    TEST_ASSERT_FALSE(testHandler->hasMessage());
    ESP_LOGI(TAG, "Oversized frame suffix correctly discarded, real frame preserved: %s", message.c_str());
}

static void feed(const char* s) {
    testHandler->processReceivedData(reinterpret_cast<const uint8_t*>(s), strlen(s));
}

// T4 regression: the driver dropped bytes mid-frame (UART_FIFO_OVF /
// UART_BUFFER_FULL). The partial "FA000140" must not splice onto the post-gap
// tail "71000;" into a frequency the radio never sent; the next whole frame
// after the gap must parse normally.
void test_rx_loss_mid_frame_does_not_splice(void) {
    TEST_ASSERT_NOT_NULL(testHandler);

    feed("FA000140");
    testHandler->markRxLoss();
    feed("71000;");
    TEST_ASSERT_FALSE(testHandler->hasMessage());

    feed("FA00014074000;");
    auto [status, message] = testHandler->getMessage();
    TEST_ASSERT_EQUAL(ESP_OK, status);
    TEST_ASSERT_EQUAL_STRING("FA00014074000;", message.c_str());
    TEST_ASSERT_FALSE(testHandler->hasMessage());
}

// The gap tail and the next frame often arrive in one chunk.
void test_rx_loss_tail_and_next_frame_in_one_chunk(void) {
    TEST_ASSERT_NOT_NULL(testHandler);

    feed("IF0001407");
    testHandler->markRxLoss();
    feed("0000000;FB00007074000;");

    auto [status, message] = testHandler->getMessage();
    TEST_ASSERT_EQUAL(ESP_OK, status);
    TEST_ASSERT_EQUAL_STRING("FB00007074000;", message.c_str());
    TEST_ASSERT_FALSE(testHandler->hasMessage());
}

// Bytes lost exactly on a frame boundary still leave the next byte's position
// unknown, so the first ';'-terminated run after the gap is dropped too. Frames
// queued before the gap are kept.
void test_rx_loss_on_boundary_drops_first_post_gap_frame(void) {
    TEST_ASSERT_NOT_NULL(testHandler);

    feed("FA00014074000;");
    testHandler->markRxLoss();
    feed("SM00007;FB00007074000;");

    auto [s1, m1] = testHandler->getMessage();
    TEST_ASSERT_EQUAL(ESP_OK, s1);
    TEST_ASSERT_EQUAL_STRING("FA00014074000;", m1.c_str());
    auto [s2, m2] = testHandler->getMessage();
    TEST_ASSERT_EQUAL(ESP_OK, s2);
    TEST_ASSERT_EQUAL_STRING("FB00007074000;", m2.c_str());
    TEST_ASSERT_FALSE(testHandler->hasMessage());
}

// ---- CatFrameAssembler: the one framing rule shared by UART, USB CDC and TCP ----

// A frame split across chunks is emitted once, when its ';' arrives.
void test_assembler_joins_split_frame(void) {
    SmallAssembler assembler;
    FrameLog log;
    pushChunk(assembler, log, "FA0");
    pushChunk(assembler, log, "01");
    TEST_ASSERT_FALSE(assembler.atFrameStart());
    pushChunk(assembler, log, "4;");
    assertFrames(log, {"FA0014;"});
    TEST_ASSERT_TRUE(assembler.atFrameStart());
}

// Several frames in one chunk come out in order; a bare ';' is a frame too
// (the transport decides what to do with it).
void test_assembler_splits_multiple_frames_per_chunk(void) {
    SmallAssembler assembler;
    FrameLog log;
    pushChunk(assembler, log, "SM0;;E;?;TO;FA");
    assertFrames(log, {"SM0;", ";", "E;", "?;", "TO;"});
    pushChunk(assembler, log, "1;");
    assertFrames(log, {"SM0;", ";", "E;", "?;", "TO;", "FA1;"});
    TEST_ASSERT_EQUAL(0, log.overflows);
}

// feed() is push() over a chunk.
void test_assembler_feed_emits_each_frame(void) {
    SmallAssembler assembler;
    std::vector<std::string> frames;
    const char* chunk = "AI2;PS1;F";
    assembler.feed(reinterpret_cast<const uint8_t*>(chunk), strlen(chunk),
                   [&frames](std::string_view frame) { frames.emplace_back(frame); });
    TEST_ASSERT_EQUAL_size_t(2, frames.size());
    TEST_ASSERT_EQUAL_STRING("AI2;", frames[0].c_str());
    TEST_ASSERT_EQUAL_STRING("PS1;", frames[1].c_str());
}

// Exactly N bytes (';' included) fits; N+1 is over-length and dropped whole,
// and the stream is back on a boundary right after its ';'.
void test_assembler_capacity_boundary(void) {
    SmallAssembler assembler;
    FrameLog log;
    pushChunk(assembler, log, "FA12345;");      // 8 bytes: fits
    pushChunk(assembler, log, "FA123456;");     // 9 bytes: ';' is the 9th byte
    pushChunk(assembler, log, "PS1;");
    assertFrames(log, {"FA12345;", "PS1;"});
    TEST_ASSERT_EQUAL(1, log.overflows);
}

// An over-length frame is discarded through its ';', even when the rest of it
// arrives in later chunks: its tail is never parsed as a fresh command.
void test_assembler_overflow_discards_through_next_terminator(void) {
    SmallAssembler assembler;
    FrameLog log;
    pushChunk(assembler, log, "FA0001407");     // 9 bytes, no ';'
    TEST_ASSERT_EQUAL(1, log.overflows);
    TEST_ASSERT_FALSE(assembler.atFrameStart());
    pushChunk(assembler, log, "4000TX1;");      // tail of the broken frame
    pushChunk(assembler, log, "FB1;");
    assertFrames(log, {"FB1;"});
    TEST_ASSERT_EQUAL(1, log.overflows);
}

// Input loss mid-frame: bytes either side of the gap never splice.
void test_assembler_rx_loss_mid_frame(void) {
    CatFrameAssembler<64> assembler;
    std::vector<std::string> frames;
    const auto sink = [&frames](std::string_view frame) { frames.emplace_back(frame); };
    const char* before = "FA000140";
    const char* after = "71000;FA00014074000;";
    assembler.feed(reinterpret_cast<const uint8_t*>(before), strlen(before), sink);
    assembler.markRxLoss();
    assembler.feed(reinterpret_cast<const uint8_t*>(after), strlen(after), sink);
    TEST_ASSERT_EQUAL_size_t(1, frames.size());
    TEST_ASSERT_EQUAL_STRING("FA00014074000;", frames[0].c_str());
}

// Input loss on a frame boundary: the next byte's position is unknown, so the
// first ';'-terminated run after the gap is dropped as well.
void test_assembler_rx_loss_on_boundary(void) {
    SmallAssembler assembler;
    FrameLog log;
    pushChunk(assembler, log, "FA1;");
    assembler.markRxLoss();
    TEST_ASSERT_FALSE(assembler.atFrameStart());
    pushChunk(assembler, log, "SM0;FB2;");
    assertFrames(log, {"FA1;", "FB2;"});
    TEST_ASSERT_EQUAL(0, log.overflows);
}

// reset() forgets a partial frame and any discard in progress.
void test_assembler_reset_forgets_partial_and_discard(void) {
    SmallAssembler assembler;
    FrameLog log;
    pushChunk(assembler, log, "FA12");
    assembler.reset();
    pushChunk(assembler, log, "PS1;");
    assembler.markRxLoss();
    assembler.reset();
    TEST_ASSERT_TRUE(assembler.atFrameStart());
    pushChunk(assembler, log, "AI0;");
    assertFrames(log, {"PS1;", "AI0;"});
}

// ---- SerialHandler framing on top of the assembler ----

// A frame of exactly MAX_MESSAGE_LENGTH bytes is queued; one byte more is
// discarded through its ';' and the next frame parses normally.
void test_uart_frame_length_limit(void) {
    TEST_ASSERT_NOT_NULL(testHandler);

    const std::string maxFrame = "FA" + std::string(SerialHandler::MAX_MESSAGE_LENGTH - 3, '0') + ";";
    const std::string overFrame = "FA" + std::string(SerialHandler::MAX_MESSAGE_LENGTH - 2, '0') + ";";
    feed(maxFrame.c_str());
    feed(overFrame.c_str());
    feed("PS1;");

    auto [s1, m1] = testHandler->getMessage();
    TEST_ASSERT_EQUAL(ESP_OK, s1);
    TEST_ASSERT_EQUAL_STRING(maxFrame.c_str(), m1.c_str());
    auto [s2, m2] = testHandler->getMessage();
    TEST_ASSERT_EQUAL(ESP_OK, s2);
    TEST_ASSERT_EQUAL_STRING("PS1;", m2.c_str());
    TEST_ASSERT_FALSE(testHandler->hasMessage());
}

// Control characters are dropped before framing, inside a frame too; a bare
// ';' is not queued.
void test_uart_strips_control_chars_and_bare_terminator(void) {
    TEST_ASSERT_NOT_NULL(testHandler);

    feed("FA1;\r\nF\rB2;;");

    auto [s1, m1] = testHandler->getMessage();
    TEST_ASSERT_EQUAL(ESP_OK, s1);
    TEST_ASSERT_EQUAL_STRING("FA1;", m1.c_str());
    auto [s2, m2] = testHandler->getMessage();
    TEST_ASSERT_EQUAL(ESP_OK, s2);
    TEST_ASSERT_EQUAL_STRING("FB2;", m2.c_str());
    TEST_ASSERT_FALSE(testHandler->hasMessage());
}

// Bare error replies are queued as frames; a fragment with no command start is
// dropped, and leading junk before a command or error reply is cut off.
void test_uart_error_frames_and_fragments(void) {
    TEST_ASSERT_NOT_NULL(testHandler);

    feed("E;O;?;006;SM00007;12E;TO;");

    const char* expected[] = {"E;", "O;", "?;", "SM00007;", "E;", "TO;"};
    for (const char* frame : expected) {
        auto [status, message] = testHandler->getMessage();
        TEST_ASSERT_EQUAL(ESP_OK, status);
        TEST_ASSERT_EQUAL_STRING(frame, message.c_str());
    }
    TEST_ASSERT_FALSE(testHandler->hasMessage());
}

// A gap reported between "T" and "O;" must not queue the tail as a frame.
void test_uart_rx_loss_before_error_tail(void) {
    TEST_ASSERT_NOT_NULL(testHandler);

    feed("FA1;T");
    testHandler->markRxLoss();
    feed("O;PS1;");

    auto [s1, m1] = testHandler->getMessage();
    TEST_ASSERT_EQUAL(ESP_OK, s1);
    TEST_ASSERT_EQUAL_STRING("FA1;", m1.c_str());
    auto [s2, m2] = testHandler->getMessage();
    TEST_ASSERT_EQUAL(ESP_OK, s2);
    TEST_ASSERT_EQUAL_STRING("PS1;", m2.c_str());
    TEST_ASSERT_FALSE(testHandler->hasMessage());
}

static CatErrorScan scanCat(const char* s, uint8_t prevByte = ';') {
    return scanCatErrorFrames(reinterpret_cast<const uint8_t*>(s), strlen(s), prevByte);
}

static void assertCatScan(const char* s, bool eo, bool question, uint8_t prevByte = ';') {
    const CatErrorScan r = scanCat(s, prevByte);
    TEST_ASSERT_EQUAL_MESSAGE(eo, r.eoError, s);
    TEST_ASSERT_EQUAL_MESSAGE(question, r.questionError, s);
}

// Bare Kenwood error replies are detected.
void test_cat_error_scan_bare_error_frames(void) {
    assertCatScan("E;", true, false);
    assertCatScan("O;", true, false);
    assertCatScan("?;", false, true);
    assertCatScan("FA00014070000;E;", true, false);
    assertCatScan("\nO;", true, false);
}

// Legitimate frames ending in E/O before ';' (e.g. TO;) are not errors.
void test_cat_error_scan_ignores_frames_ending_in_e_or_o(void) {
    assertCatScan("TO;", false, false);
    assertCatScan("FA00014070000;TO;", false, false);
    assertCatScan("TO;\r\n", false, false);
    assertCatScan("", false, false);
    assertCatScan("E", false, false);
    assertCatScan(";", false, false);
}

// The previous chunk's last byte decides whether index 0 starts a frame.
void test_cat_error_scan_uses_previous_chunk_byte(void) {
    assertCatScan("O;", false, false, 'T');
    assertCatScan("O;", true, false, '\n');
    assertCatScan("E;", true, false, ';');
}

// Unity's global setUp()/tearDown() are no-ops here, so each test explicitly
// brackets itself with the queue fixture to get a fresh handler + empty queue.
#define RUN_QUEUE_TEST(fn) \
    do { setUp_SerialHandlerQueue(); RUN_TEST(fn); tearDown_SerialHandlerQueue(); } while (0)

void run_serial_handler_queue_tests(void) {
    RUN_QUEUE_TEST(test_queue_capacity_caps_at_64);
    RUN_QUEUE_TEST(test_overflow_drops_counted_in_stats);
    RUN_QUEUE_TEST(test_view_survives_slot_overwrite);
    RUN_QUEUE_TEST(test_message_timeout_expiry);
    RUN_QUEUE_TEST(test_fresh_messages_not_cleared);
    RUN_QUEUE_TEST(test_mixed_age_message_clearing);
    RUN_QUEUE_TEST(test_high_traffic_queue_behavior);
    RUN_QUEUE_TEST(test_oversized_frame_suffix_not_parsed_as_command);
    RUN_QUEUE_TEST(test_rx_loss_mid_frame_does_not_splice);
    RUN_QUEUE_TEST(test_rx_loss_tail_and_next_frame_in_one_chunk);
    RUN_QUEUE_TEST(test_rx_loss_on_boundary_drops_first_post_gap_frame);
    RUN_TEST(test_assembler_joins_split_frame);
    RUN_TEST(test_assembler_splits_multiple_frames_per_chunk);
    RUN_TEST(test_assembler_feed_emits_each_frame);
    RUN_TEST(test_assembler_capacity_boundary);
    RUN_TEST(test_assembler_overflow_discards_through_next_terminator);
    RUN_TEST(test_assembler_rx_loss_mid_frame);
    RUN_TEST(test_assembler_rx_loss_on_boundary);
    RUN_TEST(test_assembler_reset_forgets_partial_and_discard);
    RUN_QUEUE_TEST(test_uart_frame_length_limit);
    RUN_QUEUE_TEST(test_uart_strips_control_chars_and_bare_terminator);
    RUN_QUEUE_TEST(test_uart_error_frames_and_fragments);
    RUN_QUEUE_TEST(test_uart_rx_loss_before_error_tail);
    RUN_TEST(test_cat_error_scan_bare_error_frames);
    RUN_TEST(test_cat_error_scan_ignores_frames_ending_in_e_or_o);
    RUN_TEST(test_cat_error_scan_uses_previous_chunk_byte);
}

} // extern "C"