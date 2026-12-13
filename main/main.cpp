#include "../components/CommandHandlers/include/InterfaceSystemCommandHandler.h"
#include "../include/pin_definitions.h"
#include "ADCHandler.h"
#include "ButtonHandler.h"
#include "CATHandler.h"
#include "CdcSerialHandler.h"
#include "Diagnostics.h"
#include "DisplayLatencyProfiler.h"
#include "EncoderHandler.h"
#include "MultiEncoderHandler.h"
#include "NvsManager.h"
#include "PacedRadioChannel.h"
#include "PCF8575Handler.h"
#include "RadioMacroManager.h"
#include "RadioManager.h"
#include "SerialHandler.h"
#include "TCA8418Handler.h"
#include "TCA9548Handler.h"
#include "UsbCdc.h"
#if CONFIG_SOC_WIFI_SUPPORTED
#include "WiFiManager.h"
#endif
#include "TcpCatBridge.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include <algorithm>
#include <cstdlib>
#include <string>
#include <string_view>
#include "../components/CommandHandlers/include/BaseCommandHandler.h"
#include "driver/uart.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "led_strip.h"

static constexpr auto TAG = "ARCI";

// Button Test Mode - Set to true to enable keycode diagnostic mode
// In this mode, only button key codes are logged without any other functionality
static constexpr bool BUTTON_TEST_MODE = false;

// WS2812 RGB LED configuration
static constexpr size_t LED_STRIP_LED_COUNT = 1; // Only 1 LED on DevKit
led_strip_handle_t led_strip_handle = nullptr;

// --- Threading and Synchronization ---
// Semaphores for event-driven wakeups for each task
static SemaphoreHandle_t g_usbMessageReadySem = nullptr;
static SemaphoreHandle_t g_usb2MessageReadySem = nullptr; // Second CDC instance
static SemaphoreHandle_t g_radioMessageReadySem = nullptr;
static SemaphoreHandle_t g_displayMessageReadySem = nullptr;

// Task handles
static TaskHandle_t g_usbTaskHandle = nullptr;
static TaskHandle_t g_usb2TaskHandle = nullptr; // Second CDC instance
static TaskHandle_t g_radioTaskHandle = nullptr;
static TaskHandle_t g_displayTaskHandle = nullptr;
static TaskHandle_t g_mainTaskHandle = nullptr;


// =============================================================================
// Global Instances (organized by functional area)
// =============================================================================
namespace
{
    // --- Serial Communication ---
    CdcSerialHandler usbSerial;                   // Primary USB CDC
    CdcSerialHandler usb2Serial(1);               // Secondary USB CDC
    SerialHandler radioSerial(UART_NUM_1);        // Radio UART
    SerialHandler displaySerial(UART_NUM_2);      // Display UART

    // --- Radio Core ---
    radio::RadioManager radioManager(radioSerial, usbSerial);
    // Adapter so the display/USB2/TCP0/TCP1 CATHandlers below route their radio
    // TX through RadioManager's paced queue instead of writing radioSerial
    // directly (RadioManager's own 4 internal handlers get the equivalent
    // treatment via its private pacedRadioSerial_ member; see PacedRadioChannel.h).
    radio::PacedRadioChannel pacedRadioSerial(radioManager, radioSerial);
    std::unique_ptr<radio::CATHandler> displayCatHandler;  // Display CAT (lazy init)
    std::unique_ptr<radio::CATHandler> usb2CatHandler;     // USB2 CAT (lazy init)
    radio::RadioMacroManager radioMacroManager(radioManager);

    // --- System Services (NvsManager created early for ButtonHandler dependency) ---
    NvsManager nvsManager(radioManager);

    // --- Input Handlers ---
    EncoderHandler encoderHandler(PIN_ENCODER_A, PIN_ENCODER_B, &radioManager);
    std::unique_ptr<MultiEncoderHandler> multiEncoderHandler;  // Multi-encoder (lazy init)
    ButtonHandler buttonHandler(&radioManager, &radioMacroManager);
    ADCHandler adcHandler(&radioManager);

    // --- I2C Bus & Expanders ---
    TCA9548Handler tca9548Handler(TCA9548_I2C_ADDR);
    PCF8575Handler pcf8575Handler(PCF8575_I2C_ADDR, PIN_PCF8575_INT);
    TCA8418Handler tca8418Handler(PIN_TCA8418_INT, 5, 10);    // Main button matrix
    TCA8418Handler tca8418Handler2(PIN_TCA8418_INT_2, 5, 3);  // F1-F6 macros

    // --- System Services (continued) ---
    Diagnostics diagnostics(radioManager);
#if CONFIG_SOC_WIFI_SUPPORTED
    wifi::WiFiManager wifiManager;
#endif

#ifdef CONFIG_TCP_CAT_BRIDGE_ENABLE
    std::unique_ptr<tcp_cat_bridge::TcpCatBridge> tcpCatBridge0;
    std::unique_ptr<radio::CATHandler> tcp0CatHandler;
    #ifdef CONFIG_TCP_CAT_BRIDGE_ENABLE_DUAL
    std::unique_ptr<tcp_cat_bridge::TcpCatBridge> tcpCatBridge1;
    std::unique_ptr<radio::CATHandler> tcp1CatHandler;
    #endif
#endif
} // namespace

extern "C" {
void app_main(void);
void setup(void);
#ifdef CONFIG_RUN_UNIT_TESTS
void run_all_tests(void);
#endif
}

void initializeLED()
{
    ESP_LOGI(TAG, "Initializing WS2812 RGB LED on GPIO %d", PIN_LED);

    // LED strip configuration
    led_strip_config_t strip_config = {};
    strip_config.strip_gpio_num = PIN_LED;
    strip_config.max_leds = LED_STRIP_LED_COUNT;
    strip_config.led_model = LED_MODEL_WS2812;
    strip_config.color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB;

    // RMT configuration
    led_strip_rmt_config_t rmt_config = {};
    rmt_config.clk_src = RMT_CLK_SRC_DEFAULT;
    rmt_config.resolution_hz = 10 * 1000 * 1000; // 10MHz
    rmt_config.mem_block_symbols = 64;

    esp_err_t ret = led_strip_new_rmt_device(&strip_config, &rmt_config, &led_strip_handle);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to create LED strip: %s", esp_err_to_name(ret));
        return;
    }

    // Clear LED (turn off)
    ret = led_strip_clear(led_strip_handle);
    if (ret == ESP_OK)
    {
        ESP_LOGI(TAG, "WS2812 RGB LED initialized successfully");
    }
    else
    {
        ESP_LOGE(TAG, "Failed to clear LED strip: %s", esp_err_to_name(ret));
    }
}

void setLEDColor(const uint8_t red, const uint8_t green, const uint8_t blue, const uint8_t brightness_percent)
{
    if (led_strip_handle == nullptr)
    {
        ESP_LOGW(TAG, "LED strip not initialized");
        return;
    }

    // Apply brightness scaling
    const uint8_t scaled_red = red * brightness_percent / 100;
    const uint8_t scaled_green = green * brightness_percent / 100;
    const uint8_t scaled_blue = blue * brightness_percent / 100;

    if (esp_err_t ret = led_strip_set_pixel(led_strip_handle, 0, scaled_red, scaled_green, scaled_blue); ret == ESP_OK)
    {
        ret = led_strip_refresh(led_strip_handle);
        if (ret != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to refresh LED strip: %s", esp_err_to_name(ret));
        }
    }
    else
    {
        ESP_LOGE(TAG, "Failed to set LED pixel: %s", esp_err_to_name(ret));
    }
}

void updateLEDStatus()
{
    const uint8_t currentState = radioManager.getOnOffState();
    if (currentState == 1)
    {
        setLEDColor(0, 255, 0, 5); // Green at 5% brightness
    }
    else
    {
        setLEDColor(255, 0, 0, 2); // Red at 2% brightness
    }
}


void configureGPIO()
{
    // Configure encoder GPIOs (TCA8418 INT configured by its handler)
    gpio_config_t io_conf = {};
    io_conf.pin_bit_mask = (1ULL << PIN_ENCODER_A) | (1ULL << PIN_ENCODER_B);
    io_conf.mode = GPIO_MODE_INPUT;
    io_conf.pull_up_en = GPIO_PULLUP_ENABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    esp_err_t ret = gpio_config(&io_conf);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to configure GPIO pins: %s", esp_err_to_name(ret));
    }
}

i2c_master_bus_handle_t i2c_bus_handle = nullptr;

void initializeI2C()
{
    i2c_master_bus_config_t i2c_bus_config = {};
    i2c_bus_config.i2c_port = I2C_NUM_0;
    i2c_bus_config.sda_io_num = PIN_I2C_SDA;
    i2c_bus_config.scl_io_num = PIN_I2C_SCL;
    i2c_bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
    i2c_bus_config.glitch_ignore_cnt = 7;
    i2c_bus_config.flags.enable_internal_pullup = true;

    esp_err_t ret = i2c_new_master_bus(&i2c_bus_config, &i2c_bus_handle);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to create I2C master bus: %s", esp_err_to_name(ret));
        return;
    }

    // Diagnostic scan (DEBUG level)
    Diagnostics::scanI2CBus(i2c_bus_handle);
}

void initializeTCA8418()
{
    // Initialize TCA9548 I2C multiplexer
    esp_err_t ret = tca9548Handler.initialize(i2c_bus_handle);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to initialize TCA9548, I2C multiplexing will not work");
        return;
    }

    // Diagnostic channel scan (DEBUG level)
    Diagnostics::scanTCA9548Channels(i2c_bus_handle, tca9548Handler);

    // Initialize TCA8418 #1 (main buttons) on channel 0.
    // Register key callbacks BEFORE initialize(): initialize() starts the key
    // task and enables interrupts, and that task reads the callback map. Populating
    // it first avoids a concurrent map read/insert (UB) at boot. setKeyCallback is a
    // plain map insert and needs no initialized device.
    tca8418Handler.setMuxChannel(&tca9548Handler, TCA9548_CHANNEL_TCA8418_1);
    buttonHandler.setupTCA8418KeyMappings(&tca8418Handler);
    if (!tca8418Handler.initialize(i2c_bus_handle))
    {
        ESP_LOGE(TAG, "Failed to initialize TCA8418 #1, matrix keys will not work");
    }

    // Initialize TCA8418 #2 (F1-F6 macros) on channel 1 (same callbacks-before-init order)
    tca8418Handler2.setMuxChannel(&tca9548Handler, TCA9548_CHANNEL_TCA8418_2);
    buttonHandler.setupF1F6KeyMappings(&tca8418Handler2);
    if (!tca8418Handler2.initialize(i2c_bus_handle))
    {
        ESP_LOGE(TAG, "Failed to initialize TCA8418 #2, F1-F6 macro keys will not work");
    }

    // Initialize PCF8575 (I2C encoders) on channel 2
    pcf8575Handler.setMuxChannel(&tca9548Handler, TCA9548_CHANNEL_PCF8575);
    ret = tca9548Handler.selectChannel(TCA9548_CHANNEL_PCF8575);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to select TCA9548 channel %d for PCF8575", TCA9548_CHANNEL_PCF8575);
        return;
    }
    ret = pcf8575Handler.initialize(i2c_bus_handle);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to initialize PCF8575, I2C encoders will not work");
    }
}

void initializeMultiEncoderHandler()
{
    multiEncoderHandler = std::make_unique<MultiEncoderHandler>(&radioManager);

    // Configure callbacks before init (SimpleQuadratureEncoder auto-starts)
    multiEncoderHandler->configureDefaultCallbacks();

    esp_err_t ret = multiEncoderHandler->initializeDirectEncoders();
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to initialize direct GPIO encoders");
        return;
    }

    ret = multiEncoderHandler->initializeI2CEncoders(&pcf8575Handler);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to initialize I2C encoders");
        return;
    }

    multiEncoderHandler->startAll();

    // Prime AF/RF gain state from radio
    radioManager.dispatchMessage(radioManager.getPanelCATHandler(), "AG0;");
    radioManager.dispatchMessage(radioManager.getPanelCATHandler(), "RG;");
}

void initializeSystemComponents()
{
    encoderHandler.setup();
    ESP_ERROR_CHECK(radio::RadioManager::init());
    radioManager.setMacroManager(&radioMacroManager);
    ESP_ERROR_CHECK(radioSerial.setupUart(57600, PIN_UART1_TX, PIN_UART1_RX));
    ESP_ERROR_CHECK(displaySerial.setupUart(57600, PIN_DISPLAY_TX, PIN_DISPLAY_RX));
    vTaskDelay(pdMS_TO_TICKS(100));
}

void initializeUsbCdc()
{
#if ((defined(CONFIG_IDF_TARGET_ESP32S2) || defined(CONFIG_IDF_TARGET_ESP32S3)) && !defined(CONFIG_RUN_UNIT_TESTS))
    ESP_ERROR_CHECK(UsbCdc::init());
#else
    ESP_LOGW(TAG, "USB CDC not supported on this target");
#endif
}

// --- TASKS ---

constexpr uint32_t INGRESS_DRAIN_BATCH = 32; // frames per pass before yielding so idle (and its watchdog) gets CPU under a flood

[[noreturn]] static void usb_task(void *pvParameters)
{
    ESP_LOGD(TAG, "USB task started");
    static uint32_t messageCount = 0;
    constexpr uint32_t STACK_CHECK_INTERVAL = 1000; // Check every 1000 messages
    constexpr UBaseType_t STACK_LOW_THRESHOLD = 1024; // Warn if < 1KB free
    constexpr TickType_t WDT_TIMEOUT_TICKS = pdMS_TO_TICKS(4000); // 4s < 5s WDT timeout

    // Register with task watchdog
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));

    while (true)
    {
        // Reset watchdog at start of each iteration
        esp_task_wdt_reset();

        // Wait for a message from USB with timeout for WDT
        if (xSemaphoreTake(g_usbMessageReadySem, WDT_TIMEOUT_TICKS) == pdTRUE)
        {
            // Event-driven: callback fired, drain all available data
            bool moreData = true;
            while (moreData)
            {
                // The batch cap plus one-tick yield below is what keeps the idle
                // task (also monitored by the TWDT) scheduled under sustained ingress.
                uint32_t processed = 0;
                while (processed < INGRESS_DRAIN_BATCH)
                {
                    // Feed per frame: one dispatch can wait up to 2 s on the dispatch lock.
                    esp_task_wdt_reset();
                    const auto messageResult = usbSerial.getMessageView();
                    if (messageResult.first != ESP_OK || messageResult.second.empty())
                    {
                        moreData = false; // no more data in CDC ring
                        break;
                    }
                    ++processed;
                    ESP_LOGV(TAG, "USB message received: %.*s", static_cast<int>(messageResult.second.length()),
                             messageResult.second.data());
                    // dispatchMessage internally uses dispatchMutex_ for serialization - no global mutex needed.
                    // On lock timeout, reply "?;" so the host sees a defined CAT error instead of silence.
                    if (radioManager.dispatchMessageEx(radioManager.getLocalCATHandler(), messageResult.second) ==
                        radio::DispatchOutcome::LockTimeout)
                    {
                        usbSerial.sendMessage("?;");
                    }

                    // Periodic stack watermark monitoring
                    if (++messageCount % STACK_CHECK_INTERVAL == 0)
                    {
                        const UBaseType_t watermark = uxTaskGetStackHighWaterMark(NULL);
                        if (watermark < STACK_LOW_THRESHOLD)
                        {
                            ESP_LOGW(TAG, "usb_task stack low: %u bytes free (consider increasing stack size)", watermark);
                        }
                        ESP_LOGD(TAG, "usb_task stack watermark: %u bytes free", watermark);
                    }
                }
                if (moreData)
                {
                    vTaskDelay(1); // give idle/lower-priority tasks a tick before the next batch
                }
            }
        }
    }
}

[[noreturn]] static void usb2_task(void *pvParameters)
{
    ESP_LOGD(TAG, "USB2 task started");
    static uint32_t messageCount = 0;
    constexpr uint32_t STACK_CHECK_INTERVAL = 1000; // Check every 1000 messages
    constexpr UBaseType_t STACK_LOW_THRESHOLD = 1024; // Warn if < 1KB free
    constexpr TickType_t WDT_TIMEOUT_TICKS = pdMS_TO_TICKS(4000); // 4s < 5s WDT timeout

    // Register with task watchdog
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));

    while (true)
    {
        // Reset watchdog at start of each iteration
        esp_task_wdt_reset();

        // Wait for a message from USB CDC instance 1 with timeout for WDT
        if (xSemaphoreTake(g_usb2MessageReadySem, WDT_TIMEOUT_TICKS) == pdTRUE)
        {
            // Event-driven: callback fired, drain all available data (quiet logs)
            bool moreData = true;
            while (moreData)
            {
                // The batch cap plus one-tick yield below is what keeps the idle
                // task (also monitored by the TWDT) scheduled under sustained ingress.
                uint32_t processed = 0;
                while (processed < INGRESS_DRAIN_BATCH)
                {
                    // Feed per frame: one dispatch can wait up to 2 s on the dispatch lock.
                    esp_task_wdt_reset();
                    const auto messageResult = usb2Serial.getMessageView();
                    if (messageResult.first != ESP_OK || messageResult.second.empty())
                    {
                        moreData = false; // no more data in CDC ring
                        break;
                    }
                    ++processed;
                    ESP_LOGV(TAG, "USB2 message received: %.*s", static_cast<int>(messageResult.second.length()),
                             messageResult.second.data());
                    // dispatchMessage internally uses dispatchMutex_ for serialization - no global mutex needed.
                    // On lock timeout, reply "?;" so the host sees a defined CAT error instead of silence.
                    if (usb2CatHandler)
                    {
                        if (radioManager.dispatchMessageEx(*usb2CatHandler, messageResult.second) ==
                            radio::DispatchOutcome::LockTimeout)
                        {
                            usb2Serial.sendMessage("?;");
                        }
                    }

                    // Periodic stack watermark monitoring
                    if (++messageCount % STACK_CHECK_INTERVAL == 0)
                    {
                        const UBaseType_t watermark = uxTaskGetStackHighWaterMark(NULL);
                        if (watermark < STACK_LOW_THRESHOLD)
                        {
                            ESP_LOGW(TAG, "usb2_task stack low: %u bytes free (consider increasing stack size)", watermark);
                        }
                        ESP_LOGD(TAG, "usb2_task stack watermark: %u bytes free", watermark);
                    }
                }
                if (moreData)
                {
                    vTaskDelay(1); // give idle/lower-priority tasks a tick before the next batch
                }
            }
        }
    }
}

[[noreturn]] static void radio_task(void *pvParameters)
{
    ESP_LOGD(TAG, "Radio task started");
    constexpr TickType_t WDT_TIMEOUT_TICKS = pdMS_TO_TICKS(4000); // 4s < 5s WDT timeout

    // Register with task watchdog
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));

    while (true)
    {
        // Reset watchdog at start of each iteration
        esp_task_wdt_reset();

        if (xSemaphoreTake(g_radioMessageReadySem, WDT_TIMEOUT_TICKS) == pdTRUE)
        {
            bool moreData = true;
            while (moreData)
            {
                // The batch cap plus one-tick yield below is what keeps the idle
                // task (also monitored by the TWDT) scheduled under sustained ingress.
                uint32_t processed = 0;
                while (processed < INGRESS_DRAIN_BATCH)
                {
                    // Feed per frame: a dispatch plus its lock-timeout retry can take ~4 s.
                    esp_task_wdt_reset();
                    if (!radioSerial.hasMessage())
                    {
                        moreData = false;
                        break;
                    }
                    const auto messageResult = radioSerial.getMessageView();
                    if (messageResult.first != ESP_OK || messageResult.second.empty())
                    {
                        continue;
                    }
                    ++processed;

                    ESP_LOGV(TAG, "Radio: '%.*s'", static_cast<int>(messageResult.second.length()),
                             messageResult.second.data());

                    // Dispatch to command handlers. Unlike client interfaces, a dropped radio
                    // answer means our cached state silently misses an update, so retry once
                    // on lock timeout before falling back to raw forwarding.
                    // (messageResult.second stays valid across the delay: getMessageView copies
                    // into a consumer-owned buffer that is only overwritten on the next call.)
                    auto outcome =
                        radioManager.dispatchMessageEx(radioManager.getRemoteCATHandler(), messageResult.second);
                    if (outcome == radio::DispatchOutcome::LockTimeout)
                    {
                        esp_task_wdt_reset();
                        vTaskDelay(pdMS_TO_TICKS(15));
                        outcome =
                            radioManager.dispatchMessageEx(radioManager.getRemoteCATHandler(), messageResult.second);
                        if (outcome == radio::DispatchOutcome::LockTimeout)
                        {
                            ESP_LOGW(TAG, "Radio answer not state-processed (dispatch lock timeout), forwarding raw: "
                                          "%.*s",
                                     static_cast<int>(messageResult.second.length()), messageResult.second.data());
                        }
                    }
                    const bool wasHandled = (outcome == radio::DispatchOutcome::Handled);

                    // Forward to USB if not handled by a command handler
                    if (!wasHandled && radioManager.shouldForwardToUSB(messageResult.second))
                    {
                        usbSerial.sendMessage(messageResult.second);
                    }

                    // Forward to Display (tuning suppression handled by ForwardingPolicy)
                    if (!wasHandled && radioManager.shouldForwardToDisplay(messageResult.second))
                    {
                        // Block bare query commands (3 chars like "FA;") except RX/TX status notifications
                        const bool isStatusNotification =
                            messageResult.second.size() >= 2 &&
                            ((messageResult.second[0] == 'R' && messageResult.second[1] == 'X') ||
                             (messageResult.second[0] == 'T' && messageResult.second[1] == 'X'));
                        const bool isBareQuery = messageResult.second.length() == 3 &&
                                                  messageResult.second[2] == ';' &&
                                                  !isStatusNotification;

                        if (!isBareQuery)
                        {
                            const esp_err_t sendResult = displaySerial.sendMessage(messageResult.second);
                            if (sendResult != ESP_OK)
                            {
                                ESP_LOGW(TAG, "Display forward failed (%s)", esp_err_to_name(sendResult));
                                // This path writes displaySerial directly (bypassing
                                // RadioManager::sendToDisplay), so the dedup commit made by
                                // shouldForwardToDisplay() above must be undone here too --
                                // otherwise a delivery failure permanently suppresses the
                                // next identical value (see ForwardingPolicy::invalidateDedup).
                                radioManager.onDisplayForwardFailed(messageResult.second);
                            }
                        }
                    }
                }
                if (moreData)
                {
                    vTaskDelay(1); // give idle/lower-priority tasks a tick before the next batch
                }
            }
        }
    }
}

[[noreturn]] static void display_task(void *pvParameters)
{
    ESP_LOGD(TAG, "Display task started");
    constexpr TickType_t WDT_TIMEOUT_TICKS = pdMS_TO_TICKS(4000); // 4s < 5s WDT timeout

    // Register with task watchdog
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));

    while (true)
    {
        // Reset watchdog at start of each iteration
        esp_task_wdt_reset();

        // Wait for a message from the display with timeout for WDT
        if (xSemaphoreTake(g_displayMessageReadySem, WDT_TIMEOUT_TICKS) == pdTRUE)
        {
            bool moreData = true;
            while (moreData)
            {
                // The batch cap plus one-tick yield below is what keeps the idle
                // task (also monitored by the TWDT) scheduled under sustained ingress.
                uint32_t processed = 0;
                while (processed < INGRESS_DRAIN_BATCH)
                {
                    // Feed per frame: a dispatch plus its lock-timeout retry can take ~4 s.
                    esp_task_wdt_reset();
                    if (!displaySerial.hasMessage())
                    {
                        moreData = false;
                        break;
                    }
                    const auto [fst, snd] = displaySerial.getMessageView();
                    if (fst != ESP_OK || snd.empty())
                    {
                        continue;
                    }
                    ++processed;

                    ESP_LOGD(TAG, "Display message received: '%.*s'", static_cast<int>(snd.length()),
                             snd.data());

                    // Handle display status responses (UIPS/UIPT) before standard CAT dispatch
                    if (snd.length() >= 5 && snd[0] == 'U' && snd[1] == 'I')
                    {
                        if (snd[2] == 'P' && snd[3] == 'S' && snd.length() >= 6)
                        {
                            // UIPS<n>; - Display awake state (0=asleep, 1=awake)
                            const bool awake = (snd[4] == '1');
                            radioManager.setDisplayAwake(awake);
                            continue; // Don't forward to CAT dispatcher
                        }
                        else if (snd[2] == 'P' && snd[3] == 'T' && snd.length() >= 6)
                        {
                            // UIPT<n>; - Display screensaver timeout in minutes
                            // Parse number (could be 0, 5, 10, 15, 30)
                            int timeout = 0;
                            for (size_t i = 4; i < snd.length() && snd[i] != ';'; ++i)
                            {
                                if (snd[i] >= '0' && snd[i] <= '9')
                                    timeout = timeout * 10 + (snd[i] - '0');
                            }
                            radioManager.setDisplayScreensaverTimeout(static_cast<uint8_t>(timeout));
                            continue; // Don't forward to CAT dispatcher
                        }
                    }

                    // dispatchMessage internally uses dispatchMutex_ for serialization - no global mutex needed.
                    // Display messages have no raw-forward fallback; retry once on lock timeout,
                    // then log a WARNING so the drop is visible instead of silent.
                    // (snd stays valid across the delay: getMessageView copies into a
                    // consumer-owned buffer only overwritten on the next call.)
                    if (displayCatHandler)
                    {
                        auto outcome = radioManager.dispatchMessageEx(*displayCatHandler, snd);
                        if (outcome == radio::DispatchOutcome::LockTimeout)
                        {
                            esp_task_wdt_reset();
                            vTaskDelay(pdMS_TO_TICKS(15));
                            outcome = radioManager.dispatchMessageEx(*displayCatHandler, snd);
                            if (outcome == radio::DispatchOutcome::LockTimeout)
                            {
                                ESP_LOGW(TAG, "Display message not processed (dispatch lock timeout): %.*s",
                                         static_cast<int>(snd.length()), snd.data());
                            }
                        }
                    }
                }
                if (moreData)
                {
                    vTaskDelay(1); // give idle/lower-priority tasks a tick before the next batch
                }
            }
        }
    }
}

#if CONFIG_SOC_WIFI_SUPPORTED && defined(CONFIG_TCP_CAT_BRIDGE_ENABLE)
// Runs on the bridge task. On dispatch lock timeout, reply "?;" to the TCP client
// instead of dropping the frame silently.
static void dispatchTcpFrame(radio::CATHandler &handler, const radio::CommandSource source,
                             const std::string_view frame)
{
    if (frame.empty())
    {
        return;
    }
    if (radioManager.dispatchMessageEx(handler, frame) == radio::DispatchOutcome::LockTimeout)
    {
        radioManager.sendToSource(source, "?;");
    }
}

// Builds the bridges and their CAT handlers and registers them with RadioManager.
// They are started by startStoppedTcpBridges() once WiFi has an IP.
static void createTcpBridges()
{
    tcpCatBridge0 = std::make_unique<tcp_cat_bridge::TcpCatBridge>(CONFIG_TCP_CAT_BRIDGE_PORT_0, 0);
    tcp0CatHandler = std::make_unique<radio::CATHandler>(radioManager.getCommandDispatcher(), radioManager,
                                                         pacedRadioSerial, usbSerial, radio::CommandSource::Tcp0);
    tcpCatBridge0->setIncomingFrameCallback(
        [](const std::string_view frame) { dispatchTcpFrame(*tcp0CatHandler, radio::CommandSource::Tcp0, frame); });
    radioManager.setTcp0Bridge(tcpCatBridge0.get());

#ifdef CONFIG_TCP_CAT_BRIDGE_ENABLE_DUAL
    tcpCatBridge1 = std::make_unique<tcp_cat_bridge::TcpCatBridge>(CONFIG_TCP_CAT_BRIDGE_PORT_1, 1);
    tcp1CatHandler = std::make_unique<radio::CATHandler>(radioManager.getCommandDispatcher(), radioManager,
                                                         pacedRadioSerial, usbSerial, radio::CommandSource::Tcp1);
    tcpCatBridge1->setIncomingFrameCallback(
        [](const std::string_view frame) { dispatchTcpFrame(*tcp1CatHandler, radio::CommandSource::Tcp1, frame); });
    radioManager.setTcp1Bridge(tcpCatBridge1.get());
#endif
}

static void startTcpBridgeIfStopped(tcp_cat_bridge::TcpCatBridge *bridge)
{
    if (bridge == nullptr || bridge->isRunning())
    {
        return;
    }
    const esp_err_t err = bridge->start();
    if (err == ESP_OK)
    {
        ESP_LOGI(TAG, "TCP-CAT bridge %u listening on %s:%u", static_cast<unsigned>(bridge->getBridgeId()),
                 wifiManager.getIpAddress().c_str(), static_cast<unsigned>(bridge->getServerPort()));
    }
    else
    {
        ESP_LOGW(TAG, "TCP-CAT bridge %u failed to start: %s", static_cast<unsigned>(bridge->getBridgeId()),
                 esp_err_to_name(err));
    }
}

// Starts every bridge whose task is not running while WiFi has an IP. Called once
// at boot and periodically from main_task, so a WiFi connection after the boot
// wait still brings network CAT up, and a bridge task that exited is restarted.
static void startStoppedTcpBridges()
{
    if (!wifiManager.isConnected())
    {
        return;
    }
    startTcpBridgeIfStopped(tcpCatBridge0.get());
#ifdef CONFIG_TCP_CAT_BRIDGE_ENABLE_DUAL
    startTcpBridgeIfStopped(tcpCatBridge1.get());
#endif
}
#endif

[[noreturn]] static void main_task(void *pvParameters)
{
    ESP_LOGD(TAG, "Main task started");
    uint8_t lastOnOffState = 255;
    uint64_t lastAiEnforceUs = 0; // throttle AI enforcement
    bool aiMismatchWarned = false; // W once per mismatch run; reset when the radio matches again
    // Periodic PS0; emulation when radio is OFF and CDC connected (TS-590SG behavior)
    uint64_t lastPs0Usb0Us = 0;
    uint64_t lastPs0Usb1Us = 0;
    uint64_t lastProfilerLogUs = 0; // Display latency profiler logging
#if CONFIG_SOC_WIFI_SUPPORTED && defined(CONFIG_TCP_CAT_BRIDGE_ENABLE)
    uint64_t lastBridgeCheckUs = 0;
    constexpr uint64_t BRIDGE_CHECK_INTERVAL_US = 2'000'000; // start/restart latency after WiFi is up
#endif

    // Register with task watchdog
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));

    while (true)
    {
        // Reset watchdog at start of each iteration
        esp_task_wdt_reset();

#if CONFIG_SOC_WIFI_SUPPORTED && defined(CONFIG_TCP_CAT_BRIDGE_ENABLE)
        if (const uint64_t nowUs = esp_timer_get_time(); nowUs - lastBridgeCheckUs >= BRIDGE_CHECK_INTERVAL_US)
        {
            startStoppedTcpBridges();
            lastBridgeCheckUs = nowUs;
        }
#endif

        auto &state = radioManager.getState();
        const uint8_t currentOnOffState = radioManager.getOnOffState();
        const bool keepAliveState = state.keepAlive.load();

        if (currentOnOffState == 1 && keepAliveState)
        {
            // Periodic polling disabled. Keep lightweight maintenance only.
            if (radioManager.getVfoAFrequency() > 0)
            {
                radioManager.updateBandFromVfoA();
            }

            // Keep the physical radio in collector mode. Client AI preferences are
            // virtual and are applied independently by ForwardingPolicy.
            const uint64_t nowUs = esp_timer_get_time();
            if (nowUs - lastAiEnforceUs >= radio::BaseCommandHandler::TTL_STATUS)
            { // align with STATUS TTL
                const uint8_t desiredAi = static_cast<uint8_t>(
                    radio::InterfaceSystemCommandHandler::calculateRadioAIMode(state));
                const uint8_t reportedAi = state.aiMode.load();
                const bool aiUnknown = reportedAi == radio::RadioState::AI_MODE_UNKNOWN;

                if (aiUnknown ||
                    !radio::InterfaceSystemCommandHandler::isRadioAiSatisfied(desiredAi, reportedAi))
                {
                    if (aiUnknown)
                    {
                        // Radio never answered AI; yet: set the collector mode without a
                        // mismatch warning.
                        ESP_LOGD(TAG, "AI mode unknown; sending AI%u;", desiredAi);
                    }
                    else if (!aiMismatchWarned)
                    {
                        ESP_LOGW(TAG, "AI mismatch: desired=%u reported=%u; sending AI%u;", desiredAi,
                                 reportedAi, desiredAi);
                        aiMismatchWarned = true;
                    }
                    else
                    {
                        ESP_LOGD(TAG, "AI mismatch persists: desired=%u reported=%u; sending AI%u;", desiredAi,
                                 reportedAi, desiredAi);
                    }
                    std::string aiCmd = "AI" + std::to_string(desiredAi) + ";";
                    radioManager.sendRawRadioCommand(aiCmd);
                    radioManager.sendRawRadioCommand("AI;");
                }
                else
                {
                    aiMismatchWarned = false;
                    // Periodic health check: query radio's actual AI mode to detect
                    // silent mode changes (e.g. external software sending AI0 on
                    // the radio's other COM port without notification to us)
                    radioManager.sendRawRadioCommand("AI;");
                }
                lastAiEnforceUs = nowUs;
            }
        }
        else
        {
            // Radio OFF: emulate TS-590SG periodic PS0; when CDC is connected
            const uint64_t nowUs = esp_timer_get_time();
            // Only emit if we have high confidence radio is actually off:
            // - Interface powerOn is false
            // - And either we consider radio not connected, or we have no fresh PS from radio recently
            const bool radioConnected = radioManager.isRadioConnected();
            const bool psFresh = state.commandCache.isFresh("PS", nowUs, 2000000ULL); // 2s
            const bool definitelyOff = (currentOnOffState == 0) && (!radioConnected || !psFresh);
#if (defined(CONFIG_IDF_TARGET_ESP32S2) || defined(CONFIG_IDF_TARGET_ESP32S3))
            if (UsbCdc::isConnected(0) && definitelyOff)
            {
                if (nowUs - lastPs0Usb0Us >= 1000000ULL)
                { // 1 second
                    radioManager.sendToSource(radio::CommandSource::UsbCdc0, "PS0;");
                    lastPs0Usb0Us = nowUs;
                }
            }
            else
            {
                lastPs0Usb0Us = 0; // reset timer when disconnected
            }
            if (UsbCdc::isConnected(1) && definitelyOff)
            {
                if (nowUs - lastPs0Usb1Us >= 1000000ULL)
                { // 1 second
                    radioManager.sendToSource(radio::CommandSource::UsbCdc1, "PS0;");
                    lastPs0Usb1Us = nowUs;
                }
            }
            else
            {
                lastPs0Usb1Us = 0;
            }
#endif
        }

#if defined(CONFIG_IDF_TARGET_ESP32S3)
        if (currentOnOffState != lastOnOffState)
        {
            updateLEDStatus();
            lastOnOffState = currentOnOffState;
        }
#endif

        // Display latency profiler + queue health - log summary every 10 seconds
        {
            const uint64_t nowUs = esp_timer_get_time();
            constexpr uint64_t PROFILER_INTERVAL_US = 10000000; // 10 seconds
            if (nowUs - lastProfilerLogUs >= PROFILER_INTERVAL_US)
            {
                radio::DisplayLatencyProfiler::instance().logAndReset();

                // Radio serial queue health
                const auto rq = radioSerial.resetQueueStats();
                if (rq.dequeued > 0 || rq.expired > 0 || rq.overflowDrops > 0)
                {
                    const bool abnormal = rq.expired > 0 || rq.overflowDrops > 0 || rq.maxAgeUs >= 100'000;
                    if (abnormal)
                        ESP_LOGW(TAG, "RadioQ abnormal: depth=%u hw=%u deq=%lu ageUs(avg=%llu max=%llu) expired=%lu dropped=%lu",
                                 static_cast<unsigned>(rq.currentDepth), static_cast<unsigned>(rq.highWatermark),
                                 static_cast<unsigned long>(rq.dequeued), static_cast<unsigned long long>(rq.avgAgeUs),
                                 static_cast<unsigned long long>(rq.maxAgeUs), static_cast<unsigned long>(rq.expired),
                                 static_cast<unsigned long>(rq.overflowDrops));
                    else
                        ESP_LOGV(TAG, "RadioQ: depth=%u hw=%u deq=%lu ageUs(avg=%llu max=%llu) expired=0 dropped=0",
                                 static_cast<unsigned>(rq.currentDepth), static_cast<unsigned>(rq.highWatermark),
                                 static_cast<unsigned long>(rq.dequeued), static_cast<unsigned long long>(rq.avgAgeUs),
                                 static_cast<unsigned long long>(rq.maxAgeUs));
                }

                // Display serial queue health
                const auto dq = displaySerial.resetQueueStats();
                if (dq.dequeued > 0 || dq.expired > 0 || dq.overflowDrops > 0)
                {
                    const bool abnormal = dq.expired > 0 || dq.overflowDrops > 0 || dq.maxAgeUs >= 100'000;
                    if (abnormal)
                        ESP_LOGW(TAG, "DispQ abnormal: depth=%u hw=%u deq=%lu ageUs(avg=%llu max=%llu) expired=%lu dropped=%lu",
                                 static_cast<unsigned>(dq.currentDepth), static_cast<unsigned>(dq.highWatermark),
                                 static_cast<unsigned long>(dq.dequeued), static_cast<unsigned long long>(dq.avgAgeUs),
                                 static_cast<unsigned long long>(dq.maxAgeUs), static_cast<unsigned long>(dq.expired),
                                 static_cast<unsigned long>(dq.overflowDrops));
                    else
                        ESP_LOGV(TAG, "DispQ: depth=%u hw=%u deq=%lu ageUs(avg=%llu max=%llu) expired=0 dropped=0",
                                 static_cast<unsigned>(dq.currentDepth), static_cast<unsigned>(dq.highWatermark),
                                 static_cast<unsigned long>(dq.dequeued), static_cast<unsigned long long>(dq.avgAgeUs),
                                 static_cast<unsigned long long>(dq.maxAgeUs));
                }

                // Per-interface AI mode diagnostic (helps diagnose forwarding lag)
                {
                    const auto &s = radioManager.getState();
                    ESP_LOGV(TAG, "AI modes: radio=%u CDC0=%u CDC1=%u TCP0=%u TCP1=%u disp=%u",
                             s.aiMode.load(), s.usbCdc0AiMode.load(), s.usbCdc1AiMode.load(),
                             s.tcp0AiMode.load(), s.tcp1AiMode.load(), s.displayAiMode.load());

                    const uint64_t tuningStopUs = s.tuningStopTime.load();
                    const uint64_t pendingAUs = s.vfoAPendingTime.load();
                    const uint64_t pendingBUs = s.vfoBPendingTime.load();
                    const auto ageMs = [nowUs](uint64_t timestampUs) -> uint64_t {
                        return timestampUs > 0 && nowUs >= timestampUs ? (nowUs - timestampUs) / 1000ULL : 0ULL;
                    };
                    ESP_LOGV(TAG,
                             "DisplaySync: tuning=%d stopAge=%llums pendingA=%d/%llums pendingB=%d/%llums "
                             "txFail(radio=%lu display=%lu) heapFree=%u largest=%u",
                             s.isTuning.load(),
                             static_cast<unsigned long long>(ageMs(tuningStopUs)),
                             s.vfoAFrequencyPending.load(),
                             static_cast<unsigned long long>(ageMs(pendingAUs)),
                             s.vfoBFrequencyPending.load(),
                             static_cast<unsigned long long>(ageMs(pendingBUs)),
                             static_cast<unsigned long>(radioSerial.getSendFailureCount()),
                             static_cast<unsigned long>(displaySerial.getSendFailureCount()),
                             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_8BIT)),
                             static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)));
                }

                lastProfilerLogUs = nowUs;
            }
        }

        // Lazy EX menu refresh: one query every 15 minutes, cycling through all 100 items (~25h full cycle)
        if (currentOnOffState == 1 && keepAliveState)
        {
            static uint8_t exRefreshIndex = 0;
            static uint64_t lastExRefreshUs = 0;
            const uint64_t nowUs = esp_timer_get_time();
            constexpr uint64_t EX_REFRESH_INTERVAL_US = 15ULL * 60 * 1000000; // 15 minutes

            if (nowUs - lastExRefreshUs > EX_REFRESH_INTERVAL_US)
            {
                char exCmd[12];
                snprintf(exCmd, sizeof(exCmd), "EX%03u0000;", static_cast<unsigned>(exRefreshIndex));
                radioManager.sendRawRadioCommand(exCmd);
                exRefreshIndex = (exRefreshIndex + 1) % 100;
                lastExRefreshUs = nowUs;
            }
        }

        // Other periodic, non-critical actions can go here
        vTaskDelay(pdMS_TO_TICKS(100)); // Main loop delay - reduced from 10ms to reduce CPU overhead
    }
}

// Boot-time resource creation is non-recoverable: heap exhaustion here leaves a
// half-alive system. A clear panic beats silent misbehaviour, so abort loudly.
static void abortIfNull(const void *handle, const char *what)
{
    if (handle == nullptr)
    {
        ESP_LOGE(TAG, "Boot failure: %s creation failed (out of heap) - aborting", what);
        abort();
    }
}

static void createTaskOrAbort(TaskFunction_t fn, const char *name, uint32_t stackWords, void *arg,
                              UBaseType_t priority, TaskHandle_t *handle)
{
    if (xTaskCreate(fn, name, stackWords, arg, priority, handle) != pdPASS)
    {
        ESP_LOGE(TAG, "Boot failure: task '%s' creation failed (out of heap) - aborting", name);
        abort();
    }
}

// Same as createTaskOrAbort but pins the task to a specific core.
static void createPinnedTaskOrAbort(TaskFunction_t fn, const char *name, uint32_t stackWords, void *arg,
                                    UBaseType_t priority, TaskHandle_t *handle, BaseType_t coreId)
{
    if (xTaskCreatePinnedToCore(fn, name, stackWords, arg, priority, handle, coreId) != pdPASS)
    {
        ESP_LOGE(TAG, "Boot failure: task '%s' creation failed (out of heap) - aborting", name);
        abort();
    }
}

// Creates the ingress wakeup semaphores and registers the frame callbacks that give
// them. Must run before UsbCdc::init() and setupUart() start the driver tasks that
// invoke the callbacks: the UART callback is a plain std::function, so assigning it
// while uart_event_task reads it on another core is a data race. A frame that
// arrives before the consumer tasks exist leaves its semaphore given, so the
// consumer drains it as soon as it starts.
static void registerIngressWakeups()
{
    g_usbMessageReadySem = xSemaphoreCreateBinary();
    g_usb2MessageReadySem = xSemaphoreCreateBinary(); // Second CDC instance
    g_radioMessageReadySem = xSemaphoreCreateBinary();
    g_displayMessageReadySem = xSemaphoreCreateBinary();
    abortIfNull(g_usbMessageReadySem, "g_usbMessageReadySem");
    abortIfNull(g_usb2MessageReadySem, "g_usb2MessageReadySem");
    abortIfNull(g_radioMessageReadySem, "g_radioMessageReadySem");
    abortIfNull(g_displayMessageReadySem, "g_displayMessageReadySem");

    radioSerial.setOnFrameCallback([]() { xSemaphoreGive(g_radioMessageReadySem); });
    displaySerial.setOnFrameCallback([]() { xSemaphoreGive(g_displayMessageReadySem); });
#if ((defined(CONFIG_IDF_TARGET_ESP32S2) || defined(CONFIG_IDF_TARGET_ESP32S3)) && !defined(CONFIG_RUN_UNIT_TESTS))
    UsbCdc::setRxCallback(
        [](const uint8_t instance)
        {
            if (instance == 0)
            {
                xSemaphoreGive(g_usbMessageReadySem);
            }
            else if (instance == 1)
            {
                xSemaphoreGive(g_usb2MessageReadySem);
            }
        });
#endif
}

void setup()
{
    ESP_LOGD(TAG, "Starting setup");

    // Register NvsManager with RadioManager for boot-time EX menu save
    // (RadioMacroManager is wired to RadioManager in initializeSystemComponents())
    radioManager.setNvsManager(&nvsManager);

    // Reduce TinyUSB CDC ACM flush warnings to VERBOSE level
    esp_log_level_set("tusb_cdc_acm", ESP_LOG_ERROR);
    // Silence per-session wifi:<ba-add>/<ba-del> block-ack noise at INFO
    esp_log_level_set("wifi", ESP_LOG_WARN);

    ESP_ERROR_CHECK(nvsManager.init());
    nvsManager.setupPowerStateCallback();
    configureGPIO();

    ESP_LOGD(TAG, "Installing GPIO ISR service");
    esp_err_t install_err = gpio_install_isr_service(0);
    if (install_err != ESP_OK && install_err != ESP_ERR_INVALID_STATE)
    {
        ESP_LOGE(TAG, "Failed to install ISR service: %s", esp_err_to_name(install_err));
    }

    initializeI2C();
    initializeTCA8418();

#if defined(CONFIG_IDF_TARGET_ESP32S3)
    initializeLED();
    setLEDColor(255, 0, 0, 2); // Initial state: Red
#endif

    registerIngressWakeups();
#if ((defined(CONFIG_IDF_TARGET_ESP32S2) || defined(CONFIG_IDF_TARGET_ESP32S3)) && !defined(CONFIG_RUN_UNIT_TESTS))
    initializeUsbCdc();
#endif
    initializeSystemComponents();

#if CONFIG_SOC_WIFI_SUPPORTED
    // WiFi failures are not fatal: the firmware runs without network CAT.
    ESP_LOGD(TAG, "Initializing WiFi");
    if (wifiManager.initialize() && wifiManager.connect())
    {
#ifdef CONFIG_TCP_CAT_BRIDGE_ENABLE
        createTcpBridges();
#endif
        ESP_LOGD(TAG, "Waiting for WiFi connection...");
        if (wifiManager.waitForConnection(CONFIG_WIFI_CONNECTION_TIMEOUT_MS))
        {
            ESP_LOGI(TAG, "WiFi connected! IP: %s", wifiManager.getIpAddress().c_str());
        }
        else
        {
            ESP_LOGW(TAG, "WiFi not connected yet; TCP-CAT bridges start once it connects");
        }
#ifdef CONFIG_TCP_CAT_BRIDGE_ENABLE
        startStoppedTcpBridges();
#endif
    }
    else
    {
        ESP_LOGW(TAG, "WiFi unavailable - no network CAT; antenna switch will use radio fallback");
    }
#endif // CONFIG_SOC_WIFI_SUPPORTED

    if (!displayCatHandler)
    {
        displayCatHandler =
            std::make_unique<radio::CATHandler>(radioManager.getCommandDispatcher(), radioManager, pacedRadioSerial,
                                                displaySerial, radio::CommandSource::Display);
        ESP_LOGD(TAG, "Display CAT handler initialized");
    }

    // Initialize second USB CDC CAT handler (same pattern as display)
    if (!usb2CatHandler)
    {
        usb2CatHandler = std::make_unique<radio::CATHandler>(radioManager.getCommandDispatcher(), radioManager,
                                                             pacedRadioSerial, usb2Serial,
                                                             radio::CommandSource::UsbCdc1);
        ESP_LOGD(TAG, "USB2 CDC CAT handler initialized");
    }

    radioManager.setDisplaySerial(&displaySerial);

    // Query display state on startup (responses handled in display_task)
    displaySerial.sendMessage("UIPS;");  // Query awake/asleep state
    displaySerial.sendMessage("UIPT;");  // Query screensaver timeout

    // Register CDC1 with RadioManager so answers can be targeted to CDC1
    radioManager.setUsbCdc1Serial(&usb2Serial);

    // Start RadioManager tasks (must be after peripheral setup, before using radio)
    ESP_LOGD(TAG, "Starting RadioManager tasks");
    ESP_ERROR_CHECK(radioManager.startTasks());

    adcHandler.start();
    buttonHandler.start();
    encoderHandler.start();

    // Initialize multi-encoder handler (must be after I2C and system components)
    // Now using SimpleQuadratureEncoder (GPIO ISR, no PCNT) - won't interfere with RMS250
    initializeMultiEncoderHandler();

    ESP_ERROR_CHECK(nvsManager.loadAndSyncOnStartup());

    // Load EX menu cache from NVS - populates ExtendedMenuState before any client connects
    nvsManager.loadExtendedMenu();

    ESP_LOGI(TAG, "Setup complete; creating runtime tasks");
}

void app_main()
{
#ifdef CONFIG_RUN_UNIT_TESTS
    run_all_tests();
#else
    // Check if button test mode is enabled
    if constexpr (BUTTON_TEST_MODE) {
        ESP_LOGI(TAG, "BUTTON_TEST_MODE enabled - entering diagnostic mode");
        Diagnostics::runButtonTestMode(
            PIN_I2C_SDA, PIN_I2C_SCL,
            tca9548Handler, tca8418Handler, tca8418Handler2,
            TCA9548_CHANNEL_TCA8418_1, TCA9548_CHANNEL_TCA8418_2);
        // Never returns - infinite loop in test mode
    }

    setup();
    diagnostics.start();

    // Create tasks.
    //
    // Priority/affinity invariant: the radio->display drain path (radio_task drains
    // radio frames onto the display UART; display_task handles display-originated
    // messages) must OUTRANK the USB CAT-client ingress tasks, or heavy client
    // traffic can starve display forwarding. It also lives on core 1, away from
    // WiFi/lwIP (which run on core 0 by default on the ESP32-S3), so network load
    // cannot preempt the display path. Ingress and main stay unpinned.
    constexpr UBaseType_t USB_TASK_PRIORITY = 10;      // CAT-client ingress (CDC 0/1)
    constexpr UBaseType_t DRAIN_TASK_PRIORITY = 11;    // radio_task + display_task: outrank ingress
    constexpr UBaseType_t MAIN_TASK_PRIORITY = 5;      // housekeeping
    constexpr BaseType_t DRAIN_TASK_CORE = 1;          // away from WiFi/lwIP on core 0

    createTaskOrAbort(usb_task, "usb_task", 8192, NULL, USB_TASK_PRIORITY, &g_usbTaskHandle);
    createTaskOrAbort(usb2_task, "usb2_task", 8192, NULL, USB_TASK_PRIORITY, &g_usb2TaskHandle);
    createPinnedTaskOrAbort(radio_task, "radio_task", 8192, NULL, DRAIN_TASK_PRIORITY, &g_radioTaskHandle,
                            DRAIN_TASK_CORE);
    createPinnedTaskOrAbort(display_task, "display_task", 6144, NULL, DRAIN_TASK_PRIORITY,
                            &g_displayTaskHandle, DRAIN_TASK_CORE);
    createTaskOrAbort(main_task, "main_task", 4096, NULL, MAIN_TASK_PRIORITY, &g_mainTaskHandle);

    // Configure diagnostics to monitor task stacks
    diagnostics.setTaskHandles(g_usbTaskHandle, g_usb2TaskHandle, g_radioTaskHandle, g_displayTaskHandle,
                               g_mainTaskHandle);

    // Query radio power state on startup to establish authoritative state
    // This ensures we respond correctly to RRC-1258 keepalive queries
    ESP_LOGV(TAG, "Querying radio power state on startup");
    radioManager.sendRawRadioCommand("PS;");

    ESP_LOGD(TAG, "All runtime tasks created; app_main complete");
#endif
}

#ifdef CONFIG_RUN_UNIT_TESTS
// Forward declaration of the proper test runner from unit_test component
extern "C" void run_all_tests(void);
#endif
