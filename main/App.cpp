#include "App.h"

#include "UsbCdc.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "nvs_flash.h"

#include <cstdlib>

namespace {
constexpr const char *TAG = "ARCI";

// Boot-time resource creation is non-recoverable: heap exhaustion here leaves a
// half-alive system. A clear panic beats silent misbehaviour, so abort loudly.
void abortIfNull(const void *handle, const char *what)
{
    if (handle == nullptr) {
        ESP_LOGE(TAG, "Boot failure: %s creation failed (out of heap) - aborting", what);
        abort();
    }
}

void createTaskOrAbort(TaskFunction_t fn, const char *name, uint32_t stackWords, void *arg, UBaseType_t priority,
                       TaskHandle_t *handle)
{
    if (xTaskCreate(fn, name, stackWords, arg, priority, handle) != pdPASS) {
        ESP_LOGE(TAG, "Boot failure: task '%s' creation failed (out of heap) - aborting", name);
        abort();
    }
}

// Same as createTaskOrAbort but pins the task to a specific core.
void createPinnedTaskOrAbort(TaskFunction_t fn, const char *name, uint32_t stackWords, void *arg, UBaseType_t priority,
                             TaskHandle_t *handle, BaseType_t coreId)
{
    if (xTaskCreatePinnedToCore(fn, name, stackWords, arg, priority, handle, coreId) != pdPASS) {
        ESP_LOGE(TAG, "Boot failure: task '%s' creation failed (out of heap) - aborting", name);
        abort();
    }
}
} // namespace

void App::configureGpio()
{
    // Configure encoder GPIOs (TCA8418 INT configured by its handler)
    gpio_config_t io_conf = {};
    io_conf.pin_bit_mask = (1ULL << PIN_ENCODER_A) | (1ULL << PIN_ENCODER_B);
    io_conf.mode = GPIO_MODE_INPUT;
    io_conf.pull_up_en = GPIO_PULLUP_ENABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    esp_err_t ret = gpio_config(&io_conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure GPIO pins: %s", esp_err_to_name(ret));
    }
}

void App::initializeI2c()
{
    i2c_master_bus_config_t i2c_bus_config = {};
    i2c_bus_config.i2c_port = I2C_NUM_0;
    i2c_bus_config.sda_io_num = PIN_I2C_SDA;
    i2c_bus_config.scl_io_num = PIN_I2C_SCL;
    i2c_bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
    i2c_bus_config.glitch_ignore_cnt = 7;
    i2c_bus_config.flags.enable_internal_pullup = true;

    esp_err_t ret = i2c_new_master_bus(&i2c_bus_config, &i2cBus_);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create I2C master bus: %s", esp_err_to_name(ret));
        return;
    }

    // Diagnostic scan (DEBUG level)
    Diagnostics::scanI2CBus(i2cBus_);
}

void App::initializeI2cExpanders()
{
    // Initialize TCA9548 I2C multiplexer
    esp_err_t ret = tca9548Handler_.initialize(i2cBus_);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize TCA9548, I2C multiplexing will not work");
        return;
    }

    // Diagnostic channel scan (DEBUG level)
    Diagnostics::scanTCA9548Channels(i2cBus_, tca9548Handler_);

    // Initialize TCA8418 #1 (main buttons) on channel 0.
    // Register key callbacks BEFORE initialize(): initialize() starts the key
    // task and enables interrupts, and that task reads the callback map. Populating
    // it first avoids a concurrent map read/insert (UB) at boot. setKeyCallback is a
    // plain map insert and needs no initialized device.
    tca8418Handler_.setMuxChannel(&tca9548Handler_, TCA9548_CHANNEL_TCA8418_1);
    buttonHandler_.setupTCA8418KeyMappings(&tca8418Handler_);
    if (!tca8418Handler_.initialize(i2cBus_)) {
        ESP_LOGE(TAG, "Failed to initialize TCA8418 #1, matrix keys will not work");
    }

    // Initialize TCA8418 #2 (F1-F6 macros) on channel 1 (same callbacks-before-init order)
    tca8418Handler2_.setMuxChannel(&tca9548Handler_, TCA9548_CHANNEL_TCA8418_2);
    buttonHandler_.setupF1F6KeyMappings(&tca8418Handler2_);
    if (!tca8418Handler2_.initialize(i2cBus_)) {
        ESP_LOGE(TAG, "Failed to initialize TCA8418 #2, F1-F6 macro keys will not work");
    }

    // Initialize PCF8575 (I2C encoders) on channel 2
    pcf8575Handler_.setMuxChannel(&tca9548Handler_, TCA9548_CHANNEL_PCF8575);
    ret = tca9548Handler_.selectChannel(TCA9548_CHANNEL_PCF8575);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to select TCA9548 channel %d for PCF8575", TCA9548_CHANNEL_PCF8575);
        return;
    }
    ret = pcf8575Handler_.initialize(i2cBus_);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize PCF8575, I2C encoders will not work");
    }
}

void App::initializeMultiEncoderHandler()
{
    multiEncoderHandler_ = std::make_unique<MultiEncoderHandler>(&radioManager_);

    // Configure callbacks before init (SimpleQuadratureEncoder auto-starts)
    multiEncoderHandler_->configureDefaultCallbacks();

    esp_err_t ret = multiEncoderHandler_->initializeDirectEncoders();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize direct GPIO encoders");
        return;
    }

    ret = multiEncoderHandler_->initializeI2CEncoders(&pcf8575Handler_);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize I2C encoders");
        return;
    }

    // Prime AF/RF gain state from radio
    radioManager_.dispatchMessage(radioManager_.getPanelCATHandler(), "AG0;");
    radioManager_.dispatchMessage(radioManager_.getPanelCATHandler(), "RG;");
}

void App::initializeSystemComponents()
{
    // Front-panel I/O degrades gracefully: CAT over USB/TCP still works without the knob.
    if (const esp_err_t err = encoderHandler_.setup(); err != ESP_OK) {
        ESP_LOGE(TAG, "Main tuning encoder unavailable: %s", esp_err_to_name(err));
    }
    ESP_ERROR_CHECK(radioManager_.getMacroStorage().init()); // the only macro_persist task
    radioManager_.setMacroManager(&radioMacroManager_);
    ESP_ERROR_CHECK(radioSerial_.setupUart(57600, PIN_UART1_TX, PIN_UART1_RX));
    ESP_ERROR_CHECK(displaySerial_.setupUart(57600, PIN_DISPLAY_TX, PIN_DISPLAY_RX));
    vTaskDelay(pdMS_TO_TICKS(100));
}

#if CONFIG_SOC_WIFI_SUPPORTED && defined(CONFIG_TCP_CAT_BRIDGE_ENABLE)
// Runs on the bridge task. On dispatch lock timeout, reply "?;" to the TCP client
// instead of dropping the frame silently.
void App::dispatchTcpFrame(radio::CATHandler &handler, const radio::CommandSource source, const std::string_view frame)
{
    if (frame.empty()) {
        return;
    }
    if (radioManager_.dispatchMessageEx(handler, frame) == radio::DispatchOutcome::LockTimeout) {
        radioManager_.sendToSource(source, "?;");
    }
}

// Builds the bridges and their CAT handlers and registers them with RadioManager.
// They are started by startStoppedTcpBridges() once WiFi has an IP.
void App::createTcpBridges()
{
    tcpCatBridge0_ = std::make_unique<tcp_cat_bridge::TcpCatBridge>(CONFIG_TCP_CAT_BRIDGE_PORT_0, 0);
    tcp0CatHandler_ = std::make_unique<radio::CATHandler>(radioManager_.getCommandDispatcher(), radioManager_,
                                                          pacedRadioSerial_, usbSerial_, radio::CommandSource::Tcp0);
    tcpCatBridge0_->setIncomingFrameCallback([this](const std::string_view frame) {
        dispatchTcpFrame(*tcp0CatHandler_, radio::CommandSource::Tcp0, frame);
    });
    radioManager_.setTcp0Bridge(tcpCatBridge0_.get());

#ifdef CONFIG_TCP_CAT_BRIDGE_ENABLE_DUAL
    tcpCatBridge1_ = std::make_unique<tcp_cat_bridge::TcpCatBridge>(CONFIG_TCP_CAT_BRIDGE_PORT_1, 1);
    tcp1CatHandler_ = std::make_unique<radio::CATHandler>(radioManager_.getCommandDispatcher(), radioManager_,
                                                          pacedRadioSerial_, usbSerial_, radio::CommandSource::Tcp1);
    tcpCatBridge1_->setIncomingFrameCallback([this](const std::string_view frame) {
        dispatchTcpFrame(*tcp1CatHandler_, radio::CommandSource::Tcp1, frame);
    });
    radioManager_.setTcp1Bridge(tcpCatBridge1_.get());
#endif
}

void App::startTcpBridgeIfStopped(tcp_cat_bridge::TcpCatBridge *bridge)
{
    if (bridge == nullptr || bridge->isRunning()) {
        return;
    }
    const esp_err_t err = bridge->start();
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "TCP-CAT bridge %u listening on %s:%u", static_cast<unsigned>(bridge->getBridgeId()),
                 wifiManager_.getIpAddress().c_str(), static_cast<unsigned>(bridge->getServerPort()));
    } else {
        ESP_LOGW(TAG, "TCP-CAT bridge %u failed to start: %s", static_cast<unsigned>(bridge->getBridgeId()),
                 esp_err_to_name(err));
    }
}

// Starts every bridge whose task is not running while WiFi has an IP. Called once
// at boot and periodically from main_task, so a WiFi connection after the boot
// wait still brings network CAT up, and a bridge task that exited is restarted.
void App::startStoppedTcpBridges()
{
    if (!wifiManager_.isConnected()) {
        return;
    }
    startTcpBridgeIfStopped(tcpCatBridge0_.get());
#ifdef CONFIG_TCP_CAT_BRIDGE_ENABLE_DUAL
    startTcpBridgeIfStopped(tcpCatBridge1_.get());
#endif
}
#endif

// Creates the ingress wakeup semaphores and registers the frame callbacks that give
// them. Must run before UsbCdc::init() and setupUart() start the driver tasks that
// invoke the callbacks: the UART callback is a plain std::function, so assigning it
// while uart_event_task reads it on another core is a data race. A frame that
// arrives before the consumer tasks exist leaves its semaphore given, so the
// consumer drains it as soon as it starts.
void App::registerIngressWakeups()
{
    usbMessageReadySem_ = xSemaphoreCreateBinary();
    usb2MessageReadySem_ = xSemaphoreCreateBinary(); // Second CDC instance
    radioMessageReadySem_ = xSemaphoreCreateBinary();
    displayMessageReadySem_ = xSemaphoreCreateBinary();
    abortIfNull(usbMessageReadySem_, "usbMessageReadySem_");
    abortIfNull(usb2MessageReadySem_, "usb2MessageReadySem_");
    abortIfNull(radioMessageReadySem_, "radioMessageReadySem_");
    abortIfNull(displayMessageReadySem_, "displayMessageReadySem_");

    radioSerial_.setOnFrameCallback([this]() { xSemaphoreGive(radioMessageReadySem_); });
    displaySerial_.setOnFrameCallback([this]() { xSemaphoreGive(displayMessageReadySem_); });
#if ((defined(CONFIG_IDF_TARGET_ESP32S2) || defined(CONFIG_IDF_TARGET_ESP32S3)) && !defined(CONFIG_RUN_UNIT_TESTS))
    UsbCdc::setRxCallback(
        [](void *context, const uint8_t instance) {
            const auto &app = *static_cast<const App *>(context);
            if (instance == 0) {
                xSemaphoreGive(app.usbMessageReadySem_);
            } else if (instance == 1) {
                xSemaphoreGive(app.usb2MessageReadySem_);
            }
        },
        this);
#endif
}

void App::setup()
{
    ESP_LOGD(TAG, "Starting setup");

    // Register NvsManager with RadioManager for boot-time EX menu save
    // (RadioMacroManager is wired to RadioManager in initializeSystemComponents())
    radioManager_.setNvsManager(&nvsManager_);

    // Reduce TinyUSB CDC ACM flush warnings to VERBOSE level
    esp_log_level_set("tusb_cdc_acm", ESP_LOG_ERROR);
    // Silence per-session wifi:<ba-add>/<ba-del> block-ack noise at INFO
    esp_log_level_set("wifi", ESP_LOG_WARN);

    ESP_ERROR_CHECK(nvsManager_.init());
    nvsManager_.setupPowerStateCallback();
    configureGpio();

    ESP_LOGD(TAG, "Installing GPIO ISR service");
    esp_err_t install_err = gpio_install_isr_service(0);
    if (install_err != ESP_OK && install_err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "Failed to install ISR service: %s", esp_err_to_name(install_err));
    }

    initializeI2c();
    initializeI2cExpanders();

#if defined(CONFIG_IDF_TARGET_ESP32S3)
    statusLed_.initialize();
    statusLed_.showRadioPower(false); // Initial state: red
#endif

    registerIngressWakeups();
#if ((defined(CONFIG_IDF_TARGET_ESP32S2) || defined(CONFIG_IDF_TARGET_ESP32S3)) && !defined(CONFIG_RUN_UNIT_TESTS))
    ESP_ERROR_CHECK(UsbCdc::init());
#endif
    initializeSystemComponents();

#if CONFIG_SOC_WIFI_SUPPORTED
    // WiFi failures are not fatal: the firmware runs without network CAT.
    ESP_LOGD(TAG, "Initializing WiFi");
    if (wifiManager_.initialize() && wifiManager_.connect()) {
#ifdef CONFIG_TCP_CAT_BRIDGE_ENABLE
        createTcpBridges();
#endif
        ESP_LOGD(TAG, "Waiting for WiFi connection...");
        if (wifiManager_.waitForConnection(CONFIG_WIFI_CONNECTION_TIMEOUT_MS)) {
            ESP_LOGI(TAG, "WiFi connected! IP: %s", wifiManager_.getIpAddress().c_str());
        } else {
            ESP_LOGW(TAG, "WiFi not connected yet; TCP-CAT bridges start once it connects");
        }
#ifdef CONFIG_TCP_CAT_BRIDGE_ENABLE
        startStoppedTcpBridges();
#endif
    } else {
        ESP_LOGW(TAG, "WiFi unavailable - no network CAT");
    }
#endif // CONFIG_SOC_WIFI_SUPPORTED

    if (!displayCatHandler_) {
        displayCatHandler_ =
            std::make_unique<radio::CATHandler>(radioManager_.getCommandDispatcher(), radioManager_, pacedRadioSerial_,
                                                radioManager_.displayChannel(), radio::CommandSource::Display);
        ESP_LOGD(TAG, "Display CAT handler initialized");
    }

    // Initialize second USB CDC CAT handler (same pattern as display)
    if (!usb2CatHandler_) {
        usb2CatHandler_ =
            std::make_unique<radio::CATHandler>(radioManager_.getCommandDispatcher(), radioManager_, pacedRadioSerial_,
                                                usb2Serial_, radio::CommandSource::UsbCdc1);
        ESP_LOGD(TAG, "USB2 CDC CAT handler initialized");
    }

    // Every display write goes through RadioManager's display sink (UIDE0 gate). The
    // display CATHandler above replies through the same sink (displayChannel()).
    radioManager_.setDisplaySerial(&displaySerial_);

    // Query display state on startup (responses handled in display_task)
    radioManager_.sendToDisplay("UIPS;"); // Query awake/asleep state
    radioManager_.sendToDisplay("UIPT;"); // Query screensaver timeout

    // Register CDC1 with RadioManager so answers can be targeted to CDC1
    radioManager_.setUsbCdc1Serial(&usb2Serial_);

    // Start RadioManager tasks (must be after peripheral setup, before using radio)
    ESP_LOGD(TAG, "Starting RadioManager tasks");
    ESP_ERROR_CHECK(radioManager_.startTasks());

    adcHandler_.start();
    buttonHandler_.start();
    encoderHandler_.start();

    // Initialize multi-encoder handler (must be after I2C and system components)
    // Now using SimpleQuadratureEncoder (GPIO ISR, no PCNT) - won't interfere with RMS250
    initializeMultiEncoderHandler();

    ESP_ERROR_CHECK(nvsManager_.loadAndSyncOnStartup());

    // Load EX menu cache from NVS - populates ExtendedMenuState before any client connects
    nvsManager_.loadExtendedMenu();

    ESP_LOGI(TAG, "Setup complete; creating runtime tasks");
}

void App::runButtonTestMode()
{
    ESP_LOGI(TAG, "BUTTON_TEST_MODE enabled - entering diagnostic mode");
    Diagnostics::runButtonTestMode(PIN_I2C_SDA, PIN_I2C_SCL, tca9548Handler_, tca8418Handler_, tca8418Handler2_,
                                   TCA9548_CHANNEL_TCA8418_1, TCA9548_CHANNEL_TCA8418_2);
}

void App::startTasks()
{
    diagnostics_.start();

    // Create tasks.
    //
    // Priority/affinity invariant: the radio->display drain path (radioTask drains
    // radio frames onto the display UART; displayTask handles display-originated
    // messages) must OUTRANK the USB CAT-client ingress tasks, or heavy client
    // traffic can starve display forwarding. It also lives on core 1, away from
    // WiFi/lwIP (which run on core 0 by default on the ESP32-S3), so network load
    // cannot preempt the display path. Ingress and main stay unpinned.
    constexpr UBaseType_t USB_TASK_PRIORITY = 10;   // CAT-client ingress (CDC 0/1)
    constexpr UBaseType_t DRAIN_TASK_PRIORITY = 11; // radioTask + displayTask: outrank ingress
    constexpr UBaseType_t MAIN_TASK_PRIORITY = 5;   // housekeeping
    constexpr BaseType_t DRAIN_TASK_CORE = 1;       // away from WiFi/lwIP on core 0

    // Task names and stack sizes are unchanged: Diagnostics::setTaskHandles() repeats the sizes.
    createTaskOrAbort(&taskEntry<&App::usbTask>, "usb_task", 8192, this, USB_TASK_PRIORITY, &usbTaskHandle_);
    createTaskOrAbort(&taskEntry<&App::usb2Task>, "usb2_task", 8192, this, USB_TASK_PRIORITY, &usb2TaskHandle_);
    createPinnedTaskOrAbort(&taskEntry<&App::radioTask>, "radio_task", 8192, this, DRAIN_TASK_PRIORITY,
                            &radioTaskHandle_, DRAIN_TASK_CORE);
    createPinnedTaskOrAbort(&taskEntry<&App::displayTask>, "display_task", 6144, this, DRAIN_TASK_PRIORITY,
                            &displayTaskHandle_, DRAIN_TASK_CORE);
    createTaskOrAbort(&taskEntry<&App::mainTask>, "main_task", 4096, this, MAIN_TASK_PRIORITY, &mainTaskHandle_);

    // Configure diagnostics to monitor task stacks
    diagnostics_.setTaskHandles(usbTaskHandle_, usb2TaskHandle_, radioTaskHandle_, displayTaskHandle_, mainTaskHandle_);

    // Query radio power state on startup to establish authoritative state
    // This ensures we respond correctly to RRC-1258 keepalive queries
    ESP_LOGV(TAG, "Querying radio power state on startup");
    radioManager_.sendRawRadioCommand("PS;");

    ESP_LOGD(TAG, "All runtime tasks created");
}
