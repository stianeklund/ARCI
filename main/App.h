#pragma once

#include "../include/pin_definitions.h"
#include "ADCHandler.h"
#include "ButtonHandler.h"
#include "CATHandler.h"
#include "CdcSerialHandler.h"
#include "Diagnostics.h"
#include "EncoderHandler.h"
#include "MultiEncoderHandler.h"
#include "NvsManager.h"
#include "PacedRadioChannel.h"
#include "PCF8575Handler.h"
#include "RadioMacroManager.h"
#include "RadioManager.h"
#include "SerialHandler.h"
#include "StatusLed.h"
#include "TCA8418Handler.h"
#include "TCA9548Handler.h"
#if CONFIG_SOC_WIFI_SUPPORTED
#include "WiFiManager.h"
#endif
#include "TcpCatBridge.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include <memory>
#include <string_view>

// Composition root: owns every long-lived object of the firmware, wires them together
// at boot and runs the CAT ingress and housekeeping tasks. Exactly one instance exists,
// a function-local static in app_main; the tasks receive it as their pvParameters.
class App {
public:
    App() = default;
    App(const App &) = delete;
    App &operator=(const App &) = delete;

    // Brings up NVS, GPIO, I2C peripherals, the status LED, the serial links, WiFi and
    // the CAT handlers, then starts RadioManager. Boot-critical failures abort.
    void setup();

    // Starts Diagnostics and the ingress/housekeeping tasks, then asks the radio for
    // its power state. Call once, after setup().
    void startTasks();

    // Keycode diagnostic mode: logs only button key codes. Never returns.
    [[noreturn]] void runButtonTestMode();

private:
    // Boot steps, in setup() order
    void configureGpio();
    void initializeI2c();
    void initializeI2cExpanders();
    void registerIngressWakeups();
    void initializeSystemComponents();
    void initializeMultiEncoderHandler();
#if CONFIG_SOC_WIFI_SUPPORTED && defined(CONFIG_TCP_CAT_BRIDGE_ENABLE)
    void createTcpBridges();
    void startStoppedTcpBridges();
    void startTcpBridgeIfStopped(tcp_cat_bridge::TcpCatBridge *bridge);
    void dispatchTcpFrame(radio::CATHandler &handler, radio::CommandSource source, std::string_view frame);
#endif

    // Task bodies (AppTasks.cpp)
    [[noreturn]] void usbTask();
    [[noreturn]] void usb2Task();
    [[noreturn]] void radioTask();
    [[noreturn]] void displayTask();
    [[noreturn]] void mainTask();

    // FreeRTOS entry point for a task body: pvParameters is the App.
    template <void (App::*Task)()>
    static void taskEntry(void *self)
    {
        (static_cast<App *>(self)->*Task)();
    }

    // Declaration order is construction order: each object is declared after
    // everything its constructor takes.
    StatusLed statusLed_;

    // --- Serial communication ---
    CdcSerialHandler usbSerial_;              // Primary USB CDC
    CdcSerialHandler usb2Serial_{1};          // Secondary USB CDC
    SerialHandler radioSerial_{UART_NUM_1};   // Radio UART
    SerialHandler displaySerial_{UART_NUM_2}; // Display UART

    // --- Radio core ---
    radio::RadioManager radioManager_{radioSerial_, usbSerial_};
    // Routes the display/USB2/TCP CATHandlers' radio TX through RadioManager's paced
    // queue instead of writing radioSerial_ directly (see PacedRadioChannel.h).
    radio::PacedRadioChannel pacedRadioSerial_{radioManager_, radioSerial_};
    std::unique_ptr<radio::CATHandler> displayCatHandler_; // created in setup()
    std::unique_ptr<radio::CATHandler> usb2CatHandler_;    // created in setup()
    radio::RadioMacroManager radioMacroManager_{radioManager_};

    // --- System services ---
    NvsManager nvsManager_{radioManager_};

    // --- Input handlers ---
    EncoderHandler encoderHandler_{PIN_ENCODER_A, PIN_ENCODER_B, &radioManager_};
    std::unique_ptr<MultiEncoderHandler> multiEncoderHandler_; // created in setup()
    ButtonHandler buttonHandler_{&radioManager_, &radioMacroManager_};
    ADCHandler adcHandler_{&radioManager_};

    // --- I2C bus and expanders ---
    i2c_master_bus_handle_t i2cBus_ = nullptr;
    TCA9548Handler tca9548Handler_{TCA9548_I2C_ADDR};
    PCF8575Handler pcf8575Handler_{PCF8575_I2C_ADDR, PIN_PCF8575_INT};
    TCA8418Handler tca8418Handler_{PIN_TCA8418_INT, 5, 10};   // Main button matrix
    TCA8418Handler tca8418Handler2_{PIN_TCA8418_INT_2, 5, 3}; // F1-F6 macros

    // --- Diagnostics and network ---
    Diagnostics diagnostics_{radioManager_};
#if CONFIG_SOC_WIFI_SUPPORTED
    wifi::WiFiManager wifiManager_;
#endif
#ifdef CONFIG_TCP_CAT_BRIDGE_ENABLE
    std::unique_ptr<tcp_cat_bridge::TcpCatBridge> tcpCatBridge0_;
    std::unique_ptr<radio::CATHandler> tcp0CatHandler_;
#ifdef CONFIG_TCP_CAT_BRIDGE_ENABLE_DUAL
    std::unique_ptr<tcp_cat_bridge::TcpCatBridge> tcpCatBridge1_;
    std::unique_ptr<radio::CATHandler> tcp1CatHandler_;
#endif
#endif

    // --- Ingress wakeups: given by the serial drivers, taken by the task that drains them ---
    SemaphoreHandle_t usbMessageReadySem_ = nullptr;
    SemaphoreHandle_t usb2MessageReadySem_ = nullptr;
    SemaphoreHandle_t radioMessageReadySem_ = nullptr;
    SemaphoreHandle_t displayMessageReadySem_ = nullptr;

    // --- Task handles (for Diagnostics stack monitoring) ---
    TaskHandle_t usbTaskHandle_ = nullptr;
    TaskHandle_t usb2TaskHandle_ = nullptr;
    TaskHandle_t radioTaskHandle_ = nullptr;
    TaskHandle_t displayTaskHandle_ = nullptr;
    TaskHandle_t mainTaskHandle_ = nullptr;
};
