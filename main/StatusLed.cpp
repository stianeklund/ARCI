#include "StatusLed.h"

#include "../include/pin_definitions.h"
#include "esp_log.h"

namespace {
constexpr const char *TAG = "StatusLed";
constexpr size_t LED_COUNT = 1;
} // namespace

StatusLed::~StatusLed()
{
    if (handle_ != nullptr) {
        led_strip_del(handle_);
    }
}

void StatusLed::initialize()
{
    ESP_LOGI(TAG, "Initializing WS2812 RGB LED on GPIO %d", PIN_LED);

    led_strip_config_t stripConfig = {};
    stripConfig.strip_gpio_num = PIN_LED;
    stripConfig.max_leds = LED_COUNT;
    stripConfig.led_model = LED_MODEL_WS2812;
    stripConfig.color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB;

    led_strip_rmt_config_t rmtConfig = {};
    rmtConfig.clk_src = RMT_CLK_SRC_DEFAULT;
    rmtConfig.resolution_hz = 10 * 1000 * 1000; // 10MHz
    rmtConfig.mem_block_symbols = 64;

    esp_err_t ret = led_strip_new_rmt_device(&stripConfig, &rmtConfig, &handle_);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create LED strip: %s", esp_err_to_name(ret));
        handle_ = nullptr;
        return;
    }

    ret = led_strip_clear(handle_);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "WS2812 RGB LED initialized successfully");
    } else {
        ESP_LOGE(TAG, "Failed to clear LED strip: %s", esp_err_to_name(ret));
    }
}

void StatusLed::showRadioPower(const bool radioOn)
{
    if (radioOn) {
        setColor(0, 255, 0, 5); // Green at 5% brightness
    } else {
        setColor(255, 0, 0, 2); // Red at 2% brightness
    }
}

void StatusLed::setColor(const uint8_t red, const uint8_t green, const uint8_t blue, const uint8_t brightnessPercent)
{
    if (handle_ == nullptr) {
        ESP_LOGW(TAG, "LED strip not initialized");
        return;
    }

    const uint8_t scaledRed = red * brightnessPercent / 100;
    const uint8_t scaledGreen = green * brightnessPercent / 100;
    const uint8_t scaledBlue = blue * brightnessPercent / 100;

    if (esp_err_t ret = led_strip_set_pixel(handle_, 0, scaledRed, scaledGreen, scaledBlue); ret == ESP_OK) {
        ret = led_strip_refresh(handle_);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to refresh LED strip: %s", esp_err_to_name(ret));
        }
    } else {
        ESP_LOGE(TAG, "Failed to set LED pixel: %s", esp_err_to_name(ret));
    }
}
