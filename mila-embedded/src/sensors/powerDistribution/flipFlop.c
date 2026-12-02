#include "flipFlop.h"

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define SWITCH_1_DATA_GPIO GPIO_NUM_14
#define SWITCH_1_CLK_GPIO  GPIO_NUM_26
#define SWITCH_1_FB_GPIO   GPIO_NUM_13

#define SWITCH_2_DATA_GPIO GPIO_NUM_25
#define SWITCH_2_CLK_GPIO  GPIO_NUM_32
#define SWITCH_2_FB_GPIO   GPIO_NUM_27

/*
 * The flip-flop's exact setup time is board-part dependent.  One microsecond
 * is intentionally much longer than the nanosecond-scale setup time of common
 * logic families, without adding a scheduler-tick stall before every update.
 */
#define DATA_SETUP_TIME_US 1

static const char* TAG = "flipFlop";
static bool initialized;

static bool pinsForSwitch(flipFlopSwitch_t which, gpio_num_t* data, gpio_num_t* clk,
                          gpio_num_t* feedback) {
    if (!data || !clk || !feedback) return false;

    switch (which) {
        case FLIP_FLOP_SWITCH_1:
            *data = SWITCH_1_DATA_GPIO;
            *clk = SWITCH_1_CLK_GPIO;
            *feedback = SWITCH_1_FB_GPIO;
            return true;
        case FLIP_FLOP_SWITCH_2:
            *data = SWITCH_2_DATA_GPIO;
            *clk = SWITCH_2_CLK_GPIO;
            *feedback = SWITCH_2_FB_GPIO;
            return true;
        default:
            return false;
    }
}

bool flipFlopInit(void) {
    const uint64_t outputMask = (1ULL << SWITCH_1_DATA_GPIO) | (1ULL << SWITCH_1_CLK_GPIO) |
                                (1ULL << SWITCH_2_DATA_GPIO) | (1ULL << SWITCH_2_CLK_GPIO);
    const uint64_t inputMask = (1ULL << SWITCH_1_FB_GPIO) | (1ULL << SWITCH_2_FB_GPIO);

    const gpio_config_t outputConfig = {
        .pin_bit_mask = outputMask,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    const gpio_config_t inputConfig = {
        .pin_bit_mask = inputMask,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    if (gpio_config(&outputConfig) != ESP_OK || gpio_config(&inputConfig) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure flip-flop GPIOs");
        return false;
    }

    /* Data and clock are always idle low. */
    gpio_set_level(SWITCH_1_DATA_GPIO, 0);
    gpio_set_level(SWITCH_1_CLK_GPIO, 0);
    gpio_set_level(SWITCH_2_DATA_GPIO, 0);
    gpio_set_level(SWITCH_2_CLK_GPIO, 0);
    initialized = true;
    return true;
}

bool flipFlopSetState(flipFlopSwitch_t which, bool on) {
    gpio_num_t data;
    gpio_num_t clk;
    gpio_num_t feedback;
    if (!initialized || !pinsForSwitch(which, &data, &clk, &feedback)) return false;

    gpio_set_level(data, on ? 1 : 0);
    esp_rom_delay_us(DATA_SETUP_TIME_US);

    gpio_set_level(clk, 1);
    vTaskDelay(1);
    gpio_set_level(clk, 0);
    gpio_set_level(data, 0);
    return true;
}

bool flipFlopTryReadState(flipFlopSwitch_t which, bool* on) {
    gpio_num_t data;
    gpio_num_t clk;
    gpio_num_t feedback;
    if (!on || !initialized || !pinsForSwitch(which, &data, &clk, &feedback)) return false;

    *on = gpio_get_level(feedback) == 1;
    return true;
}

bool flipFlopReadState(flipFlopSwitch_t which) {
    bool on = false;
    (void)flipFlopTryReadState(which, &on);
    return on;
}

bool flipFlopToggle(flipFlopSwitch_t which) {
    bool isOn;
    return flipFlopTryReadState(which, &isOn) && flipFlopSetState(which, !isOn);
}
