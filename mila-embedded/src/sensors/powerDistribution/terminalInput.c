#include "terminalInput.h"

#include <stdio.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "flipFlop.h"
#include "powerControl.h"

static const char* TAG = "terminalInput";

static void terminalInputTask(void* arg) {
    (void)arg;
    ESP_LOGI(TAG, "PlatformIO Monitor commands: e enables both switches, d disables both switches");

    for (;;) {
        const int input = getchar();
        switch (input) {
            case 'e':
                if (!powerDistributionRequestEnable()) {
                    ESP_LOGW(TAG, "Enable request was not accepted");
                }
                break;
            case 'd':
                if (!powerDistributionRequestDisable()) {
                    ESP_LOGW(TAG, "Disable request was not accepted");
                }
                break;
            case EOF:
                vTaskDelay(1);
                break;
            default:
                /* Ignore line endings and all other monitor input. */
                break;
        }
    }
}

void terminalInputStart(void) {
    if (xTaskCreate(terminalInputTask, "terminalInput", 3072, NULL, 3, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create terminal input task");
    }
}
