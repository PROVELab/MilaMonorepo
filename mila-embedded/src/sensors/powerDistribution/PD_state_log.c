#include "PD_state_log.h"

#include <inttypes.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

static const char* TAG = "PDStateLog";
static QueueHandle_t stateLogQueue;

static const char* stateName(PDState_t state) {
    switch (state) {
        case PD_STATE_OFF: return "off";
        case PD_STATE_PRECHARGE: return "precharge";
        case PD_STATE_ON: return "on";
        default: return "unknown";
    }
}

static void logState(const PDStateLog_t* state) {
    ESP_LOGI(TAG, "state=%s S1=%s S2=%s battery=%" PRId32
             "mV outputs=%" PRId32 "/%" PRId32 "mV currents=%" PRId32 "/%" PRId32 "mA",
             stateName(state->state), state->switch1On ? "on" : "off",
             state->switch2On ? "on" : "off", state->battery_mV,
             state->switch1Voltage_mV, state->switch2Voltage_mV,
             state->switch1Current_mA, state->switch2Current_mA);

    if (!state->measurementsReadOk || (state->latchedFaults & PD_LOG_FAULT_ADC)) {
        ESP_LOGE(TAG, "latched measurement or switch-feedback read failure");
    }
    if (state->latchedFaults & PD_LOG_FAULT_INPUT_BATTERY) {
        ESP_LOGE(TAG, "latched input battery voltage fault: %" PRId32 "mV", state->inputBatteryFault_mV);
    }
    if (state->latchedFaults & PD_LOG_FAULT_SWITCH_1_OVERCURRENT) {
        ESP_LOGE(TAG, "latched switch 1 overcurrent/error: %" PRId32 "mA", state->switch1Overcurrent_mA);
    } else if (state->latchedFaults & PD_LOG_FAULT_SWITCH_1) {
        ESP_LOGE(TAG, "latched switch 1 safety fault");
    }
    if (state->latchedFaults & PD_LOG_FAULT_SWITCH_2_OVERCURRENT) {
        ESP_LOGE(TAG, "latched switch 2 overcurrent/error: %" PRId32 "mA", state->switch2Overcurrent_mA);
    } else if (state->latchedFaults & PD_LOG_FAULT_SWITCH_2) {
        ESP_LOGE(TAG, "latched switch 2 safety fault");
    }
    if (state->latchedFaults & PD_LOG_FAULT_PRECHARGE) {
        ESP_LOGE(TAG, "latched precharge failure: charged switch reached %" PRId32 "mV",
                 state->prechargeFailureVoltage_mV);
    }
}

static void stateLogTask(void* arg) {
    (void)arg;
    PDStateLog_t state;

    for (;;) {
        if (xQueueReceive(stateLogQueue, &state, portMAX_DELAY) == pdPASS) logState(&state);
    }
}

bool PDStateLogStart(void) {
    stateLogQueue = xQueueCreate(1, sizeof(PDStateLog_t));
    if (!stateLogQueue) return false;
    return xTaskCreate(stateLogTask, "PDStateLog", 3072, NULL, 3, NULL) == pdPASS;
}

bool PDStateLogSubmit(const PDStateLog_t* state) {
    if (!stateLogQueue || !state) return false;
    return xQueueOverwrite(stateLogQueue, state) == pdPASS;
}
