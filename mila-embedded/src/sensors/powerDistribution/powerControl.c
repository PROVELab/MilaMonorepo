#include "powerControl.h"

#include <inttypes.h>
#include <stdatomic.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "flipFlop.h"
#include "check_state.h"

#define POWER_CONTROL_SAMPLE_INTERVAL_MS 50
#define POWER_STATUS_LOG_INTERVAL_US 1000000
#define OUTPUT_OFF_MAX_MV 3000
#define OUTPUT_OFF_MAX_MA 3000
#define PRECHARGE_COMPLETE_MV 18000 // for buck, must be at least 15V, assuming 27V input
#define PRECHARGE_TIMEOUT_US 3000000  //3 seconds to reach precharged voltage

static const char* TAG = "PowerControl";

typedef enum {
    POWER_COMMAND_ENABLE,
    POWER_COMMAND_DISABLE,
    POWER_COMMAND_SAFETY_DISABLE,
} powerCommand_t;

typedef struct {
    powerCommand_t type;
    const char* reason;
    uint32_t fault;
    int32_t switch1Overcurrent_mA;
    int32_t switch2Overcurrent_mA;
} powerControlCommand_t;

typedef struct {
    PDState_t state;
    PDStateLog_t logState;
    int64_t prechargeStartedUs;
    int64_t lastStatusLogUs;
    PowerControlReadMeasurementsFn readMeasurements;
} powerControlContext_t;

static QueueHandle_t powerCommandQueue;
static _Atomic PDState_t currentState = PD_STATE_OFF;
static PowerControlReadMeasurementsFn readMeasurementsFn;
static _Atomic bool safetyDisableQueued;

_Static_assert(prechargeSwitch == FLIP_FLOP_SWITCH_1 || prechargeSwitch == FLIP_FLOP_SWITCH_2,
               "prechargeSwitch must be FLIP_FLOP_SWITCH_1 or FLIP_FLOP_SWITCH_2");

static flipFlopSwitch_t otherSwitch(flipFlopSwitch_t which) {
    return which == FLIP_FLOP_SWITCH_1 ? FLIP_FLOP_SWITCH_2 : FLIP_FLOP_SWITCH_1;
}

static int32_t switchVoltage(const PowerControlMeasurements_t* measurements, flipFlopSwitch_t which) {
    return which == FLIP_FLOP_SWITCH_1 ? measurements->switch1Voltage_mV : measurements->switch2Voltage_mV;
}

static uint32_t switchFault(flipFlopSwitch_t which) {
    return which == FLIP_FLOP_SWITCH_1 ? PD_LOG_FAULT_SWITCH_1 : PD_LOG_FAULT_SWITCH_2;
}

static void disableAllSwitches(void) {
    (void)flipFlopSetState(FLIP_FLOP_SWITCH_1, false);
    (void)flipFlopSetState(FLIP_FLOP_SWITCH_2, false);
}

static bool armSwitchEnable(flipFlopSwitch_t which) {
    return powerDistributionStateCheckNotifySwitchCommand(which, true);
}

static const char* powerStateName(PDState_t state) {
    switch (state) {
        case PD_STATE_OFF: return "off";
        case PD_STATE_PRECHARGE: return "precharge";
        case PD_STATE_ON: return "on";
        default: return "unknown";
    }
}

static void setPowerState(powerControlContext_t* context, PDState_t nextState) {
    if (context->state == nextState) return;
    ESP_LOGI(TAG, "power state %s -> %s", powerStateName(context->state), powerStateName(nextState));
    context->state = nextState;
    atomic_store_explicit(&currentState, nextState, memory_order_release);
}

static bool outputsAreSafeToEnable(const PowerControlMeasurements_t* measurements) {
    return measurements->switch1Current_mA < OUTPUT_OFF_MAX_MA &&
           measurements->switch2Current_mA < OUTPUT_OFF_MAX_MA  &&
           measurements->switch1Voltage_mV < OUTPUT_OFF_MAX_MV &&
           measurements->switch2Voltage_mV < OUTPUT_OFF_MAX_MV;
}

static void updateLogState(powerControlContext_t* context, const PowerControlMeasurements_t* measurements,
                           bool measurementsReadOk) {
    context->logState.state = context->state;
    context->logState.measurementsReadOk = measurementsReadOk;
    if (!measurementsReadOk) return;

    context->logState.switch1On = measurements->switch1On;
    context->logState.switch2On = measurements->switch2On;
    context->logState.battery_mV = measurements->battery_mV;
    context->logState.switch1Voltage_mV = measurements->switch1Voltage_mV;
    context->logState.switch2Voltage_mV = measurements->switch2Voltage_mV;
    context->logState.switch1Current_mA = measurements->switch1Current_mA;
    context->logState.switch2Current_mA = measurements->switch2Current_mA;
}

static void stopForFault(powerControlContext_t* context, uint32_t fault, const char* message) {
    context->logState.latchedFaults |= fault;
    disableAllSwitches();
    setPowerState(context, PD_STATE_OFF);
    ESP_LOGE(TAG, "%s", message);
}

static void handleOffState(powerControlContext_t* context, bool gotCommand, powerControlCommand_t command,
                           bool adcReadOk, const PowerControlMeasurements_t* measurements, int64_t now) {
    if (!adcReadOk) {
        if (!(context->logState.latchedFaults & PD_LOG_FAULT_ADC)) {
            ESP_LOGE(TAG, "measurement or switch-feedback read failure");
        }
        context->logState.latchedFaults |= PD_LOG_FAULT_ADC;
        return;
    }
    if (!gotCommand || command.type != POWER_COMMAND_ENABLE) return;
    if (measurements->switch1On || measurements->switch2On) {
        ESP_LOGW(TAG, "enable rejected: switches are already on");
        return;
    }
    if (!isValidBatteryVoltage(measurements->battery_mV)) {
        context->logState.inputBatteryFault_mV = measurements->battery_mV;
        context->logState.latchedFaults |= PD_LOG_FAULT_INPUT_BATTERY;
        ESP_LOGE(TAG, "enable rejected: input battery voltage is %" PRId32 "mV", measurements->battery_mV);
        return;
    }
    if (!outputsAreSafeToEnable(measurements)) {
        ESP_LOGE(TAG, "unsafe to enable, voltage on the output");
        return;
    }
    if (!armSwitchEnable(prechargeSwitch)) {
        context->logState.latchedFaults |= switchFault(prechargeSwitch);
        ESP_LOGE(TAG, "failed to arm precharge switch");
        return;
    }
    setPowerState(context, PD_STATE_PRECHARGE);
    if (!flipFlopSetState(prechargeSwitch, true)) {
        stopForFault(context, switchFault(prechargeSwitch), "failed to enable precharge switch");
        return;
    }
    context->prechargeStartedUs = now;
}

static void handlePrechargeState(powerControlContext_t* context, bool adcReadOk,
                                 const PowerControlMeasurements_t* measurements, int64_t now) {
    const flipFlopSwitch_t chargedSwitch = otherSwitch(prechargeSwitch);
    const int64_t elapsedUs = now - context->prechargeStartedUs;
    if (elapsedUs >= PRECHARGE_TIMEOUT_US) {
        context->logState.prechargeFailureVoltage_mV = switchVoltage(measurements, chargedSwitch);
        stopForFault(context, PD_LOG_FAULT_PRECHARGE, "precharge timeout; both switches disabled");
        return;
    }
    /* check_state owns all runtime safety checks and their settling windows. */
    if (!adcReadOk) return;
    if (switchVoltage(measurements, chargedSwitch) < PRECHARGE_COMPLETE_MV) {
        return;
    }
    if (!armSwitchEnable(chargedSwitch)) {
        stopForFault(context, switchFault(chargedSwitch), "failed to enable charged switch after precharge");
        return;
    }
    setPowerState(context, PD_STATE_ON);
    if (!flipFlopSetState(chargedSwitch, true)) {
        stopForFault(context, switchFault(chargedSwitch), "failed to enable charged switch after precharge");
        return;
    }
    ESP_LOGI(TAG, "precharge complete in %" PRId64 " ms", elapsedUs / 1000);
}

static void handleOnState(powerControlContext_t* context, bool adcReadOk,
                          const PowerControlMeasurements_t* measurements) {
    (void)context;
    (void)adcReadOk;
    (void)measurements;
    /* Runtime battery, feedback, voltage, and current safety checks run in check_state every 10 ms. */
}

static void powerControlTask(void* arg) {
    (void)arg;
    powerControlContext_t context = {
        .state = PD_STATE_OFF,
        .logState = {.state = PD_STATE_OFF, .measurementsReadOk = false},
        .readMeasurements = readMeasurementsFn,
    };
    PowerControlMeasurements_t measurements = {0};

    for (;;) {
        powerControlCommand_t command;
        const bool gotCommand = xQueueReceive(powerCommandQueue, &command,
                                               pdMS_TO_TICKS(POWER_CONTROL_SAMPLE_INTERVAL_MS)) == pdPASS;
        const bool adcReadOk = context.readMeasurements(&measurements);
        const int64_t now = esp_timer_get_time();

        if (gotCommand && command.type == POWER_COMMAND_DISABLE) {
            disableAllSwitches();
            setPowerState(&context, PD_STATE_OFF);
            ESP_LOGI(TAG, "both switches disabled by user request");
        } else if (gotCommand && command.type == POWER_COMMAND_SAFETY_DISABLE) {
            atomic_store_explicit(&safetyDisableQueued, false, memory_order_release);
            context.logState.latchedFaults |= command.fault;
            if (command.fault & PD_LOG_FAULT_INPUT_BATTERY) {
                context.logState.inputBatteryFault_mV = measurements.battery_mV;
            }
            if (command.fault & PD_LOG_FAULT_SWITCH_1_OVERCURRENT) {
                context.logState.switch1Overcurrent_mA = command.switch1Overcurrent_mA;
            }
            if (command.fault & PD_LOG_FAULT_SWITCH_2_OVERCURRENT) {
                context.logState.switch2Overcurrent_mA = command.switch2Overcurrent_mA;
            }
            disableAllSwitches();
            setPowerState(&context, PD_STATE_OFF);
            if (command.fault & PD_LOG_FAULT_SWITCH_1_OVERCURRENT) {
                ESP_LOGE(TAG, "switch 1 reported overcurrent/error: %" PRId32
                              "mA; both switches disabled",
                         command.switch1Overcurrent_mA);
            } else if (command.fault & PD_LOG_FAULT_SWITCH_2_OVERCURRENT) {
                ESP_LOGE(TAG, "switch 2 reported overcurrent/error: %" PRId32
                              "mA; both switches disabled",
                         command.switch2Overcurrent_mA);
            } else {
                ESP_LOGE(TAG, "telemetry safety check failed: %s; both switches disabled", command.reason);
            }
        } else {
            switch (context.state) {
                case PD_STATE_OFF:
                    handleOffState(&context, gotCommand, command, adcReadOk, &measurements, now);
                    break;
                case PD_STATE_PRECHARGE:
                    handlePrechargeState(&context, adcReadOk, &measurements, now);
                    break;
                case PD_STATE_ON:
                    handleOnState(&context, adcReadOk, &measurements);
                    break;
                default:
                    stopForFault(&context, 0, "invalid power state; both switches disabled");
                    break;
            }
        }

        updateLogState(&context, &measurements, adcReadOk);
        if (now - context.lastStatusLogUs >= POWER_STATUS_LOG_INTERVAL_US) {
            if (!PDStateLogSubmit(&context.logState)) ESP_LOGW(TAG, "failed to submit periodic state log");
            context.lastStatusLogUs = now;
        }
    }
}

bool powerDistributionRequestEnable(void) {
    const powerControlCommand_t command = {.type = POWER_COMMAND_ENABLE};
    return powerCommandQueue && xQueueSend(powerCommandQueue, &command, 0) == pdPASS;
}

bool powerDistributionRequestDisable(void) {
    const powerControlCommand_t command = {.type = POWER_COMMAND_DISABLE};
    return powerCommandQueue && xQueueSend(powerCommandQueue, &command, 0) == pdPASS;
}

bool powerDistributionRequestSafetyDisable(const char* reason) {
    return powerDistributionRequestSafetyDisableWithFault(reason, 0, -1, -1);
}

bool powerDistributionRequestSafetyDisableWithFault(const char* reason, uint32_t fault,
                                                    int32_t switch1Overcurrent_mA,
                                                    int32_t switch2Overcurrent_mA) {
    if (!powerCommandQueue || !reason) return false;
    if (atomic_exchange_explicit(&safetyDisableQueued, true, memory_order_acq_rel)) return true;

    const powerControlCommand_t command = {
        .type = POWER_COMMAND_SAFETY_DISABLE,
        .reason = reason,
        .fault = fault,
        .switch1Overcurrent_mA = switch1Overcurrent_mA,
        .switch2Overcurrent_mA = switch2Overcurrent_mA,
    };
    if (xQueueSend(powerCommandQueue, &command, 0) == pdPASS) return true;
    atomic_store_explicit(&safetyDisableQueued, false, memory_order_release);
    return false;
}

PDState_t powerDistributionGetState(void) {
    return atomic_load_explicit(&currentState, memory_order_acquire);
}

bool powerDistributionControlStart(PowerControlReadMeasurementsFn readMeasurements) {
    if (!readMeasurements) return false;
    readMeasurementsFn = readMeasurements;
    powerCommandQueue = xQueueCreate(4, sizeof(powerControlCommand_t));
    if (!powerCommandQueue || !PDStateLogStart()) {
        ESP_LOGE(TAG, "failed to create power-distribution controller resources");
        return false;
    }
    return xTaskCreate(powerControlTask, "powerControl", 4096, NULL, 4, NULL) == pdPASS;
}
