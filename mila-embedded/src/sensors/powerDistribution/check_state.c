#include "check_state.h"

#include <inttypes.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "../powerSensor/powerSensor.h"

#define POWER_ADC_CHANNELS 5
#define POWER_STATE_CHECK_PERIOD_MS 10
// #define SWITCH_FEEDBACK_SETTLE_MS 40
// #define SWITCH_OUTPUT_VOLTAGE_SETTLE_MS 100
//Temporary, for power supply (which has 8A max)!
#define SWITCH_FEEDBACK_SETTLE_MS 40
#define SWITCH_OUTPUT_VOLTAGE_SETTLE_MS 1200
#define INPUT_BATTERY_MIN_MV 19000
#define INPUT_BATTERY_MAX_MV 30000
#define SWITCH_ERROR_CURRENT_MA 30000

typedef enum {
    LV_BATTERY_INDEX = 0,
    SWITCH_1_VOLTAGE_INDEX,
    SWITCH_2_VOLTAGE_INDEX,
    SWITCH_1_CURRENT_INDEX,
    SWITCH_2_CURRENT_INDEX,
} powerAdcIndex_t;

typedef struct {
    PowerControlMeasurements_t measurements;
    bool readOk;
} powerDistributionSample_t;

typedef struct {
    flipFlopSwitch_t which;
    bool on;
    int64_t issuedUs;
} switchCommandNotification_t;

static const char* TAG = "PDStateCheck";

#define PROFET_CURRENT_RATIO 52000

#define SENSE_Resistor 2000

// I_actual = I_sensed * 52000
//V_sensed = I_sensed * 2000

//I_



static const selfPowerConfig powerAdcChannels[POWER_ADC_CHANNELS] = {
    [LV_BATTERY_INDEX] = {.ADCPin = 33, .R1 = 1000000, .R2 = 100000},
    [SWITCH_1_VOLTAGE_INDEX] = {.ADCPin = VN_Pin, .R1 = 1000000, .R2 = 100000},
    [SWITCH_2_VOLTAGE_INDEX] = {.ADCPin = VP_Pin, .R1 = 1000000, .R2 = 100000},
    [SWITCH_1_CURRENT_INDEX] = {.ADCPin = 34, .R1 = 47300, .R2 = 4700},
    [SWITCH_2_CURRENT_INDEX] = {.ADCPin = 35, .R1 = 47300, .R2 = 4700},
};

static QueueHandle_t latestSampleQueue;
static QueueHandle_t switchCommandQueue;
static int powerDistributionNodeId;

bool isValidBatteryVoltage(int32_t voltage_mV) {
    return voltage_mV >= INPUT_BATTERY_MIN_MV && voltage_mV <= INPUT_BATTERY_MAX_MV;
}

static int switchIndex(flipFlopSwitch_t which) {
    switch (which) {
        case FLIP_FLOP_SWITCH_1: return 0;
        case FLIP_FLOP_SWITCH_2: return 1;
        default: return -1;
    }
}

static uint32_t switchFault(flipFlopSwitch_t which) {
    return which == FLIP_FLOP_SWITCH_1 ? PD_LOG_FAULT_SWITCH_1 : PD_LOG_FAULT_SWITCH_2;
}

static uint32_t switchOvercurrentFault(flipFlopSwitch_t which) {
    return switchFault(which) | (which == FLIP_FLOP_SWITCH_1 ? PD_LOG_FAULT_SWITCH_1_OVERCURRENT
                                                               : PD_LOG_FAULT_SWITCH_2_OVERCURRENT);
}

static flipFlopSwitch_t chargedSwitch(void) {
    return prechargeSwitch == FLIP_FLOP_SWITCH_1 ? FLIP_FLOP_SWITCH_2 : FLIP_FLOP_SWITCH_1;
}

static bool stateExpectsSwitchOn(PDState_t state, flipFlopSwitch_t which) {
    switch (state) {
        case PD_STATE_OFF: return false;
        case PD_STATE_PRECHARGE: return which == prechargeSwitch;
        case PD_STATE_ON: return true;
        default: return false;
    }
}

static bool sampleReadOk(const selfPowerStatus_t* statuses) {
    for (int i = 0; i < POWER_ADC_CHANNELS; ++i) {
        if (statuses[i] != READ_SUCCESS) return false;
    }
    return true;
}

static bool initializationOk(const selfPowerStatus_t* statuses) {
    for (int i = 0; i < POWER_ADC_CHANNELS; ++i) {
        if (statuses[i] == INIT_FAILURE) return false;
    }
    return true;
}

static void reportReadFailure(const selfPowerStatus_t* statuses, bool* alreadyReported) {
    if (*alreadyReported) {
        (void)powerDistributionRequestSafetyDisableWithFault("power-distribution ADC read failed", PD_LOG_FAULT_ADC,
                                                              -1, -1);
        return;
    }
    for (int i = 0; i < POWER_ADC_CHANNELS; ++i) {
        if (statuses[i] != READ_SUCCESS) {
            ESP_LOGE(TAG, "invalid voltage reading: slot %d status %d", i, statuses[i]);
        }
    }
    *alreadyReported = true;
    (void)powerDistributionRequestSafetyDisableWithFault("power-distribution ADC read failed", PD_LOG_FAULT_ADC,
                                                          -1, -1);
}

static void processSwitchCommands(int64_t feedbackDeadlineUs[2], int64_t outputVoltageDeadlineUs[2],
                                  int64_t currentErrorDeadlineUs[2]) {
    switchCommandNotification_t command;
    while (xQueueReceive(switchCommandQueue, &command, 0) == pdPASS) {
        const int index = switchIndex(command.which);
        if (index < 0) continue;

        if (command.on) {
            feedbackDeadlineUs[index] = command.issuedUs + (int64_t)SWITCH_FEEDBACK_SETTLE_MS * 1000;
            outputVoltageDeadlineUs[index] = command.issuedUs + (int64_t)SWITCH_OUTPUT_VOLTAGE_SETTLE_MS * 1000;
            currentErrorDeadlineUs[index] = command.which == chargedSwitch()
                                                ? command.issuedUs + chargedSwitchGracePeriod_US
                                                : 0;
        } else {
            feedbackDeadlineUs[index] = 0;
            outputVoltageDeadlineUs[index] = 0;
            currentErrorDeadlineUs[index] = 0;
        }
    }
}

static bool validateSwitchFeedback(PDState_t state, flipFlopSwitch_t which, bool isOn, int64_t now,
                                   const int64_t feedbackDeadlineUs[2]) {
    const int index = switchIndex(which);
    const bool expectedOn = stateExpectsSwitchOn(state, which);
    if (isOn == expectedOn) return true;
    if (expectedOn && index >= 0 && now < feedbackDeadlineUs[index]) return true;

    (void)powerDistributionRequestSafetyDisableWithFault("switch feedback does not match power-distribution state",
                                                         switchFault(which), -1, -1);
    return false;
}

static bool validateSwitchVoltage(PDState_t state, flipFlopSwitch_t which, int32_t voltage_mV,
                                  int64_t now, const int64_t outputVoltageDeadlineUs[2]) {
    if (!stateExpectsSwitchOn(state, which)) return true;

    const int index = switchIndex(which);
    if (voltage_mV > INPUT_BATTERY_MAX_MV) {
        (void)powerDistributionRequestSafetyDisableWithFault("enabled switch output voltage above maximum",
                                                             switchFault(which), -1, -1);
        return false;
    }
    if (index >= 0 && now < outputVoltageDeadlineUs[index]) return true;
    if (isValidBatteryVoltage(voltage_mV)) return true;

    (void)powerDistributionRequestSafetyDisableWithFault("invalid voltage on enabled switch output", switchFault(which),
                                                         -1, -1);
    return false;
}

static bool validateSwitchCurrent(PDState_t state, flipFlopSwitch_t which, int32_t current_mA, int64_t now,
                                  const int64_t currentErrorDeadlineUs[2]) {
    if (state == PD_STATE_OFF || current_mA <= SWITCH_ERROR_CURRENT_MA) return true;
    if (state == PD_STATE_PRECHARGE && which == chargedSwitch()) return true;

    const int index = switchIndex(which);
    if (index >= 0 && now < currentErrorDeadlineUs[index]) return true;

    const int32_t switch1Overcurrent_mA = which == FLIP_FLOP_SWITCH_1 ? current_mA : -1;
    const int32_t switch2Overcurrent_mA = which == FLIP_FLOP_SWITCH_2 ? current_mA : -1;
    (void)powerDistributionRequestSafetyDisableWithFault("switch overcurrent/error reported by telemetry",
                                                         switchOvercurrentFault(which), switch1Overcurrent_mA,
                                                         switch2Overcurrent_mA);
    return false;
}

static void validateSample(PDState_t state, const powerDistributionSample_t* sample, int64_t now,
                           const int64_t feedbackDeadlineUs[2], const int64_t outputVoltageDeadlineUs[2],
                           const int64_t currentErrorDeadlineUs[2]) {
    if (!sample->readOk) return;
    if (state != PD_STATE_OFF && !isValidBatteryVoltage(sample->measurements.battery_mV)) {
        (void)powerDistributionRequestSafetyDisableWithFault("invalid battery voltage", PD_LOG_FAULT_INPUT_BATTERY,
                                                              -1, -1);
    }

    (void)validateSwitchFeedback(state, FLIP_FLOP_SWITCH_1, sample->measurements.switch1On, now,
                                 feedbackDeadlineUs);
    (void)validateSwitchFeedback(state, FLIP_FLOP_SWITCH_2, sample->measurements.switch2On, now,
                                 feedbackDeadlineUs);
    (void)validateSwitchVoltage(state, FLIP_FLOP_SWITCH_1, sample->measurements.switch1Voltage_mV,
                                now, outputVoltageDeadlineUs);
    (void)validateSwitchVoltage(state, FLIP_FLOP_SWITCH_2, sample->measurements.switch2Voltage_mV,
                                now, outputVoltageDeadlineUs);
    (void)validateSwitchCurrent(state, FLIP_FLOP_SWITCH_1, sample->measurements.switch1Current_mA, now,
                                currentErrorDeadlineUs);
    (void)validateSwitchCurrent(state, FLIP_FLOP_SWITCH_2, sample->measurements.switch2Current_mA, now,
                                currentErrorDeadlineUs);
}

static void stateCheckTask(void* arg) {
    (void)arg;
    int64_t feedbackDeadlineUs[2] = {0};
    int64_t outputVoltageDeadlineUs[2] = {0};
    int64_t currentErrorDeadlineUs[2] = {0};
    bool readFailureReported = false;

    for (;;) {
        int32_t readings[POWER_ADC_CHANNELS];
        selfPowerStatus_t statuses[POWER_ADC_CHANNELS];
        powerDistributionSample_t sample = {0};

        processSwitchCommands(feedbackDeadlineUs, outputVoltageDeadlineUs, currentErrorDeadlineUs);
        collectSelfPowerAllmV(readings, statuses);
        selfPowerStatusCheck(statuses, POWER_ADC_CHANNELS, powerDistributionNodeId);
        sample.readOk = sampleReadOk(statuses);
        if (!sample.readOk) {
            reportReadFailure(statuses, &readFailureReported);
        } else {
            readFailureReported = false;
            sample.measurements.battery_mV = readings[LV_BATTERY_INDEX];
            sample.measurements.switch1Voltage_mV = readings[SWITCH_1_VOLTAGE_INDEX];
            sample.measurements.switch2Voltage_mV = readings[SWITCH_2_VOLTAGE_INDEX];
            sample.measurements.switch1Current_mA = readings[SWITCH_1_CURRENT_INDEX];
            sample.measurements.switch2Current_mA = readings[SWITCH_2_CURRENT_INDEX];
            sample.readOk = flipFlopTryReadState(FLIP_FLOP_SWITCH_1, &sample.measurements.switch1On) &&
                            flipFlopTryReadState(FLIP_FLOP_SWITCH_2, &sample.measurements.switch2On);
            if (!sample.readOk) {
                ESP_LOGE(TAG, "invalid switch feedback reading");
                (void)powerDistributionRequestSafetyDisableWithFault("switch feedback read failed", PD_LOG_FAULT_ADC,
                                                                      -1, -1);
            }
        }

        if (sample.readOk) {
            validateSample(powerDistributionGetState(), &sample, esp_timer_get_time(), feedbackDeadlineUs,
                           outputVoltageDeadlineUs, currentErrorDeadlineUs);
        }
        (void)xQueueOverwrite(latestSampleQueue, &sample);
        vTaskDelay(pdMS_TO_TICKS(POWER_STATE_CHECK_PERIOD_MS));
    }
}

bool powerDistributionGetLatestMeasurements(PowerControlMeasurements_t* measurements) {
    powerDistributionSample_t sample;
    if (!measurements || !latestSampleQueue || xQueuePeek(latestSampleQueue, &sample, 0) != pdPASS) return false;
    *measurements = sample.measurements;
    return sample.readOk;
}

bool powerDistributionStateCheckNotifySwitchCommand(flipFlopSwitch_t which, bool on) {
    const switchCommandNotification_t command = {.which = which, .on = on, .issuedUs = esp_timer_get_time()};
    return switchCommandQueue && xQueueSend(switchCommandQueue, &command, 0) == pdPASS;
}

bool powerDistributionStateCheckStart(int nodeId) {
    selfPowerStatus_t initStatuses[POWER_ADC_CHANNELS];
    initializeSelfPower(powerAdcChannels, POWER_ADC_CHANNELS, 1, initStatuses);
    selfPowerStatusCheck(initStatuses, POWER_ADC_CHANNELS, nodeId);
    if (!initializationOk(initStatuses)) {
        ESP_LOGE(TAG, "power-distribution ADC initialization failed");
        return false;
    }

    powerDistributionNodeId = nodeId;

    latestSampleQueue = xQueueCreate(1, sizeof(powerDistributionSample_t));
    switchCommandQueue = xQueueCreate(4, sizeof(switchCommandNotification_t));
    if (!latestSampleQueue || !switchCommandQueue) {
        ESP_LOGE(TAG, "failed to create state-check queues");
        return false;
    }
    return xTaskCreate(stateCheckTask, "PDStateCheck", 4096, NULL, 5, NULL) == pdPASS;
}
