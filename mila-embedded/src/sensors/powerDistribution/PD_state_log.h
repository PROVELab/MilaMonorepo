#ifndef POWER_DISTRIBUTION_PD_STATE_LOG_H
#define POWER_DISTRIBUTION_PD_STATE_LOG_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    PD_STATE_OFF,
    PD_STATE_PRECHARGE,
    PD_STATE_ON,
} PDState_t;

enum {
    PD_LOG_FAULT_INPUT_BATTERY = 1U << 0,
    PD_LOG_FAULT_SWITCH_1 = 1U << 1,
    PD_LOG_FAULT_SWITCH_2 = 1U << 2,
    PD_LOG_FAULT_PRECHARGE = 1U << 3,
    PD_LOG_FAULT_ADC = 1U << 4,
    PD_LOG_FAULT_SWITCH_1_OVERCURRENT = 1U << 5,
    PD_LOG_FAULT_SWITCH_2_OVERCURRENT = 1U << 6,
};

/* A complete, coherent snapshot emitted by the one-Hz PD state logger. */
typedef struct {
    PDState_t state;
    bool switch1On;
    bool switch2On;
    bool measurementsReadOk;
    int32_t battery_mV;
    int32_t switch1Voltage_mV;
    int32_t switch2Voltage_mV;
    int32_t switch1Current_mA;
    int32_t switch2Current_mA;
    uint32_t latchedFaults;
    int32_t inputBatteryFault_mV;
    int32_t prechargeFailureVoltage_mV;
    int32_t switch1Overcurrent_mA;
    int32_t switch2Overcurrent_mA;
} PDStateLog_t;

/** Start the task that formats periodic power-distribution state logs. */
bool PDStateLogStart(void);

/** Submit the controller's latest one-second state snapshot for logging. */
bool PDStateLogSubmit(const PDStateLog_t* state);

#endif
