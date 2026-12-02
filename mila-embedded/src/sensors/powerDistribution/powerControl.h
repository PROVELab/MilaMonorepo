#ifndef POWER_DISTRIBUTION_POWER_CONTROL_H
#define POWER_DISTRIBUTION_POWER_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#include "PD_state_log.h"
#include "flipFlop.h"

/*
 * Select the switch used to precharge the other output.  Override this at
 * build time (for example, -DprechargeSwitch=FLIP_FLOP_SWITCH_2) when the
 * hardware configuration uses Switch 2 for precharge.
 */
#ifndef prechargeSwitch
#define prechargeSwitch FLIP_FLOP_SWITCH_1
#endif

/* Grace period for error-current reports immediately after enabling the
 * switch that was charged during precharge. */
#ifndef chargedSwitchGracePeriod_US
#define chargedSwitchGracePeriod_US 20000
#endif

typedef struct {
    int32_t battery_mV;
    int32_t switch1Voltage_mV;
    int32_t switch2Voltage_mV;
    int32_t switch1Current_mA;
    int32_t switch2Current_mA;
    bool switch1On;
    bool switch2On;
} PowerControlMeasurements_t;

typedef bool (*PowerControlReadMeasurementsFn)(PowerControlMeasurements_t* measurements);

/** Queue an enable request for the power-distribution safety controller. */
bool powerDistributionRequestEnable(void);

/** Queue a disable request for the power-distribution safety controller. */
bool powerDistributionRequestDisable(void);

/** Queue one safety disable request; reason must remain valid until it is handled. */
bool powerDistributionRequestSafetyDisable(const char* reason);

/** Queue one safety disable request with fault bits and optional recorded overcurrent values. */
bool powerDistributionRequestSafetyDisableWithFault(const char* reason, uint32_t fault,
                                                    int32_t switch1Overcurrent_mA,
                                                    int32_t switch2Overcurrent_mA);

/** Create the safety-controller task after the ADC and flip-flops are ready. */
bool powerDistributionControlStart(PowerControlReadMeasurementsFn readMeasurements);

/** Return the controller's current primary state. */
PDState_t powerDistributionGetState(void);

#endif
