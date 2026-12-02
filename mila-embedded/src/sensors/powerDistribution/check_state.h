#ifndef POWER_DISTRIBUTION_CHECK_STATE_H
#define POWER_DISTRIBUTION_CHECK_STATE_H

#include "powerControl.h"
#include "flipFlop.h"

bool isValidBatteryVoltage(int32_t voltage_mV);

/** Initialize ADC sampling and start the 10 ms power-distribution state checker. */
bool powerDistributionStateCheckStart(int nodeId);

/** Copy the most recently published complete sample. False means no valid sample is available. */
bool powerDistributionGetLatestMeasurements(PowerControlMeasurements_t* measurements);

/**
 * Record a successful switch command. The state checker permits the feedback
 * pin and output voltage to settle for their respective configurable windows
 * after an enable command.
 */
bool powerDistributionStateCheckNotifySwitchCommand(flipFlopSwitch_t which, bool on);

#endif
