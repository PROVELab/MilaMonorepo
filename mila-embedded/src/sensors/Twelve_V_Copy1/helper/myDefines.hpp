#ifndef Twelve_V_DATA_H
#define Twelve_V_DATA_H
//defines constants specific to Twelve_V
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h> // For size_t
#define myId 12
#define numFrames 1
#define node_numData 6

#ifdef __cplusplus
extern "C" {
#endif

int32_t collect_Coolant_Freq_kHz(bool* cancelFrameSend);
int32_t collect_CoolantDutyCycle(bool* cancelFrameSend);
int32_t collect_CoolantDriver_Fault(bool* cancelFrameSend);
int32_t collect_CoolantAvgCurrent_mA(bool* cancelFrameSend);
int32_t collect_CoolantPeakToAvg_mA(bool* cancelFrameSend);
int32_t collect_HAL_Effect_Current_mA(bool* cancelFrameSend);

#ifdef __cplusplus
}
#endif

#define dataCollectorsList collect_Coolant_Freq_kHz, collect_CoolantDutyCycle, collect_CoolantDriver_Fault, collect_CoolantAvgCurrent_mA, collect_CoolantPeakToAvg_mA, collect_HAL_Effect_Current_mA

#endif
