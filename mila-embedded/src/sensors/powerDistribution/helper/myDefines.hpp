#ifndef powerDistribution_DATA_H
#define powerDistribution_DATA_H
//defines constants specific to powerDistribution
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h> // For size_t
#define myId 10
#define numFrames 2
#define node_numData 8

#define SENSOR_HAS_COMMANDS

#ifdef __cplusplus
extern "C" {
#endif

// ----- setCoolantDutyCycle -----
typedef struct __attribute__((packed)) {
    int32_t dutyCycle;
} setCoolantDutyCycle_args_t;

void onsetCoolantDutyCycle(setCoolantDutyCycle_args_t args);

// ----- setCoolantFrequency_HZ -----
typedef struct __attribute__((packed)) {
    int32_t frequency_HZ;
} setCoolantFrequency_HZ_args_t;

void onsetCoolantFrequency_HZ(setCoolantFrequency_HZ_args_t args);

int32_t collect_LV_Battery_mV(bool* cancelFrameSend);
int32_t collect_Switch_1_mV(bool* cancelFrameSend);
int32_t collect_Switch_2_mV(bool* cancelFrameSend);
int32_t collect_Switch_1_On(bool* cancelFrameSend);
int32_t collect_Switch_2_On(bool* cancelFrameSend);
int32_t collect_Switch_1_mA(bool* cancelFrameSend);
int32_t collect_Switch_2_mA(bool* cancelFrameSend);
int32_t collect_PD_State(bool* cancelFrameSend);

#ifdef __cplusplus
}
#endif

#define SENSOR_MAX_RECV_DATA_FIELDS 1
#define SENSOR_RECV_MASK_BITS 1

#define dataCollectorsList collect_LV_Battery_mV, collect_Switch_1_mV, collect_Switch_2_mV, collect_Switch_1_On, collect_Switch_2_On, collect_Switch_1_mA, collect_Switch_2_mA, collect_PD_State

#endif
