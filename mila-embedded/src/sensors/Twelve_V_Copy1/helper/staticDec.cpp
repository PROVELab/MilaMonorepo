#include "pecan/pecan.h" // For simpleDataPoint
#include "myDefines.hpp"
#include "../../common/sensorHelper.hpp"

#ifdef __cplusplus
extern "C" {
#endif
//creates CANFrame array from this node. It stores data to be sent, and info for how to send

simpleDataPoint f0DataPoints [6]={
    { .min=0, .max=255, .bits=8 },
    { .min=0, .max=100, .bits=7 },
    { .min=0, .max=1, .bits=1 },
    { .min=-32768, .max=32767, .bits=16 },
    { .min=0, .max=8191, .bits=13 },
    { .min=-262144, .max=262143, .bits=19 },
};

CANFrame myframes[numFrames] = {
    {.numData = 6, .period = 1000, .startingDataIndex=0, .dataInfo=f0DataPoints},
};

#ifdef __cplusplus
}
#endif
