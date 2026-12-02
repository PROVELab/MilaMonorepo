#include "pecan/pecan.h" // For simpleDataPoint
#include "myDefines.hpp"
#include "../../common/sensorHelper.hpp"

#ifdef __cplusplus
extern "C" {
#endif
//creates CANFrame array from this node. It stores data to be sent, and info for how to send

simpleDataPoint f0DataPoints [5]={
    { .min=-131072, .max=131071, .bits=18 },
    { .min=-131072, .max=131071, .bits=18 },
    { .min=-131072, .max=131071, .bits=18 },
    { .min=0, .max=1, .bits=1 },
    { .min=0, .max=1, .bits=1 },
};

simpleDataPoint f1DataPoints [3]={
    { .min=-131072, .max=131071, .bits=18 },
    { .min=-131072, .max=131071, .bits=18 },
    { .min=0, .max=6, .bits=3 },
};

CANFrame myframes[numFrames] = {
    {.numData = 5, .period = 500, .startingDataIndex=0, .dataInfo=f0DataPoints},
    {.numData = 3, .period = 500, .startingDataIndex=5, .dataInfo=f1DataPoints},
};

#ifdef __cplusplus
}
#endif
