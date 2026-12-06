#ifndef BMS_DATA_H
#define BMS_DATA_H

#include <stdint.h>

#define BMS_SU_COUNT      4
#define BMS_CELLS_PER_SU  64
#define BMS_CELL_EMPTY    0xFFFF

void bmsPrintTask(void *pvParameters);

struct BmsData {
    // 0x34C (844) raw
    uint8_t  raw844[8];

    // 0x355 (853)
    uint16_t soc;               // %
    uint16_t soh;               // %
    float    socHiRes;          // %

    // 0x356 (854)
    float    packVoltage;       // V
    float    packCurrent;       // A
    float    packTemp;          // C

    // 0x35A (858)  bit i = nm[i] ACTIVE:
    // 0 HiV,1 LoV,2 HiT,3 LoT,4 HiT_chg,5 LoT_chg,6 HiI_dis,7 HiI_chg,
    // 8 Contactor,9 Short,10 BMSint,11 Imbalance
    uint16_t alarms;
    uint16_t warnings;

    // 0x35E (862)
    char     manufacturer[9];

    // 0x35F (863)
    uint8_t  fwMajor;
    uint8_t  fwMinor;
    uint16_t onlineCapacityAh;

    // 0x360 (864) raw
    uint8_t  raw864[8];

    // 0x372 (882)
    uint16_t modulesOnline;
    uint16_t modulesBlockCharge;
    uint16_t modulesBlockDischarge;
    uint16_t modulesOffline;

    // 0x373 (883)
    uint16_t cellMin_mV;
    uint16_t cellMax_mV;
    uint16_t cellDelta_mV;
    float    tempMinC;
    float    tempMaxC;

    // 0x374..0x377 (884..887)
    char     minCellVLoc[9];
    char     maxCellVLoc[9];
    char     minTempLoc[9];
    char     maxTempLoc[9];

    // 0x378 (888)
    float    energyInKwh;
    float    energyOutKwh;

    // 0x379 (889)
    uint16_t installedCapacityAh;

    // 0x380 / 0x381 (896/897)
    char     serial1[9];
    char     serial2[9];

    // Cell voltages per slave unit, in mV. BMS_CELL_EMPTY = never received / empty slot
    uint16_t cell_mV[BMS_SU_COUNT][BMS_CELLS_PER_SU];

    /*

        BmsData b = bmsGet();
            for (int su = 0; su < BMS_SU_COUNT; su++)
                for (int c = 0; c < BMS_CELLS_PER_SU; c++)
                    if (b.cell_mV[su][c] != BMS_CELL_EMPTY)
                        printf("SU %d Cell %d: %.3f V\n", su + 1, c + 1, b.cell_mV[su][c] / 1000.0);
    
    */
  
};

// Call from the CAN rx task for every packet (updates the stored struct)

// Call from anywhere: returns a copy of the latest data
//BmsData bmsGet();

#endif
