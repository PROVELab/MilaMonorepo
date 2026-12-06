// bms_print.cpp - test task: prints the BmsData struct every 1.6 s
#include <stdio.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "bms_DATA.hpp"
#include "vtal.hpp"

static const char *ALARM_NAMES[12] = {
    "HiV", "LoV", "HiT", "LoT", "HiT_chg", "LoT_chg",
    "HiI_dis", "HiI_chg", "Contactor", "Short", "BMSint", "Imbalance"
};

static void printBms(const BmsData &b)
{
    printf("\n================ BMS ================\n");
    printf("SOC=%u%%  SOH=%u%%  SOC(hi-res)=%.2f%%\n", b.soc, b.soh, b.socHiRes);
    printf("Pack=%.2f V  Current=%.1f A  Temp=%.1f C\n", b.packVoltage, b.packCurrent, b.packTemp);

    // alarms / warnings
    bool any = false;
    for (int i = 0; i < 12; i++) {
        if (b.alarms   & (1u << i)) { printf("ALARM:   %s\n", ALARM_NAMES[i]); any = true; }
        if (b.warnings & (1u << i)) { printf("WARNING: %s\n", ALARM_NAMES[i]); any = true; }
    }
    if (!any) printf("No alarms or warnings\n");

    printf("Manufacturer: %s\n", b.manufacturer);
    printf("FW=%u.%u  OnlineCap=%u Ah  InstalledCap=%u Ah\n",
           b.fwMajor, b.fwMinor, b.onlineCapacityAh, b.installedCapacityAh);
    printf("Serial: %s%s\n", b.serial1, b.serial2);

    printf("Modules: Online=%u BlockCharge=%u BlockDischarge=%u Offline=%u\n",
           b.modulesOnline, b.modulesBlockCharge, b.modulesBlockDischarge, b.modulesOffline);
    printf("Cell: Min=%u mV Max=%u mV Delta=%u mV  Temp: Min=%.1f C Max=%.1f C\n",
           b.cellMin_mV, b.cellMax_mV, b.cellDelta_mV, b.tempMinC, b.tempMaxC);
    printf("MinCellV at: %s  MaxCellV at: %s  MinTemp at: %s  MaxTemp at: %s\n",
           b.minCellVLoc, b.maxCellVLoc, b.minTempLoc, b.maxTempLoc);
    printf("Energy: In=%.1f kWh  Out=%.1f kWh\n", b.energyInKwh, b.energyOutKwh);

    printf("raw844:");
    for (int i = 0; i < 8; i++) printf(" %u", b.raw844[i]);
    printf("\nraw864:");
    for (int i = 0; i < 8; i++) printf(" %u", b.raw864[i]);
    printf("\n");

    for (int su = 0; su < BMS_SU_COUNT; su++)
        for (int c = 0; c < 4; c++)
            if (b.cell_mV[su][c] != BMS_CELL_EMPTY)
                printf("SU %d Cell %d: %.3f V\n", su + 1, c + 1, b.cell_mV[su][c] / 1000.0);
}

void bmsPrintTask(void *pvParameters)
{
    for (;;) {
        BmsData b = bmsGet();          // copy of the latest data (locked inside)
        printBms(b);                   // print outside the lock
        vTaskDelay(pdMS_TO_TICKS(1600));
    }
}
