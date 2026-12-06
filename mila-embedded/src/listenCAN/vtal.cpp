// vtal.cpp - decoder. Same decode() / printCellVoltages() names as before,
// but they store into the BmsData struct instead of printing.
#include <cstdint>
#include <cstring>
#include "freertos/FreeRTOS.h"
#include "bms_DATA.hpp"

#define CURRENT_OFFSET 8192   // set 0 for the real log (plain signed)


static BmsData g_bms = []{
    BmsData b{};
    memset(b.cell_mV, 0xFF, sizeof(b.cell_mV));   // all cells = BMS_CELL_EMPTY
    return b;
}();
static portMUX_TYPE g_bmsMux = portMUX_INITIALIZER_UNLOCKED;

BmsData bmsGet()
{
    BmsData copy;
    portENTER_CRITICAL(&g_bmsMux);
    copy = g_bms;
    portEXIT_CRITICAL(&g_bmsMux);
    return copy;
}

static unsigned u16(const uint8_t *d, int o) { return d[o] | (d[o + 1] << 8); }
static unsigned u32(const uint8_t *d, int o) { return u16(d, o) | ((unsigned)u16(d, o + 2) << 16); }

static void text(const uint8_t *d, int len, char *s)   // s holds 9 bytes
{
    int n = 0;
    for (int i = 0; i < len && i < 8; i++)
        if (d[i] >= 32 && d[i] < 127) s[n++] = d[i];
    s[n] = 0;
}

// su is 1..4 (as passed by getPacket)
void printCellVoltages(int su, const uint8_t row[8])
{
    if (su < 1 || su > BMS_SU_COUNT) return;
    portENTER_CRITICAL(&g_bmsMux);
    for (int i = 0; i < 4; i++) {
        uint16_t raw = row[i * 2] | (row[i * 2 + 1] << 8);   // little-endian
        if (raw != 0xFFFF)                                    // empty slot: keep previous
            g_bms.cell_mV[su - 1][i] = raw;
    }
    portEXIT_CRITICAL(&g_bmsMux);
}

void decode(unsigned id, const uint8_t *d, int len)
{
    BmsData &b = g_bms;
    portENTER_CRITICAL(&g_bmsMux);

    switch (id) {
    case 844:
        memset(b.raw844, 0, 8);
        memcpy(b.raw844, d, len < 8 ? len : 8);
        break;

    case 853:
        if (len < 6) break;
        b.soc      = u16(d, 0);
        b.soh      = u16(d, 2);
        b.socHiRes = u16(d, 4) * 0.01f;
        break;

    case 854:
        if (len < 4) break;
        b.packVoltage = u16(d, 0) * 0.01f;
        b.packCurrent = ((int)u16(d, 2) - CURRENT_OFFSET) * 0.1f;
        if (len >= 6) b.packTemp = (int16_t)u16(d, 4) * 0.1f;
        break;

    case 858: {
        if (len < 8) break;
        static const uint8_t by[12]  = {0,0,0,1,1,1,1,2,2,2,2,3};
        static const uint8_t pos[12] = {2,4,6,0,2,4,6,0,2,4,6,0};
        uint16_t al = 0, wa = 0;
        for (int i = 0; i < 12; i++) {
            if (((d[by[i]]     >> pos[i]) & 3) == 1) al |= (1u << i);
            if (((d[4 + by[i]] >> pos[i]) & 3) == 1) wa |= (1u << i);
        }
        b.alarms = al;
        b.warnings = wa;
        break;
    }

    case 862: text(d, len, b.manufacturer); break;

    case 863:
        if (len < 6) break;
        b.fwMajor = d[3];
        b.fwMinor = d[2];
        b.onlineCapacityAh = u16(d, 4);
        break;

    case 864:
        memset(b.raw864, 0, 8);
        memcpy(b.raw864, d, len < 8 ? len : 8);
        break;

    case 882:
        if (len < 8) break;
        b.modulesOnline         = u16(d, 0);
        b.modulesBlockCharge    = u16(d, 2);
        b.modulesBlockDischarge = u16(d, 4);
        b.modulesOffline        = u16(d, 6);
        break;

    case 883:
        if (len < 8) break;
        b.cellMin_mV   = u16(d, 0);
        b.cellMax_mV   = u16(d, 2);
        b.cellDelta_mV = b.cellMax_mV - b.cellMin_mV;
        b.tempMinC     = u16(d, 4) - 273.15f;
        b.tempMaxC     = u16(d, 6) - 273.15f;
        break;

    case 884: text(d, len, b.minCellVLoc); break;
    case 885: text(d, len, b.maxCellVLoc); break;
    case 886: text(d, len, b.minTempLoc);  break;
    case 887: text(d, len, b.maxTempLoc);  break;

    case 888:
        if (len < 8) break;
        b.energyInKwh  = u32(d, 0) * 0.1f;
        b.energyOutKwh = u32(d, 4) * 0.1f;
        break;

    case 889:
        if (len < 2) break;
        b.installedCapacityAh = u16(d, 0);
        break;

    case 896: text(d, len, b.serial1); break;
    case 897: text(d, len, b.serial2); break;

    default: break;
    }

    portEXIT_CRITICAL(&g_bmsMux);
}
