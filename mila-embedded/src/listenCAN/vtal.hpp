#pragma once
#include "bms_DATA.hpp"

void printCellVoltages(int su, const uint8_t row[8]);
 

void decode(unsigned id, const uint8_t *d, int len);

BmsData bmsGet();