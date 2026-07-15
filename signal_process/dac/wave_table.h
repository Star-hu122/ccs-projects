#ifndef DAC_WAVE_TABLE_H
#define DAC_WAVE_TABLE_H

#include <stdint.h>

#define TABLE_SIZE  4096
#define MIDPOINT    2048
#define AMPLITUDE   2047

extern const uint16_t sine_table[TABLE_SIZE];

#endif
