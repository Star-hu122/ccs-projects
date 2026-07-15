#ifndef DAC_H
#define DAC_H

#include <stdint.h>

#define DDS_SAMPLE_RATE_HZ  200000
#define DDS_TABLE_SIZE      4096
#define DDS_PHASE_ACC_BITS  32

#define DAC_VREF_MV         3300
#define DAC_MAX_CODE        4095

void dac_init(void);
void dac_set_signal(uint32_t freq_hz, uint16_t vpp_mv);
void dac_start(void);
void dac_stop(void);

#endif
