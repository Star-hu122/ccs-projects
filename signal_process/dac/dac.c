#include "ti_msp_dl_config.h"
#include "dac.h"
#include "wave_table.h"

static volatile uint32_t dds_phase_acc = 0;
static volatile uint32_t dds_freq_word = 0;
static volatile uint16_t amplitude_scale = DAC_MAX_CODE;
static volatile bool dds_running = false;

void TIMER_1_INST_IRQHandler(void)
{
    switch (DL_TimerA_getPendingInterrupt(TIMER_1_INST)) {
        case DL_TIMERA_IIDX_ZERO:
            if (dds_running) {
                dds_phase_acc += dds_freq_word;
                uint16_t index = (dds_phase_acc >> 20) & 0xFFF;
                DAC0->DATA0 = (uint16_t)(((uint32_t)sine_table[index] * amplitude_scale) >> 12);
            }
            break;
        default:
            break;
    }
}

void dac_init(void)
{
    dds_phase_acc = 0;
    dds_freq_word = 0;
    DAC0->DATA0 = MIDPOINT;
    DL_DAC12_enable(DAC0);
}

void dac_set_signal(uint32_t freq_hz, uint16_t vpp_mv)
{
    if (freq_hz > DDS_SAMPLE_RATE_HZ / 2) {
        freq_hz = DDS_SAMPLE_RATE_HZ / 2;
    }

    uint32_t fw = (uint32_t)(((uint64_t)freq_hz << 32) / DDS_SAMPLE_RATE_HZ);

    uint16_t scale = (uint16_t)(((uint32_t)vpp_mv * DAC_MAX_CODE) / DAC_VREF_MV);

    __disable_irq();
    dds_freq_word = fw;
    amplitude_scale = scale;
    __enable_irq();
}

void dac_start(void)
{
    dds_running = true;
    DL_TimerA_startCounter(TIMER_1_INST);
    NVIC_EnableIRQ(TIMER_1_INST_INT_IRQN);
}

void dac_stop(void)
{
    dds_running = false;
    NVIC_DisableIRQ(TIMER_1_INST_INT_IRQN);
    DL_TimerA_stopCounter(TIMER_1_INST);
    DAC0->DATA0 = MIDPOINT;
}
