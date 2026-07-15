/*
 * Copyright (c) 2020, Texas Instruments Incorporated
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * *  Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * *  Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * *  Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "ti_msp_dl_config.h"
#include "adc.h"
#include <stdio.h>
#include <stdint.h>

/* DMA ADC 采样缓冲区（非 static，便于调试器直接查看） */
uint16_t g_adc_samples[ADC_SAMPLE_SIZE];
volatile bool g_adc_dma_done = false;

/* 周期计数法频率测量变量 */
static volatile uint32_t pulse_count = 0;
static volatile bool measure_ready = false;
static volatile uint32_t freq_hz = 0;

int fputc(int ch, FILE *f) {
    DL_UART_Main_transmitDataBlocking(UART_0_INST, (uint8_t)ch);
    return ch;
}

/* === UART 工具函数 === */

static void u32_to_str(uint32_t num, char *buf)
{
    char temp[12];
    int i = 0;
    if (num == 0) {
        buf[0] = '0'; buf[1] = '\0'; return;
    }
    while (num > 0) {
        temp[i++] = '0' + (char)(num % 10);
        num /= 10;
    }
    int j = 0;
    while (i > 0) buf[j++] = temp[--i];
    buf[j] = '\0';
}

void adc_send_string(const char *str)
{
    while (*str) {
        DL_UART_Main_transmitDataBlocking(UART_0_INST, *str++);
    }
}

void adc_print_u32(const char *prefix, uint32_t value, const char *suffix)
{
    char buf[12];
    adc_send_string(prefix);
    u32_to_str(value, buf);
    adc_send_string(buf);
    adc_send_string(suffix);
}


/* === ADC 初始化 === */

void adc_init(void)
{
    // uint32_t dacValue;
    // dacValue = (COMP_INST_DAC8_OUTPUT_VOLTAGE_mV * 255) / COMP_INST_REF_VOLTAGE_mV;
    // DL_COMP_setDACCode0(COMP_INST, dacValue);
    // DL_COMP_enable(COMP_INST);

    DL_DMA_setSrcAddr(DMA, DMA_CH0_CHAN_ID,
        (uint32_t)DL_ADC12_getFIFOAddress(ADC12_0_INST));
    DL_DMA_setDestAddr(DMA, DMA_CH0_CHAN_ID, (uint32_t)&g_adc_samples[0]);

    // DL_TimerG_setTimerCount(COMPARE_0_INST, 0);
    // DL_TimerG_startCounter(COMPARE_0_INST);

    NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);
    DL_TimerA_startCounter(TIMER_0_INST);
    NVIC_EnableIRQ(ADC12_0_INST_INT_IRQN);
}

/* === DMA 采样控制 === */

void adc_start_capture(void)
{
    g_adc_dma_done = false;

    DL_DMA_setTransferSize(DMA, DMA_CH0_CHAN_ID, ADC_FIFO_SAMPLES);
    DL_DMA_enableChannel(DMA, DMA_CH0_CHAN_ID);
    DL_ADC12_enableConversions(ADC12_0_INST);
    DL_ADC12_startConversion(ADC12_0_INST);
}

bool adc_is_done(void)
{
    return g_adc_dma_done;
}

void adc_stop_conversion(void)
{
    DL_ADC12_disableConversions(ADC12_0_INST);
}

const uint16_t *adc_get_samples(void)
{
    return g_adc_samples;
}

/* === 幅值计算（峰峰值法） === */

uint16_t adc_calc_amplitude_mv(void)
{
    uint16_t adc_max = 0;
    uint16_t adc_min = ADC_MAX_VALUE;

    for (int i = 0; i < ADC_SAMPLE_SIZE; i++) {
        uint16_t sample = g_adc_samples[i];
        if (sample > adc_max) adc_max = sample;
        if (sample < adc_min) adc_min = sample;
    }

    uint16_t peak_to_peak = adc_max - adc_min;
    uint16_t amplitude_raw = peak_to_peak / 2;
    return (uint16_t)((uint32_t)amplitude_raw * ADC_VREF_MV / ADC_MAX_VALUE);
}

/* === 周期计数法频率测量 API（保留） === */

bool adc_is_freq_ready(void)
{
    return measure_ready;
}

uint32_t adc_get_pulse_freq(void)
{
    measure_ready = false;
    freq_hz = (uint32_t)(pulse_count / TIME_WINDOW_SEC);
    return freq_hz;
}

void adc_clear_freq_ready(void)
{
    measure_ready = false;
}

/* === DMA 完成中断 === */

void ADC12_0_INST_IRQHandler(void)
{
    switch (DL_ADC12_getPendingInterrupt(ADC12_0_INST)) {
        case DL_ADC12_IIDX_DMA_DONE:
            g_adc_dma_done = true;
            break;
        default:
            break;
    }
    DL_ADC12_clearInterruptStatus(ADC12_0_INST,
        DL_ADC12_INTERRUPT_DMA_DONE |
        DL_ADC12_INTERRUPT_MEM0_RESULT_LOADED);
}

/* === 时间窗口定时器中断（周期计数法） === */

// void TIMER_0_INST_IRQHandler(void)
// {
//     switch (DL_TimerA_getPendingInterrupt(TIMER_0_INST))
//     {
//         case DL_TIMERA_IIDX_ZERO:
//             DL_TimerG_stopCounter(COMPARE_0_INST);
//             pulse_count = DL_TimerG_getTimerCount(COMPARE_0_INST);
//             DL_TimerG_setTimerCount(COMPARE_0_INST, 0);
//             measure_ready = true;
//             DL_TimerG_startCounter(COMPARE_0_INST);
//             break;
//         default:
//             break;
//     }
// }
