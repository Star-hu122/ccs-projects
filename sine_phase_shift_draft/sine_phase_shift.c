/*
 * Copyright (c) 2021, Texas Instruments Incorporated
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

/**
 * ==========================================================================
 *  Programmable Phase Shifter — ISR Edition
 *  MSPM0G3507 @ LP-MSPM0G3507
 *
 *  Signal chain:
 *    Input -> ADC(PA27,769K) -> ADC ISR -> delay line -> DAC(PA15) -> Output
 *
 *  TIMER_0 ZERO events trigger ADC conversions at 769kHz.
 *  The ADC ISR processes each sample inline:
 *    read ADC → store in delay line → fractional-delay lookup → DAC write
 *
 *  Sample rate: 80MHz / 104 = 769.2kHz, ISR budget ~104 cycles per sample
 * ==========================================================================
 */

#include "ti_msp_dl_config.h"
#include "oled.h"
#include "key.h"
#include "string.h"

/* ==================== Constants ==================== */

#define BUSCLK_HZ               (80000000U)
#define SAMPLE_TIMER_PERIOD     (103U)   /* LOAD value; actual period = LOAD+1 = 104 cycles */
#define SAMPLE_RATE             ((float)BUSCLK_HZ / (float)(SAMPLE_TIMER_PERIOD ))

#define DEFAULT_FREQ_HZ         1000.0f
#define DEFAULT_PHASE_DEG       0.0f
#define HW_LATENCY_SAMPLES      0.5f

/* Frequency measurement calibration: COMP edge count has ~1.1% systematic error */
#define FREQ_CALIB_FACTOR        1.01123f

#define DELAY_LINE_SIZE         4096U
#define DELAY_MASK              (DELAY_LINE_SIZE - 1U)

#define DAC_MIDSCALE            2048U

/* Phase step modes */
#define PHASE_MODE_5            0
#define PHASE_MODE_45           1

/* Low-frequency task interval (~1s: 769k/64 = 12kHz ISR * 1s) */
#define LF_TASK_INTERVAL        12000

/* ==================== Global variables ==================== */

/* Frequency measurement — updated by TIMER_2 ISR (~1 Hz) */
static volatile uint32_t g_freq_hz      = (uint32_t)DEFAULT_FREQ_HZ;
static volatile bool     g_freq_updated = true;

/* Phase control */
static float   g_phase_deg  = DEFAULT_PHASE_DEG;
static uint8_t g_phase_mode = PHASE_MODE_5;

static const float g_phase_steps[] = {5.0f, 45.0f};

/* Sample counter for low-frequency task scheduling */
static volatile uint32_t g_sample_count = 0;

/* Delay line — circular history */
static uint16_t g_delay_line[DELAY_LINE_SIZE];
static uint32_t g_delay_idx = 0;

/* Precomputed total delay in Q16.16 fixed-point */
static uint32_t g_total_delay_q16;

/* ==================== Delay parameter update ==================== */

static void update_delay_params(void)
{
    float freq          = (float)(int32_t)g_freq_hz;
    float period_samp_f = SAMPLE_RATE / freq;
    float phase_ratio   = g_phase_deg / 720.0f;
    float total_delay_f = period_samp_f * (1.0f + phase_ratio) - HW_LATENCY_SAMPLES;

    if (total_delay_f < 0.0f) total_delay_f = 0.0f;
    if (total_delay_f > (float)(DELAY_LINE_SIZE - 1))
        total_delay_f = (float)(DELAY_LINE_SIZE - 1);

    g_total_delay_q16 = (uint32_t)(total_delay_f * 65536.0f + 0.5f);
}

/* ==================== Key handling ==================== */

static void handle_key(uint8_t key)
{
    if (key == KEY_NONE) return;

    switch (key) {
        case 5:  /* Increment */
            g_phase_deg += g_phase_steps[g_phase_mode];
            break;
        case 6:  /* Decrement */
            g_phase_deg -= g_phase_steps[g_phase_mode];
            break;
        case 7:  /* Mode toggle */
            g_phase_mode = (g_phase_mode == PHASE_MODE_5) ? PHASE_MODE_45 : PHASE_MODE_5;
            break;
        default:
            return;
    }

    while (g_phase_deg >= 360.0f) g_phase_deg -= 360.0f;
    while (g_phase_deg < 0.0f)    g_phase_deg += 360.0f;

    g_freq_updated = true;
}

/* ==================== OLED display update ==================== */

static void update_display(void)
{
    static uint32_t prev_freq  = 0xFFFFFFFF;
    static uint32_t prev_phase = 0xFFFFFFFF;
    static uint32_t prev_mode  = 0xFFFFFFFF;
    static bool     first_run  = true;
    bool            dirty      = false;

    if (first_run) {
        first_run = false;
        dirty     = true;
        OLED_ShowString(0, 0, (u8 *)"PhaseShifter", 16, 1);
        OLED_ShowString(0, 16, (u8 *)"F:", 16, 1);
        OLED_ShowString(72, 16, (u8 *)"Hz", 16, 1);
        OLED_ShowString(0, 32, (u8 *)"P:", 16, 1);
        OLED_ShowString(56, 32, (u8 *)"deg", 16, 1);
        OLED_ShowString(0, 48, (u8 *)"S:", 16, 1);
        OLED_ShowString(48, 48, (u8 *)"deg", 16, 1);
    }

    if (g_freq_hz != prev_freq) {
        prev_freq = g_freq_hz;
        dirty     = true;
        memset(&OLED_GRAM[2][24], 0, 40);
        memset(&OLED_GRAM[3][24], 0, 40);
        OLED_ShowNum(24, 16, g_freq_hz, 5, 16, 1);
    }

    {
        uint32_t cur_phase = (uint32_t)g_phase_deg;
        if (cur_phase != prev_phase) {
            prev_phase = cur_phase;
            dirty      = true;
            memset(&OLED_GRAM[4][24], 0, 24);
            memset(&OLED_GRAM[5][24], 0, 24);
            OLED_ShowNum(24, 32, cur_phase, 3, 16, 1);
        }
    }

    if (g_phase_mode != prev_mode) {
        prev_mode = g_phase_mode;
        dirty     = true;
        memset(&OLED_GRAM[6][24], 0, 16);
        memset(&OLED_GRAM[7][24], 0, 16);
        OLED_ShowNum(24, 48, (uint32_t)g_phase_steps[g_phase_mode], 2, 16, 1);
    }

    if (dirty) {
        OLED_Refresh_DMA();
    }
}

/* ==================== ISRs ==================== */

/* TIMER_2 — 1s gate: read COMPARE_0 edge count, compute frequency */
void TIMER_2_INST_IRQHandler(void)
{
    switch (DL_TimerA_getPendingInterrupt(TIMER_2_INST)) {
        case DL_TIMER_IIDX_ZERO: {
            uint32_t cnt = DL_Timer_getTimerCount(COMPARE_0_INST);
            DL_TimerA_setTimerCount(COMPARE_0_INST, 0);
            g_freq_hz      = (uint32_t)((float)cnt * FREQ_CALIB_FACTOR + 0.5f);
            g_freq_updated = true;
            break;
        }
        default: break;
    }
}

/*
 * ADC ISR — inline delay-line processing, one sample per call.
 * Budget: ~104 cycles @ 80MHz / 769kHz.
 */
void ADC12_0_INST_IRQHandler(void)
{
    switch (DL_ADC12_getPendingInterrupt(ADC12_0_INST)) {
        case DL_ADC12_IIDX_MEM0_RESULT_LOADED: {
            uint16_t raw = DL_ADC12_getMemResult(ADC12_0_INST, DL_ADC12_MEM_IDX_0);

            /* Store to delay line (circular) */
            g_delay_line[g_delay_idx] = raw;

            /* Fractional-delay lookup in Q16.16 */
            uint32_t idx0     = g_total_delay_q16 >> 16;
            uint32_t frac_q16 = g_total_delay_q16 & 0xFFFF;

            uint32_t i0 = (g_delay_idx - idx0) & DELAY_MASK;
            uint32_t i1 = (i0 - 1) & DELAY_MASK;

            int32_t v0 = (int32_t)g_delay_line[i0];
            int32_t v1 = (int32_t)g_delay_line[i1];

            /* Linear interpolation: v0 + frac * (v1 - v0) */
            uint16_t output = (uint16_t)(v0 + (((v1 - v0) * (int32_t)frac_q16) >> 16));

            DL_DAC12_output12(DAC0, output);

            g_delay_idx = (g_delay_idx + 1) & DELAY_MASK;
            g_sample_count++;

            DL_ADC12_clearInterruptStatus(ADC12_0_INST,
                DL_ADC12_INTERRUPT_MEM0_RESULT_LOADED);
            break;
        }
        default: break;
    }
}

/* DMA ISR — OLED SPI (CH2) only */
void DMA_IRQHandler(void)
{
    DL_DMA_EVENT_IIDX iidx;
    while ((iidx = DL_DMA_getPendingInterrupt(DMA)) != DL_DMA_EVENT_IIDX_NO_INTR) {
        switch (iidx) {
            case DL_DMA_EVENT_IIDX_DMACH2:
                OLED_DMA_Handler();
                break;
            default:
                DL_DMA_clearInterruptStatus(DMA,
                    DL_DMA_INTERRUPT_CHANNEL2);
                break;
        }
    }
}

/* ==================== Main ==================== */

int main(void)
{
    SYSCFG_DL_init();

    NVIC_EnableIRQ(ADC12_0_INST_INT_IRQN);
    NVIC_EnableIRQ(TIMER_2_INST_INT_IRQN);
    NVIC_EnableIRQ(DMA_INT_IRQn);

    /* Start keyboard ADC sampling */
    DL_ADC12_startConversion(ADC12_KEY_INST);

    /* Initialize OLED */
    OLED_Init();
    OLED_DMA_Init();
    OLED_Clear();

    /* Initial delay-parameter computation */
    update_delay_params();

    /* Pre-fill delay line with mid-scale */
    for (uint32_t i = 0; i < DELAY_LINE_SIZE; i++) {
        g_delay_line[i] = DAC_MIDSCALE;
    }

    /* Start sampling — TIMER_0 ZERO events drive ADC conversions */
    DL_TimerG_startCounter(TIMER_0_INST);

    update_display();

    while (1) {
        if (g_freq_updated) {
            update_delay_params();
            g_freq_updated = false;
        }

        if (g_sample_count >= LF_TASK_INTERVAL) {
            g_sample_count = 0;
            handle_key(Key_Scan());
            update_display();
        }

        __WFE();
    }
}
