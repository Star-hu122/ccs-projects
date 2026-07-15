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
 *  Programmable Phase Shifter
 *  MSPM0G3507 @ LP-MSPM0G3507
 *
 *  Signal chain:
 *    Input -> ADC(PA27,100K) -> Ring buffer -> Delay line -> DAC(PA15,100K) -> Output
 *
 *  Frequency measurement:
 *    COMP_0 comparator + COMPARE_0 edge counter + TIMER_2 1s gate
 *
 *  All per-sample math is fixed-point integer — no float in the hot path.
 * ==========================================================================
 */

#include "ti_msp_dl_config.h"

/* ==================== Constants ==================== */

#define FREQ_CALIB_FACTOR       1.01123f

#define SAMPLE_RATE             (100000.0f)
#define DEFAULT_FREQ_HZ         1000.0f
#define DEFAULT_PHASE_DEG       370.0f
#define HW_LATENCY_SAMPLES      1.4f

/* Delay line: 4096 samples @ 100KHz = 40.96ms window, covers 100Hz full cycle.
   Must be power of 2 for fast & masking instead of slow % operator. */
#define DELAY_LINE_SIZE         4096U
#define DELAY_MASK              (DELAY_LINE_SIZE - 1U)

/* Ring buffer between ADC ISR and main loop */
#define RING_SIZE               16U
#define RING_MASK               (RING_SIZE - 1U)

/* UART timing */
#define UART_CHAR_DELAY         3000U

/* Frequency print interval (main loop iterations) */
#define FREQ_PRINT_INTERVAL     20000

/* ==================== Global variables ==================== */

/* Frequency measurement — updated by TIMER_2 ISR (~1 Hz) */
static volatile uint32_t g_freq_hz      = (uint32_t)DEFAULT_FREQ_HZ;
static volatile bool     g_freq_updated = true;   /* true on startup to force init */

/* Target phase shift (degrees), set by user */
static float g_phase_deg = DEFAULT_PHASE_DEG;

/* Ring buffer — ISR writes, main loop reads */
static volatile uint16_t g_ring[RING_SIZE];
static volatile uint32_t g_write_idx = 0;
static          uint32_t g_read_idx  = 0;

/* Delay line — circular history of ADC values */
static uint16_t g_delay_line[DELAY_LINE_SIZE];
static uint32_t g_delay_idx = 0;

/* Precomputed total delay in Q16.16 fixed-point.
   Recalculated only when frequency or phase changes. */
static uint32_t g_total_delay_q16;

/* ==================== UART helpers ==================== */

static void uart_putc(char c)
{
    DL_UART_Main_transmitData(UART_0_INST, c);
    delay_cycles(UART_CHAR_DELAY);
}

static void uart_print(const char *str)
{
    while (*str) uart_putc(*str++);
}

static void uart_print_int(int32_t val)
{
    char buf[12];
    int i = 0;
    uint32_t u = (val < 0) ? (uint32_t)(-val) : (uint32_t)val;
    if (val < 0) uart_putc('-');
    if (u == 0) { uart_putc('0'); return; }
    while (u) { buf[i++] = '0' + (u % 10); u /= 10; }
    while (i) uart_putc(buf[--i]);
}

/* ==================== Delay parameter update ==================== */

/*
 * Recompute g_total_delay_q16 from current frequency and phase.
 * Called from main loop when g_freq_updated is true.
 * Float math is OK here — this runs at ~1 Hz, not 100 KHz.
 */
static void update_delay_params(void)
{
    float freq          = (float)(int32_t)g_freq_hz;
    float period_samp_f = SAMPLE_RATE / freq;
    float phase_ratio   = g_phase_deg / 360.0f;
    float total_delay_f = period_samp_f * (1.0f + phase_ratio) - HW_LATENCY_SAMPLES;

    if (total_delay_f < 0.0f) total_delay_f = 0.0f;

    /* Clamp to DELAY_LINE_SIZE - 1 to keep lookback within buffer */
    if (total_delay_f > (float)(DELAY_LINE_SIZE - 1))
        total_delay_f = (float)(DELAY_LINE_SIZE - 1);

    /* Convert to Q16.16 fixed-point */
    g_total_delay_q16 = (uint32_t)(total_delay_f * 65536.0f + 0.5f);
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

/* ADC12_0 — store each conversion result into ring buffer */
void ADC12_0_INST_IRQHandler(void)
{
    switch (DL_ADC12_getPendingInterrupt(ADC12_0_INST)) {
        case DL_ADC12_IIDX_MEM0_RESULT_LOADED: {
            uint32_t next = (g_write_idx + 1) & RING_MASK;
            if (next != g_read_idx) {
                g_ring[g_write_idx] = DL_ADC12_getMemResult(ADC12_0_INST, DL_ADC12_MEM_IDX_0);
                g_write_idx = next;
            }
            DL_ADC12_clearInterruptStatus(ADC12_0_INST,
                DL_ADC12_INTERRUPT_MEM0_RESULT_LOADED);
            break;
        }
        default: break;
    }
}

/* ==================== Main ==================== */

int main(void)
{
    SYSCFG_DL_init();

    NVIC_EnableIRQ(TIMER_2_INST_INT_IRQN);
    NVIC_EnableIRQ(ADC12_0_INST_INT_IRQN);

    /* Initial delay-parameter computation */
    update_delay_params();

    uart_print("\r\n=== Phase Shifter START ===\r\n"
               "MSPM0G3507 | 100K | Fixed-Point\r\n"
               "=============================\r\n\r\n");

    uint32_t loop_cnt = 0;

    while (1) {

        /* ── Recompute delay params when frequency changes (~1 Hz) ── */
        if (g_freq_updated) {
            update_delay_params();
            g_freq_updated = false;
        }

        /* ── Stream processing: one sample in, one sample out ── */
        if (g_read_idx != g_write_idx) {

            /* 1. Read sample from ring buffer */
            uint16_t raw = g_ring[g_read_idx];
            g_read_idx = (g_read_idx + 1) & RING_MASK;

            /* 2. Store into delay line (circular, newest at g_delay_idx) */
            g_delay_line[g_delay_idx] = raw;

            /* 3. Fractional-delay lookup using fixed-point Q16.16 */
            uint32_t idx0    = g_total_delay_q16 >> 16;        /* Integer part */
            uint32_t frac_q16 = g_total_delay_q16 & 0xFFFF;    /* Fractional Q0.16 */

            uint32_t i0 = (g_delay_idx - idx0) & DELAY_MASK;
            uint32_t i1 = (i0 - 1) & DELAY_MASK;               /* i0-1 = one step older */

            int32_t v0 = (int32_t)g_delay_line[i0];
            int32_t v1 = (int32_t)g_delay_line[i1];

            /* Linear interpolation: v0 + frac * (v1 - v0), all in fixed-point */
            uint16_t output = (uint16_t)(v0 + (((v1 - v0) * (int32_t)frac_q16) >> 16));

            /* 4. Output to DAC */
            DL_DAC12_output12(DAC0, output);

            /* 5. Advance delay-line write pointer */
            g_delay_idx = (g_delay_idx + 1) & DELAY_MASK;
        }

        /* ── Periodic status print ── */
        // if (++loop_cnt >= FREQ_PRINT_INTERVAL) {
        //     loop_cnt = 0;
        //     uart_print("[Freq: ");
        //     uart_print_int((int32_t)g_freq_hz);
        //     uart_print(" Hz] [Phase: ");
        //     uart_print_int((int32_t)g_phase_deg);
        //     uart_print(" deg]\r\n");
        // }
    }
}
