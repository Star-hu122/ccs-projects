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

#include "ti_msp_dl_config.h"
#include "dds_config.h"
#include "wave_tables.h"
#include "key.h"

// ========== DDS 全局变量 ==========
volatile uint32_t dds_freq_word = 0;
volatile uint32_t dds_phase_acc = 0;
volatile wave_type_t current_wave = WAVE_SINE;
volatile uint16_t amplitude_scale = AMPLITUDE_MAX;
volatile uint8_t  rect_duty = 20;
volatile const uint16_t *active_wave_table = sine_table;

// ========== 当前设置值（用于按键调节）==========
static uint32_t g_target_freq = 2000;      // Hz
static uint16_t g_target_amp_mv = 1650;    // mV
static uint8_t  g_target_duty = 20;        // %

// ========== 参数范围（若 dds_config.h 中已定义可删除）==========
#ifndef FREQ_MIN
#define FREQ_MIN    30
#define FREQ_MAX    200000
#endif
#ifndef AMP_MIN
#define AMP_MIN     100
#define AMP_MAX     3000
#endif
#ifndef DUTY_MIN
#define DUTY_MIN    10
#define DUTY_MAX    90
#endif

// ========== 定时器中断（DDS 核心，不变）==========
void TIMER_0_INST_IRQHandler(void)
{
    if (DL_TimerG_getPendingInterrupt(TIMER_0_INST) == DL_TIMER_IIDX_ZERO) {
        dds_phase_acc += dds_freq_word;
        uint16_t index = (dds_phase_acc >> 22) & 0x3FF;
        DAC0->DATA0 = (uint16_t)(((uint32_t)active_wave_table[index] * amplitude_scale) >> 12);
    }
}

// ========== DDS 控制函数（不变）==========
void dds_set_frequency(uint32_t freq_hz)
{
    if (freq_hz > DDS_SAMPLE_RATE_HZ / 2) freq_hz = DDS_SAMPLE_RATE_HZ / 2;
    __disable_irq();
    dds_freq_word = DDS_CALC_FREQ_WORD(freq_hz);
    __enable_irq();
}

void dds_set_waveform(wave_type_t wave)
{
    switch (wave) {
        case WAVE_SINE:   active_wave_table = sine_table;   break;
        case WAVE_SQUARE: active_wave_table = square_table; break;
        case WAVE_RECT:   active_wave_table = rect_table;   break;
    }
    current_wave = wave;
}

void dds_set_rect_duty(uint8_t duty_percent)
{
    if (duty_percent < 10) duty_percent = 10;
    if (duty_percent > 90) duty_percent = 90;
    rect_duty = duty_percent;
    generate_rect_table(duty_percent);
}

void dds_set_amplitude(uint16_t mv)
{
    if (mv < 100) mv = 100;
    if (mv > 3000) mv = 3000;
    uint16_t scale = (uint32_t)mv * AMPLITUDE_MAX / 3300;
    __disable_irq();
    amplitude_scale = scale;
    __enable_irq();
}

void dds_init(void)
{
    dds_phase_acc = 0;
    dds_set_frequency(g_target_freq);
    dds_set_amplitude(g_target_amp_mv);
    generate_rect_table(g_target_duty);
    current_wave = WAVE_SQUARE;
    active_wave_table = square_table ;
}

// ========== 按键处理回调 ==========
static uint32_t calc_freq_step(uint32_t freq)
{
    if (freq < 100)       return 1;
    else if (freq < 1000) return 10;
    else if (freq < 10000)return 100;
    else if (freq < 100000)return 1000;
    else                  return 10000;
}

static void on_key_pressed(uint8_t key_id)
{
    switch (key_id) {
        case KEY_FREQ_UP: {
            uint32_t step = calc_freq_step(g_target_freq);
            g_target_freq += step;
            if (g_target_freq > FREQ_MAX) g_target_freq = FREQ_MAX;
            dds_set_frequency(g_target_freq);
            break;
        }
        case KEY_FREQ_DOWN: {
            uint32_t step = calc_freq_step(g_target_freq);
            if (g_target_freq > step) g_target_freq -= step;
            else g_target_freq = FREQ_MIN;
            dds_set_frequency(g_target_freq);
            break;
        }
        case KEY_AMP_UP:
            if (g_target_amp_mv + 100 <= AMP_MAX) g_target_amp_mv += 100;
            else g_target_amp_mv = AMP_MAX;
            dds_set_amplitude(g_target_amp_mv);
            break;
        case KEY_AMP_DOWN:
            if (g_target_amp_mv >= 100 + AMP_MIN) g_target_amp_mv -= 100;
            else g_target_amp_mv = AMP_MIN;
            dds_set_amplitude(g_target_amp_mv);
            break;
        case KEY_DUTY_UP:
            if (g_target_duty + 5 <= DUTY_MAX) g_target_duty += 5;
            else g_target_duty = DUTY_MAX;
            dds_set_rect_duty(g_target_duty);
            if (current_wave == WAVE_RECT) active_wave_table = rect_table;
            break;
        case KEY_DUTY_DOWN:
            if (g_target_duty >= 5 + DUTY_MIN) g_target_duty -= 5;
            else g_target_duty = DUTY_MIN;
            dds_set_rect_duty(g_target_duty);
            if (current_wave == WAVE_RECT) active_wave_table = rect_table;
            break;
        case KEY_WAVE:
            if (current_wave == WAVE_SINE) {
                current_wave = WAVE_SQUARE;
                active_wave_table = square_table;
            } else if (current_wave == WAVE_SQUARE) {
                current_wave = WAVE_RECT;
                active_wave_table = rect_table;
            } else {
                current_wave = WAVE_SINE;
                active_wave_table = sine_table;
            }
            break;
    }
}

// ========== 简单延时（20ms 扫描间隔）==========
static void rough_delay_ms(uint32_t ms)
{
    for (uint32_t i = 0; i < ms * 3200; i++) {
        __NOP();
    }
}

// ========== 主函数 ==========
int main(void)
{
    SYSCFG_DL_init();
    dds_init();
    
    DL_TimerG_startCounter(TIMER_0_INST);
    NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);

    key_init(on_key_pressed);

    while (1) {
        key_task();                     // 20ms 调用一次
        rough_delay_ms(20);
        
    }
}
