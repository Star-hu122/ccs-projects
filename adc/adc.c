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
#include <stdio.h> 
#include <string.h> 
#include <stdint.h>
#include <math.h> 
#include <stdlib.h>

// 幅值测量相关变量
#define TIMER_CLK_FREQ      125000u
#define TIMER_LOAD_VALUE    24999u
#define ADC_VREF_MV         3300u
#define ADC_MAX_VALUE       4095u

/* DMA FIFO 采样参数 */
#define ADC_SAMPLE_SIZE     4096
#define ADC_FIFO_SAMPLES    (ADC_SAMPLE_SIZE >> 1) 


// 频率测量相关变量
// volatile uint32_t capture_last = 0;      // 上次捕获值
// volatile uint32_t capture_current = 0;   // 当前捕获值
// volatile uint32_t period_ticks = 0;      // 周期计数值
// volatile bool capture_ready = false;     // 有新数据标志
// volatile uint32_t overflow_count = 0;    // 定时器溢出次数（备用）
// 脉冲计数
volatile uint32_t pulse_count = 0;
volatile bool measure_ready = false;
volatile uint32_t freq_hz = 0;
#define TIME_WINDOW_SEC 2.0f  // 500ms时间窗口

// volatile uint32_t rise_last = 0;
// volatile uint32_t rise_now = 0;
// volatile uint32_t fall_now = 0;

// volatile uint32_t high_ticks = 0;

volatile uint32_t duty_cycle = 0;




//比较器测频率
#define COMP_INST_REF_VOLTAGE_mV (3300)
#define COMP_INST_DAC8_OUTPUT_VOLTAGE_mV (100)

/* DMA ADC */
static uint16_t g_adc_samples[ADC_SAMPLE_SIZE];
static volatile bool g_adc_dma_done = false;

int fputc(int ch, FILE *f) {
    DL_UART_Main_transmitDataBlocking(UART_0_INST, (uint8_t)ch);
    return ch;
}

void itoa_16(uint16_t num, char* buffer) {
    char temp[6];  // 65535最多5位数字
    int i = 0;
    
    // 特殊情况：数字为0
    if (num == 0) {
        buffer[0] = '0';
        buffer[1] = '\0';
        return;
    }
    
    // 逐位取出数字
    while (num > 0) {
        temp[i++] = '0' + (num % 10);
        num /= 10;
    }
    
    // 反转顺序
    int j = 0;
    while (i > 0) {
        buffer[j++] = temp[--i];
    }
    buffer[j] = '\0';
}

// 手动发送字符串
void send_string(const char* str) {
    while (*str) {
        DL_UART_Main_transmitDataBlocking(UART_0_INST, *str++);
    }
}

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

static void print_freq(void)
{
    char buf[12];

    /* f = count / T */
    freq_hz = (uint32_t)(pulse_count / TIME_WINDOW_SEC);

    send_string("Freq: ");
    u32_to_str(freq_hz, buf);
    send_string(buf);
    send_string(" Hz\r\n");
}

// static void print_result(void)
// {
//     char buf[12];

//     /* 频率 */
//     if (period_ticks != 0) {
//         uint32_t freq = TIMER_CLK_FREQ / period_ticks;
//         send_string("Freq: ");
//         u32_to_str(freq, buf);
//         send_string(buf);
//         send_string(" Hz\r\n ");
//     } else {
//         send_string("Freq: -- Hz, ");
//     }
// }



static uint32_t calc_duty_cycle_precise(uint16_t* samples, uint16_t size)
{
    uint16_t adc_max = 0;
    uint16_t adc_min = 4095;
    uint16_t threshold;

    int rise_index[64];
    int fall_index[64];

    int rise_count = 0;
    int fall_count = 0;

    uint32_t duty_sum = 0;
    uint32_t valid_cycles = 0;

    /* Step 1: 找最大最小值 */
    for (int i = 0; i < size; i++)
    {
        if (samples[i] > adc_max)
            adc_max = samples[i];

        if (samples[i] < adc_min)
            adc_min = samples[i];
    }

    /* Step 2: 动态阈值 */
    threshold = (adc_max + adc_min) / 2;

    /* Step 3: 提取所有边沿 */
    for (int i = 1; i < size; i++)
    {
        /* 上升沿 */
        if (samples[i - 1] < threshold &&
            samples[i] >= threshold)
        {
            if (rise_count < 64)
            {
                rise_index[rise_count++] = i;
            }
        }

        /* 下降沿 */
        if (samples[i - 1] >= threshold &&
            samples[i] < threshold)
        {
            if (fall_count < 64)
            {
                fall_index[fall_count++] = i;
            }
        }
    }

    /* 至少需要两个上升沿 */
    if (rise_count < 2)
        return 0;

    /* Step 4: 周期配对 + 多周期平均 */
    for (int k = 0; k < rise_count - 1; k++)
    {
        int rise_start = rise_index[k];
        int rise_next  = rise_index[k + 1];
        int fall_pos   = -1;

        /* 找位于两个上升沿之间的下降沿 */
        for (int j = 0; j < fall_count; j++)
        {
            if (fall_index[j] > rise_start &&
                fall_index[j] < rise_next)
            {
                fall_pos = fall_index[j];
                break;
            }
        }

        if (fall_pos < 0)
            continue;

        uint32_t period = rise_next - rise_start;
        uint32_t high_time = fall_pos - rise_start;

        if (period == 0)
            continue;

        uint32_t duty = (high_time * 100) / period;

        duty_sum += duty;
        valid_cycles++;
    }

    if (valid_cycles == 0)
        return 0;

    /* Step 5: 返回平均值 */
    return duty_sum / valid_cycles;
}

static void identify_waveform(uint16_t* samples, uint16_t size)
{
    if (size < 10) {
        send_string("Unknown");
        return;
    }

    uint16_t adc_max = 0;
    uint16_t adc_min = 4095;

    /* 使用去直流分量后的 RMS，更准确 */
    uint32_t sum = 0;
    uint64_t sum_square = 0;

    for (int i = 0; i < size; i++) {
        uint16_t sample = samples[i];

        if (sample > adc_max) {
            adc_max = sample;
        }

        if (sample < adc_min) {
            adc_min = sample;
        }

        sum += sample;
    }

    /* 平均值（直流分量） */
    uint32_t mean = sum / size;

    /* 再计算交流分量平方和 */
    for (int i = 0; i < size; i++) {
        int32_t ac = (int32_t)samples[i] - (int32_t)mean;
        sum_square += (uint64_t)(ac * ac);
    }

    uint32_t mean_square = (uint32_t)(sum_square / size);

    /* 防止除0 */
    if (mean_square == 0) {
        send_string("Unknown");
        return;
    }

    /*
        峰值使用：
        Vpeak = (max - min) / 2

        峰值因子：
        CF = Vpeak / Vrms

        为避免开方：
        比较 CF²

        ratio = peak² / rms²
    */

    uint32_t peak = (adc_max - adc_min) / 2;
    uint32_t peak_square = peak * peak;

    /* 放大100倍便于整数比较 */
    uint32_t ratio = peak_square * 100 / mean_square;

    /*
        理论值（近似）：

        方波：
        CF = 1.0
        ratio ≈ 100

        正弦波：
        CF = 1.414
        ratio ≈ 200

        三角波：
        CF = 1.732
        ratio ≈ 300
    */
    send_string("wave_from: ");
    if (ratio < 140) {
        send_string("Square\r\n");
        duty_cycle = calc_duty_cycle_precise(g_adc_samples, ADC_SAMPLE_SIZE);
        send_string("Duty:");
        char buf[12];
        u32_to_str(duty_cycle, buf);
        send_string(buf);
        send_string(" %\r\n");
    }
    else if (ratio < 250) {
        send_string("Sine\r\n");
    }
    else {
        send_string("Triangle\r\n");
    }

}

static uint16_t calc_amplitude_mv(void)
{
    uint16_t adc_max = 0;
    uint16_t adc_min = 4095;

    for (int i = 0; i < ADC_SAMPLE_SIZE; i++) {
        uint16_t sample = g_adc_samples[i];
        if (sample > adc_max) adc_max = sample;
        if (sample < adc_min) adc_min = sample;
    }

    uint16_t peak_to_peak = adc_max - adc_min;
    uint16_t amplitude_raw = peak_to_peak / 2;
    return (uint16_t)((uint32_t)amplitude_raw * ADC_VREF_MV / ADC_MAX_VALUE);
}

static void start_adc_dma_capture(void)
{
    g_adc_dma_done = false;

    /* 重新配置 DMA 传输大小并启动 */
    DL_DMA_setTransferSize(DMA, DMA_CH0_CHAN_ID, ADC_FIFO_SAMPLES);
    DL_DMA_enableChannel(DMA, DMA_CH0_CHAN_ID);
    DL_ADC12_enableConversions(ADC12_0_INST);
    /* 启动 ADC 连续转换 */
    DL_ADC12_startConversion(ADC12_0_INST);
}

int main(void)
{
    SYSCFG_DL_init();

    // ========== 新增：配置比较器处理小信号 ==========
    uint32_t dacValue;
    
    /* 设置 DAC 输出电压为 1.65V（信号直流偏置中点） */
    dacValue = (COMP_INST_DAC8_OUTPUT_VOLTAGE_mV * 255) / COMP_INST_REF_VOLTAGE_mV;
    DL_COMP_setDACCode0(COMP_INST, dacValue);
    DL_COMP_enable(COMP_INST);  // 使能比较器

    /* 配置 DMA：源=FIFO，目标=数组 */
    DL_DMA_setSrcAddr(DMA, DMA_CH0_CHAN_ID,
        (uint32_t)DL_ADC12_getFIFOAddress(ADC12_0_INST));
    DL_DMA_setDestAddr(DMA, DMA_CH0_CHAN_ID, (uint32_t)&g_adc_samples[0]);

    // /* 启动频率测量 */
    DL_TimerG_setTimerCount(COMPARE_0_INST, 0);
    DL_TimerG_startCounter(COMPARE_0_INST);
    
    /* 启动门控定时器中断 */
    NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);

    /* 启动时间窗口定时器 */
    DL_TimerA_startCounter(TIMER_0_INST);

    /* 启动 ADC DMA 完成中断 */
    NVIC_EnableIRQ(ADC12_0_INST_INT_IRQN);
    

    while (1) {
        /* === 1. 启动 DMA 批量采样 === */
        start_adc_dma_capture();

        /* === 2. 等待 DMA 完成 === */
        while (!g_adc_dma_done);
        DL_ADC12_disableConversions(ADC12_0_INST); 
        
        /* === 3. 计算幅值 === */
        uint16_t amplitude_mv = calc_amplitude_mv();

        /* === 4. 打印频率 + 幅值 === */
         //print_result();
        
        char buf[12];
        send_string("\r\nAmp: ");
        u32_to_str(amplitude_mv, buf);
        send_string(buf);
        send_string(" mV\r\n");
        identify_waveform(g_adc_samples, ADC_SAMPLE_SIZE);

        /* === 5. 打印频率（如果刚更新） === */
        if (measure_ready) {
        measure_ready = false;
        print_freq();
        }

    }
}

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


// ========== 添加 TIMA0 中断服务函数 ==========

// void TIMG0_IRQHandler(void) 
// {
//     switch (DL_TimerG_getPendingInterrupt(CAPTURE_0_INST)) 
//     {
//         case DL_TIMERG_IIDX_CC0_DN:      // 只处理TimerG CC0捕获中断（上升沿）
//         case DL_TIMERG_IIDX_CC0_UP:
//             capture_current = DL_TimerG_getCaptureCompareValue(CAPTURE_0_INST, DL_TIMER_CC_0_INDEX);
            
//             if (capture_last != 0) 
//             {
//                 // 向下计数模式：capture_current 一定小于 capture_last
//                 period_ticks = capture_last - capture_current;
//                 capture_ready = true;
//             }
//             capture_last = capture_current;
//             break;     
//         default:
//             break;
//     }
// }
void TIMER_0_INST_IRQHandler(void)
{
    switch (DL_TimerA_getPendingInterrupt(TIMER_0_INST)) 
    {
        case DL_TIMERA_IIDX_ZERO:

            /* ① 停止计数 */
            DL_TimerG_stopCounter(COMPARE_0_INST);

            /* ② 读取 */
            pulse_count = DL_TimerG_getTimerCount(COMPARE_0_INST);

            /* ③ 清零（为下一次准备） */
            DL_TimerG_setTimerCount(COMPARE_0_INST, 0);

            /* ④ 标志 */
            measure_ready = true;

            /* ⑤ 重新开始计数 */
            DL_TimerG_startCounter(COMPARE_0_INST);

            break;

        default:
            break;
    }
}


