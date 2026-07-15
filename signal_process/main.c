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
#include "adc/adc.h"
#include "adc/fft.h"
#include "adc/iir.h"
#include "dac/dac.h"



static void rough_delay_ms(uint32_t ms)
{
    for (uint32_t i = 0; i < ms * 4000; i++) {
        __NOP();
    }
}

int main(void)
{
    SYSCFG_DL_init();

    adc_init();
    fft_init();
    dac_init();
    dac_start();

    uint8_t dac_source = 0; // 0=IIR1, 1=IIR2

    while (1) {
        /* 1. 启动 DMA 批量采样 */
        adc_start_capture();

        /* 2. 等待 DMA 采样完成 */
        while (!adc_is_done());
        adc_stop_conversion();

        /* 3. 获取采样数据 */
        const uint16_t *samples = adc_get_samples();

        /* 4. FFT 粗测 → 双峰频率 + bin 索引 */
        fft_compute(samples);
        float    fft_freq1, fft_freq2;
        uint16_t fft_bin1, fft_bin2;
        fft_find_two_peaks(&fft_freq1, &fft_freq2, &fft_bin1, &fft_bin2);

        /* 5. 分频段测量 */
        float meas_freq1 = 0.0f, meas_amp1 = 0.0f;
        float meas_freq2 = 0.0f, meas_amp2 = 0.0f;
       
        iir_biquad_t filt;

        /* --- 信号 1 --- */

        iir_biquad_init(&filt, fft_freq1, IIR_DEFAULT_Q, FFT_SAMPLE_RATE);
        iir_measure_signal(&filt, samples, FFT_SIZE, FFT_SAMPLE_RATE,
                               ADC_VREF_MV, ADC_MAX_VALUE, &meas_freq1, &meas_amp1);


        /* --- 信号 2 --- */

        iir_biquad_init(&filt, fft_freq2, IIR_DEFAULT_Q, FFT_SAMPLE_RATE);
        iir_measure_signal(&filt, samples, FFT_SIZE, FFT_SAMPLE_RATE,
                               ADC_VREF_MV, ADC_MAX_VALUE, &meas_freq2, &meas_amp2);

        /* 5.5 更新 DAC 输出: 默认 IIR1，按键切换 IIR2 */
        if (dac_source == 0) {
            dac_set_signal((uint32_t)(meas_freq1 + 0.5f), (uint16_t)(meas_amp1 + 0.5f));
        } else {
            dac_set_signal((uint32_t)(meas_freq2 + 0.5f), (uint16_t)(meas_amp2 + 0.5f));
        }

        /* 6. 输出 */
        adc_print_u32("\r\nFFT: ", (uint32_t)(fft_freq1 + 0.5f), " / ");
        adc_print_u32("", (uint32_t)(fft_freq2 + 0.5f), " Hz\r\n");
        adc_print_u32("IIR1 Freq: ", (uint32_t)(meas_freq1 + 0.5f), " Hz ");
        adc_print_u32("Amp: ", (uint32_t)(meas_amp1 + 0.5f), " mV\r\n");
        adc_print_u32("IIR2 Freq: ", (uint32_t)(meas_freq2 + 0.5f), " Hz ");
        adc_print_u32("Amp: ", (uint32_t)(meas_amp2 + 0.5f), " mV\r\n");
        

        /* 7. 按键检测: PA18 低有效 */
        if (!DL_GPIO_readPins(GPIO_GRP_0_PORT, GPIO_GRP_0_PIN_0_PIN)) {
            rough_delay_ms(30);
            if (!DL_GPIO_readPins(GPIO_GRP_0_PORT, GPIO_GRP_0_PIN_0_PIN)) {
                dac_source ^= 1;
                adc_print_u32("\r\n[DAC] switched to IIR", dac_source + 1, "\r\n");
                while (!DL_GPIO_readPins(GPIO_GRP_0_PORT, GPIO_GRP_0_PIN_0_PIN));
                rough_delay_ms(30);
            }
        }
    }
}

