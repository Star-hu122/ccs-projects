#ifndef FFT_H
#define FFT_H

#include <stdint.h>

/* FFT 点数：4096，频率分辨率 ≈ 24.8 Hz
 * 实输入优化：内部用 N/2=2048 点复数 FFT + 打包/解包 */
#define FFT_SIZE        4096
#define FFT_MAG_SIZE    (FFT_SIZE / 2)
#define FFT_LOG2        11
#define FFT_CX_SIZE     (FFT_SIZE / 2)   /* 2048, N/2 点复数 FFT */
#define FFT_N_QUARTER   (FFT_CX_SIZE / 4) /* 512, 旋转因子表 */
#define FFT_FREQ_MIN    80.0f
#define FFT_FREQ_MAX    12000.0f

#define FFT_SAMPLE_RATE 101800.0f

void fft_init(void);

void fft_compute(const uint16_t *samples);

float fft_find_peak_freq(void);

/* 查找频谱中两个最高峰对应的频率 (Hz) 和 bin 索引
 * freq1/bin1 为幅度最大的峰, freq2/bin2 为次高峰
 * freq1/freq2 中数值较小的总是排在 freq1
 */
void fft_find_two_peaks(float *freq1, float *freq2,
                         uint16_t *bin1, uint16_t *bin2);

/* 将 FFT bin 的幅值转换为峰峰值 mV (含 Hanning 窗补偿) */
float fft_bin_to_pp_mv(uint16_t bin, float vref_mv, uint16_t adc_max);

#endif /* FFT_H */
