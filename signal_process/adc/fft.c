/*
 * FFT 频谱分析模块 — 实输入优化版
 *
 * 对实信号 x[0..N-1] 使用打包技巧，将 N 点实 FFT 化为 N/2 点复数 FFT:
 *   z[n] = x[2n] + j*x[2n+1]  (n = 0..N/2-1)
 *   FFT_N/2{z} → Z[k]
 *   解包: X[k] = 0.5*(Z[k]+conj(Z[N/2-k])) - 0.5j*(Z[k]-conj(Z[N/2-k]))*W_N^k
 * fft_buf 只存前半段 bin (0..N/2-1), 节省一半 SRAM.
 */

#include "fft.h"
#include <math.h>
#include <stdbool.h>

typedef struct {
    float real;
    float imag;
} complex_t;

complex_t fft_buf[FFT_CX_SIZE];          /* 2048 * 8 = 16 KB */
static complex_t twiddle[FFT_N_QUARTER]; /*  512 * 8 =  4 KB */
static bool fft_initialized = false;

static uint16_t bit_reverse(uint16_t x)
{
    uint16_t rev = 0;
    for (uint8_t i = 0; i < FFT_LOG2; i++) {
        rev = (rev << 1) | (x & 1);
        x >>= 1;
    }
    return rev;
}

void fft_init(void)
{
    if (fft_initialized) return;
    for (uint16_t i = 0; i < FFT_N_QUARTER; i++) {
        float angle = -2.0f * M_PI * i / FFT_CX_SIZE;
        twiddle[i].real = cosf(angle);
        twiddle[i].imag = sinf(angle);
    }
    fft_initialized = true;
}

void fft_compute(const uint16_t *samples)
{
    #define NC  FFT_CX_SIZE  /* N/2 = 2048, 复数 FFT 点数 */
    #define NR  FFT_SIZE     /* N   = 4096, 实输入点数 */

    /* ---- 1. 去直流 ---- */
    float dc = 0.0f;
    for (uint16_t i = 0; i < NR; i++) dc += (float)samples[i];
    dc /= NR;

    /* ---- 2. Hanning 窗 + 打包为 N/2 复数序列 + 位反转 ---- */
    /* z[n] = (x[2n]-dc)*w[2n] + j*(x[2n+1]-dc)*w[2n+1] */
    for (uint16_t i = 0; i < NC; i++) {
        float w_even = 0.5f * (1.0f - cosf(2.0f * M_PI * (2 * i)     / (NR - 1)));
        float w_odd  = 0.5f * (1.0f - cosf(2.0f * M_PI * (2 * i + 1) / (NR - 1)));
        float ve = ((float)samples[2 * i]     - dc) * w_even;
        float vo = ((float)samples[2 * i + 1] - dc) * w_odd;
        uint16_t rev = bit_reverse(i);
        fft_buf[rev].real = ve;
        fft_buf[rev].imag = vo;
    }

    /* ---- 3. N/2 点 Radix-2 DIT FFT ---- */
    for (uint16_t stage = 1; stage <= FFT_LOG2; stage++) {
        uint16_t step = 1U << stage;
        uint16_t half = step >> 1;
        for (uint16_t group = 0; group < NC; group += step) {
            for (uint16_t pair = 0; pair < half; pair++) {
                uint16_t idx   = group + pair;
                uint16_t tw_idx = pair * (NC / step);
                float tw_r, tw_i;
                if (tw_idx < FFT_N_QUARTER) {
                    tw_r = twiddle[tw_idx].real;
                    tw_i = twiddle[tw_idx].imag;
                } else {
                    uint16_t base = tw_idx - FFT_N_QUARTER;
                    tw_r =  twiddle[base].imag;
                    tw_i = -twiddle[base].real;
                }
                float tr = fft_buf[idx + half].real * tw_r
                         - fft_buf[idx + half].imag * tw_i;
                float ti = fft_buf[idx + half].real * tw_i
                         + fft_buf[idx + half].imag * tw_r;
                fft_buf[idx + half].real = fft_buf[idx].real - tr;
                fft_buf[idx + half].imag = fft_buf[idx].imag - ti;
                fft_buf[idx].real += tr;
                fft_buf[idx].imag += ti;
            }
        }
    }

    /* ---- 4. 就地解包: Z[k] → X[k], k = 0..NC-1 ---- */
    /* X[k] = 0.5*(Z[k]+Z*[NC-k]) - 0.5j*(Z[k]-Z*[NC-k])*exp(-j2πk/NR) */
    /* 升序遍历安全: k_other ≥ NC/2, 不会被覆盖 */
    for (uint16_t k = 0; k < NC; k++) {
        uint16_t ko = (k == 0) ? 0 : (NC - k);
        float a = fft_buf[k].real,  b = fft_buf[k].imag;
        float c = fft_buf[ko].real, d = fft_buf[ko].imag;

        float Ur = 0.5f * (a + c);   /*  0.5*(Z[k] + Z*[ko]).real */
        float Ui = 0.5f * (b - d);   /*  0.5*(Z[k] + Z*[ko]).imag */
        float Vr = 0.5f * (a - c);   /*  0.5*(Z[k] - Z*[ko]).real */
        float Vi = 0.5f * (b + d);   /*  0.5*(Z[k] - Z*[ko]).imag */

        float theta = 2.0f * (float)M_PI * k / NR;
        float ct = cosf(theta);
        float st = sinf(theta);

        fft_buf[k].real = Ur + Vi * ct - Vr * st;
        fft_buf[k].imag = Ui - Vr * ct - Vi * st;
    }

    #undef NC
    #undef NR
}

/* 计算幅度 (sqrt(real² + imag²)) */
static float fft_bin_mag(uint16_t bin)
{
    return sqrtf(fft_buf[bin].real * fft_buf[bin].real +
                 fft_buf[bin].imag * fft_buf[bin].imag);
}

/* 频率插值 (Jacobsen) */
static float fft_interpolate_freq(uint16_t bin)
{
    if (bin < 1 || bin >= FFT_SIZE / 2 - 1) {
        return bin * FFT_SAMPLE_RATE / FFT_SIZE;
    }
    float nr = fft_buf[bin + 1].real - fft_buf[bin - 1].real;
    float ni = fft_buf[bin + 1].imag - fft_buf[bin - 1].imag;
    float dr = 2.0f * fft_buf[bin].real - fft_buf[bin - 1].real - fft_buf[bin + 1].real;
    float di = 2.0f * fft_buf[bin].imag - fft_buf[bin - 1].imag - fft_buf[bin + 1].imag;
    float denom = dr * dr + di * di;
    if (denom < 1e-12f) {
        return bin * FFT_SAMPLE_RATE / FFT_SIZE;
    }
    float delta = (nr * dr + ni * di) / denom;
    if (delta > 0.5f) delta = 0.5f;
    if (delta < -0.5f) delta = -0.5f;
    return (bin + delta) * FFT_SAMPLE_RATE / FFT_SIZE;
}

/* 找峰：使用幅度而非幅度平方，提高动态范围 */
static uint16_t fft_find_peak_bin(uint16_t start, uint16_t end,
                                   uint16_t skip_lo, uint16_t skip_hi)
{
    float max_mag = 0.0f;
    uint16_t peak_bin = start;
    for (uint16_t i = start; i <= end; i++) {
        if (i >= skip_lo && i <= skip_hi) continue;
        float mag = fft_bin_mag(i);
        if (mag > max_mag) {
            max_mag = mag;
            peak_bin = i;
        }
    }
    return peak_bin;
}


float fft_find_peak_freq(void)
{
    uint16_t start_bin = (uint16_t)(FFT_FREQ_MIN * FFT_SIZE / FFT_SAMPLE_RATE);
    uint16_t end_bin = (uint16_t)(FFT_FREQ_MAX * FFT_SIZE / FFT_SAMPLE_RATE);
    if (start_bin < 1) start_bin = 1;
    if (end_bin >= FFT_SIZE / 2) end_bin = FFT_SIZE / 2 - 1;
    uint16_t peak = fft_find_peak_bin(start_bin, end_bin, 0, 0);
    return fft_interpolate_freq(peak);
}

void fft_find_two_peaks(float *freq1, float *freq2,
                        uint16_t *bin1, uint16_t *bin2)
{
    uint16_t start_bin = (uint16_t)(FFT_FREQ_MIN * FFT_SIZE / FFT_SAMPLE_RATE);
    uint16_t end_bin   = (uint16_t)(FFT_FREQ_MAX * FFT_SIZE / FFT_SAMPLE_RATE);

    if (start_bin < 2) {
        start_bin = 2;
    }

    if (end_bin >= FFT_SIZE / 2 - 1) {
        end_bin = FFT_SIZE / 2 - 2;
    }

    /* 第一峰和第二峰 */
    float max1 = 0.0f;
    float max2 = 0.0f;
    uint16_t peak1 = start_bin;
    uint16_t peak2 = start_bin;

    /* Hann窗主瓣宽约 4 bins，相距 ≥2 bins 即可分辨 */
    const uint16_t MIN_SEPARATION = 2;

    for (uint16_t i = start_bin; i <= end_bin; i++) {
        /* 当前 bin 功率 */
        float left  = fft_buf[i - 1].real * fft_buf[i - 1].real +
                      fft_buf[i - 1].imag * fft_buf[i - 1].imag;

        float mid   = fft_buf[i].real * fft_buf[i].real +
                      fft_buf[i].imag * fft_buf[i].imag;

        float right = fft_buf[i + 1].real * fft_buf[i + 1].real +
                      fft_buf[i + 1].imag * fft_buf[i + 1].imag;

        /* 必须是局部极大值 */
        if (!(mid > left && mid >= right)) {
            continue;
        }

        /* 若比当前第一峰更大 */
        if (mid > max1) {
            /* 原第一峰可能降为第二峰 */
            if (max1 > 0.0f) {
                uint16_t dist = (peak1 > i) ? (peak1 - i) : (i - peak1);
                if (dist >= MIN_SEPARATION) {
                    max2 = max1;
                    peak2 = peak1;
                }
            }

            max1 = mid;
            peak1 = i;
        }
        /* 尝试更新第二峰 */
        else if (mid > max2) {
            uint16_t dist = (peak1 > i) ? (peak1 - i) : (i - peak1);
            if (dist >= MIN_SEPARATION) {
                max2 = mid;
                peak2 = i;
            }
        }
    }

    /* 没找到第二峰时，退化处理 */
    if (max2 <= 0.0f) {
        peak2 = peak1;
    }

    /* 计算插值频率 */
    float f1 = fft_interpolate_freq(peak1);
    float f2 = fft_interpolate_freq(peak2);

    /* 保证 freq1 < freq2 */
    if (f1 < f2) {
        *freq1 = f1;
        *freq2 = f2;
        *bin1  = peak1;
        *bin2  = peak2;
    } else {
        *freq1 = f2;
        *freq2 = f1;
        *bin1  = peak2;
        *bin2  = peak1;
    }
}

float fft_bin_to_pp_mv(uint16_t bin, float vref_mv, uint16_t adc_max)
{
    if (bin < 1 || bin >= FFT_SIZE / 2) return 0.0f;

    /* 取 ±2 bin 的能量和，补偿 Hanning 窗能量分散 */
    float energy = 0.0f;
    for (int i = (int)bin - 2; i <= (int)bin + 2; i++) {
        if (i >= 1 && i < FFT_SIZE / 2) {
            energy += fft_buf[i].real * fft_buf[i].real +
                      fft_buf[i].imag * fft_buf[i].imag;
        }
    }
    float mag = sqrtf(energy);

    /* Jacobsen delta 补偿 */
    float nr = fft_buf[bin + 1].real - fft_buf[bin - 1].real;
    float ni = fft_buf[bin + 1].imag - fft_buf[bin - 1].imag;
    float dr = 2.0f * fft_buf[bin].real - fft_buf[bin - 1].real - fft_buf[bin + 1].real;
    float di = 2.0f * fft_buf[bin].imag - fft_buf[bin - 1].imag - fft_buf[bin + 1].imag;
    float denom = dr * dr + di * di;

    float correction = 1.0f;
    if (denom > 1e-12f) {
        float delta = (nr * dr + ni * di) / denom;
        if (delta >  0.5f) delta =  0.5f;
        if (delta < -0.5f) delta = -0.5f;
        correction = 1.0f / (1.0f - 0.5f * delta * delta);
    }

    /* 峰峰值 codes = 8 * |X| / N */
    float pp_codes = 8.0f * mag * correction / (float)FFT_SIZE;
    return pp_codes * vref_mv / (float)adc_max;
}
