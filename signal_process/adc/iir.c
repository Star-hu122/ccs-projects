/*
 * IIR 带通滤波 + 时域频率/幅值测量
 *
 * 频率: 二阶 Biquad + 过零插值法
 * 幅值: IIR 滤波后 RMS → 峰峰值，补偿滤波器增益
 */

#include "iir.h"
#include <math.h>
#include <stdbool.h>


void iir_biquad_init(iir_biquad_t *f, float fc, float q, float fs)
{
    float w0 = 2.0f * (float)M_PI * fc / fs;
    float alpha = sinf(w0) / (2.0f * q);

    float a0 = 1.0f + alpha;

    f->b0 =  alpha / a0;
    f->b1 =  0.0f;
    f->b2 = -alpha / a0;
    f->a1 = -2.0f * cosf(w0) / a0;
    f->a2 =  (1.0f - alpha) / a0;

    f->x1 = 0.0f; f->x2 = 0.0f;
    f->y1 = 0.0f; f->y2 = 0.0f;
}

static float iir_biquad_tick(iir_biquad_t *f, float x)
{
    float y = f->b0 * x + f->b1 * f->x1 + f->b2 * f->x2
            - f->a1 * f->y1 - f->a2 * f->y2;

    f->x2 = f->x1; f->x1 = x;
    f->y2 = f->y1; f->y1 = y;

    return y;
}

void iir_measure_signal(const iir_biquad_t *coeff, const uint16_t *in, uint16_t len,
                         float fs, float vref_mv, uint16_t adc_max,
                         float *freq_out, float *amp_out)
{
    /* 去直流 */
    float dc = 0.0f;
    for (uint16_t i = 0; i < len; i++) dc += (float)in[i];
    dc /= len;

    /* ===== 阶段1: IIR 滤波 + 过零 → 频率 ===== */

    iir_biquad_t f = *coeff;
    f.x1 = 0.0f; f.x2 = 0.0f;
    f.y1 = 0.0f; f.y2 = 0.0f;

    uint16_t settle = (uint16_t)(fs * 0.01f);
    if (settle < 50) settle = 50;
    if (settle > len / 2) settle = len / 2;

    float prev_y   = 0.0f;
    bool  prev_pos = false;
    uint32_t xing_cnt   = 0;
    float    first_xing = 0.0f;
    float    last_xing  = 0.0f;

    for (uint16_t i = 0; i < len; i++) {
        float x = (float)in[i] - dc;
        float y = iir_biquad_tick(&f, x);

        if (i < settle) {
            prev_y   = y;
            prev_pos = (y >= 0.0f);
            continue;
        }

        bool cur_pos = (y >= 0.0f);
        if (!prev_pos && cur_pos) {
            float frac = -prev_y / (y - prev_y);
            float pos  = (float)i + frac;

            if (xing_cnt == 0) first_xing = pos;
            last_xing = pos;
            xing_cnt++;
        }

        prev_y   = y;
        prev_pos = cur_pos;
    }

    if (xing_cnt >= 2) {
        *freq_out = fs * (float)(xing_cnt - 1) / (last_xing - first_xing);
    } else {
        *freq_out = 0.0f;
        *amp_out  = 0.0f;
        return;
    }

   /* ===== 阶段2: 正交相干检波 → 幅值（加汉宁窗） ===== */

    float w = 2.0f * (float)M_PI * (*freq_out) / fs;

float I = 0.0f, Q = 0.0f;

for (uint16_t i = 0; i < len; i++) {

    float xn = (float)in[i] - dc;

    /* 汉宁窗 */
    float win = 0.5f * (1.0f - cosf(2.0f * (float)M_PI * i / (float)(len - 1)));

    float phase = w * (float)i;

    float xw = xn * win;

    I += xw * cosf(phase);
    Q += xw * sinf(phase);
}

/* 窗函数能量补偿（关键，否则幅值会被压低） */
float coherent_gain = 0.5f;

/* 也可以用更严谨的ENBW补偿，这里给工程常用版本 */
float amp_codes = (4.0f / (coherent_gain * len)) * sqrtf(I * I + Q * Q);

float amp_mv = amp_codes * vref_mv / (float)adc_max;

/* 频率单位：Hz -> kHz */
float x = (*freq_out) / 1000.0f;

/* 限制到标定范围 */
x = fminf(fmaxf(x, 1.007f), 10.075f);

/* 中心化变量，提高数值稳定性 */
float t = x - 5.5f;

/* 5次多项式拟合 */
float k_freq =
    -1.4178033e-4f * t * t * t * t * t +
     4.2174755e-4f * t * t * t * t +
     6.2122664e-3f * t * t * t -
     1.4391897e-2f * t * t -
     6.4400570e-2f * t +
     1.1734664f;

/* 幅值校正 */
*amp_out = amp_mv * k_freq;
}

