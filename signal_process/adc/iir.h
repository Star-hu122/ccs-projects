#ifndef IIR_H
#define IIR_H

#include <stdint.h>

#define IIR_DEFAULT_Q   10.0f

typedef struct {
    float b0, b1, b2;
    float a1, a2;
    float x1, x2;
    float y1, y2;
} iir_biquad_t;

void iir_biquad_init(iir_biquad_t *f, float fc, float q, float fs);

void iir_measure_signal(const iir_biquad_t *coeff, const uint16_t *in, uint16_t len,
                         float fs, float vref_mv, uint16_t adc_max,
                         float *freq_out, float *amp_out);

#endif /* IIR_H */
