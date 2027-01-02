#include "fft_link.h"
#include <math.h>

static float limit(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

static uint8_t *put(uint8_t *p, uint64_t v, int bytes)      /* старший байт первым */
{
    while (bytes--) *p++ = (uint8_t)(v >> (8 * bytes));
    return p;
}

int fft_size(const fft_cfg_t *c) { return c->logn < 10 ? 10 : c->logn > 13 ? 13 : c->logn; }

int fft_averaging(const fft_cfg_t *c)
{
    int least = 20 - fft_size(c);                           /* не чаще раза в 5 мс */
    return c->avg_log2 > 12 ? 12 : c->avg_log2 < least ? least : c->avg_log2;
}

void fft_encode_cfg(const fft_cfg_t *c, uint8_t out[FFT_CFG_LEN])
{
    const int logn = fft_size(c);
    const double per_hz = 1099511627776.0 / (double)FFT_FS; /* 2^40 / Fs */
    const float bin = FFT_FS / (float)(1 << logn);
    const float last = (float)((1 << (logn - 1)) - 2);
    uint32_t clocks = (uint32_t)limit(c->t_us, 10.0f, 2600.0f) * 100u;     /* такт 100 МГц, в Cyclone 18 бит */
    float f1 = limit(c->f1_hz, 0.0f, 99.0e6f);
    float bw = c->shape == FFT_SIN ? 0.0f : limit(c->bw_hz, 0.0f, 99.0e6f - f1);
    uint32_t lo = (uint32_t)limit(c->lo_hz / bin + 0.5f, 4.0f, last);
    uint32_t hi = (uint32_t)limit(c->hi_hz / bin + 0.5f, (float)lo, last);

    /* порог в виде m * 2^(46-lz), 0 дБ = 2^40 */
    int e;
    double m = frexp(1099511627776.0 * pow(10.0, limit(c->threshold_db, -120.0f, 6.0f) / 10.0), &e);
    uint32_t thr = ((uint32_t)(64 - e) << 18) | (uint32_t)(m * 262143.0);

    uint8_t *p = out;
    p = put(p, (c->run ? 1u : 0u) | (c->use_gen ? 2u : 0u) | ((uint32_t)c->shape << 2), 1);
    p = put(p, (uint32_t)(logn << 4 | fft_averaging(c)), 1);
    p = put(p, lo, 2);
    p = put(p, hi, 2);
    p = put(p, thr, 3);
    p = put(p, (uint64_t)(f1 * per_hz + 0.5), 5);
    p = put(p, (uint64_t)(bw * per_hz / clocks + 0.5), 5);
    p = put(p, clocks, 3);
    p = put(p, (uint32_t)(32767.0f * powf(10.0f, limit(c->level_db, -90.0f, 0.0f) / 20.0f) + 0.5f), 2);
    uint8_t sum = 0xA5;
    for (int i = 0; i < FFT_CFG_LEN - 1; i++) sum += out[i];
    *p = sum;
}

void fft_parse_state(const uint8_t *d, fft_state_t *s)
{
    s->run      = d[1] & 1;
    s->use_gen  = (d[1] >> 1) & 1;
    s->adc_ok   = (d[1] >> 2) & 1;
    s->logn     = d[1] >> 4;
    s->applied  = d[2];
    s->errors   = d[3];
    s->overload = (uint16_t)((d[4] << 8) | d[5]);
    s->frames   = (uint16_t)((d[6] << 8) | d[7]);
}

int fft_peaks_whole(const uint8_t *d)
{
    /* Cyclone пишет записи по кругу. Если пачку читали дольше 64 кадров, в её начало уже легли
       новые записи, и номера кадров внутри неё идут не подряд. */
    uint16_t first = (uint16_t)((d[0] << 8) | d[1]);
    for (int i = 1; i < FFT_PEAKS; i++) {
        uint16_t f = (uint16_t)((d[8 * i] << 8) | d[8 * i + 1]);
        if (f != (uint16_t)(first + i)) return 0;
    }
    return 1;
}
