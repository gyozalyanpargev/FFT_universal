#include "main.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "fft_link.h"
#include "fft_usb.h"
#include <math.h>
#include <string.h>

/* STM -> компьютер, числа младшим байтом вперёд, кроме записей из Cyclone:
 *   0  "FFTU"             4  версия 2        5  флаги: 1 работает, 2 генератор, 4 есть АЦП,
 *   6  номер пакета 16       8 данные самого STM (Cyclone нет), 16 есть спектр
 *   8  потеряно пачек 16  10 перегрузка 16  12 принято настроек  13 отвергнуто
 *  14  усреднение N       15 биты 0-3 форма, 4-7 logN      16 записей пика 16
 *  18  записи по 8 байт и спектр по 2 байта на бин, как их дал Cyclone
 *  в конце CRC16 (0x1021, начало 0xFFFF) всего пакета, старшим байтом вперёд
 * Компьютер -> STM, 36 байт: "FFTC", run, use_gen, avg_log2 + 16 * logN, shape,
 *   float f1, bw, level, lo, hi, порог, uint16 t_us, CRC16 */
#define RECORDS   512                           /* кадров подряд в одном пакете: от 2.6 мс при 1024 до 21 мс при 8192 */
#define HEAD      18
#define PERIOD_MS 50
#define CMD_LEN   36

extern USBD_HandleTypeDef hUsbDeviceFS;

static fft_cfg_t cfg = FFT_CFG_DEFAULT;
static uint8_t  out[HEAD + RECORDS * 8 + 2 * FFT_MAX_BINS + 2];
static uint8_t  spec[2 * FFT_MAX_BINS], pack[512];
static uint8_t  have_spec, live, collect, accepted, rejected;
static uint16_t seq, count, next_frame;
static uint32_t t_sent, t_try, t_data;
static volatile uint8_t  cmd[CMD_LEN], cmd_ready;
static uint8_t  line[CMD_LEN], line_n;

static uint16_t crc16(const uint8_t *d, uint32_t n)
{
    uint16_t c = 0xFFFF;
    while (n--) {
        uint8_t x = (uint8_t)(c >> 8) ^ *d++;
        x ^= x >> 4;
        c = (uint16_t)((c << 8) ^ ((uint16_t)x << 12) ^ ((uint16_t)x << 5) ^ x);
    }
    return c;
}

/* приём из компьютера, работает в прерывании USB */
static int8_t receive(uint8_t *buf, uint32_t *len)
{
    for (uint32_t i = 0; i < *len; i++) {
        if (line_n < 4 && buf[i] != (uint8_t)"FFTC"[line_n]) line_n = 0;
        if (line_n < 4 && buf[i] != (uint8_t)"FFTC"[line_n]) continue;
        line[line_n++] = buf[i];
        if (line_n == CMD_LEN) {
            line_n = 0;
            if (!cmd_ready) {
                for (int k = 0; k < CMD_LEN; k++) cmd[k] = line[k];
                cmd_ready = 1;
            }
        }
    }
    USBD_CDC_SetRxBuffer(&hUsbDeviceFS, buf);
    USBD_CDC_ReceivePacket(&hUsbDeviceFS);
    return USBD_OK;
}

static int usb_free(void)
{
    USBD_CDC_HandleTypeDef *h = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    return hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED && h != NULL && h->TxState == 0;
}

/* ---- пробный сигнал, пока нет Cyclone ---- */
static uint32_t level_word(float p, int bits, int top)      /* {lz, m}: p = m * 2^(top - lz) */
{
    int e;
    if (p < 1.0f) return 63u << bits;
    float m = frexpf(p, &e);
    int lz = top + bits - e;
    if (lz < 0) { lz = 0; m = 0.999f; }
    return ((uint32_t)lz << bits) | (uint32_t)(m * (float)((1u << bits) - 1u));
}

static uint32_t noise(void)
{
    static uint32_t x = 2463534242u;
    x ^= x << 13;  x ^= x >> 17;  x ^= x << 5;
    return x;
}

static void demo(void)
{
    static uint16_t frame;
    const int n = 1 << fft_size(&cfg);
    static float t;                                         /* время от начала зуба, мкс */
    float T = cfg.t_us < 10 ? 10.0f : cfg.t_us;
    float bw = cfg.shape == FFT_SIN ? 0.0f : cfg.bw_hz;
    float period = cfg.shape == FFT_TRI ? 2.0f * T : T;
    float p0 = 1099511627776.0f * powf(10.0f, cfg.level_db / 10.0f);
    const float frame_us = (float)n / 200.0f, frac = 33554432.0f / (float)n;
    const float gain = (float)(1u << fft_averaging(&cfg));
    uint8_t *d = out + HEAD;
    for (int i = 0; i < RECORDS; i++, d += 8, frame++) {
        float x = t / T;
        float f = cfg.f1_hz + bw * (x <= 1.0f ? x : 2.0f - x) + ((float)(noise() & 1023) - 511.5f) * 0.02f;
        if (f < cfg.lo_hz || f > cfg.hi_hz || cfg.level_db < cfg.threshold_db) f = 0.0f;
        uint32_t w = (uint32_t)(f * (33554432.0f / FFT_FS) + 0.5f);
        float c = (float)w / frac;
        c -= floorf(c + 0.5f);
        c *= c;                                             /* между бинами уровень ниже, как у настоящего FFT */
        uint32_t lev = level_word(p0 * (1.0f - 1.29f * c + 0.688f * c * c), 18, 46);
        d[0] = (uint8_t)(frame >> 8);  d[1] = (uint8_t)frame;
        d[2] = (uint8_t)(w >> 16);     d[3] = (uint8_t)(w >> 8);   d[4] = (uint8_t)w;
        d[5] = (uint8_t)(lev >> 16);   d[6] = (uint8_t)(lev >> 8); d[7] = (uint8_t)lev;
        t += frame_us;
        while (t >= period) t -= period;
    }
    /* спектр: шум АЦП на бин, 87 = -101 дБ при 1024, и сигнал, размазанный по полосе окном Ханна */
    for (int k = 0; k < n / 2; k++) {
        float s = 0.0f;
        for (int j = 0; j < 8; j++) {
            float x = (float)k - (cfg.f1_hz + bw * ((float)j + 0.5f) / 8.0f) * ((float)n / FFT_FS);
            float a = fabsf(x), w;
            if (a > 8.0f) continue;
            if (a < 1e-3f) w = 1.0f;
            else if (fabsf(a - 1.0f) < 1e-3f) w = 0.5f;
            else w = sinf(3.14159265f * a) / (3.14159265f * a * (1.0f - a * a));
            s += w * w / 8.0f;
        }
        float p = p0 * s + 87.0f * 1024.0f / (float)n * (0.95f + 0.1f * (float)(noise() & 255) / 255.0f);
        uint32_t v = level_word(p * gain, 10, 54);
        spec[2 * k] = (uint8_t)(v >> 8);
        spec[2 * k + 1] = (uint8_t)v;
    }
    have_spec = 1;
}

/* ---- команда из компьютера ---- */
static void do_command(void)
{
    uint8_t c[CMD_LEN];
    float v[6];
    for (int k = 0; k < CMD_LEN; k++) c[k] = cmd[k];
    cmd_ready = 0;
    memcpy(v, c + 8, sizeof v);
    int ok = crc16(c, CMD_LEN - 2) == (uint16_t)((c[34] << 8) | c[35]) && c[7] <= FFT_TRI;
    for (int k = 0; k < 6; k++) ok = ok && isfinite(v[k]);
    if (!ok) { rejected++; return; }
    fft_cfg_t n = cfg;                                      /* в cfg только то, что принял Cyclone */
    n.run = c[4] != 0;
    n.use_gen = c[5] != 0;
    n.avg_log2 = c[6] & 15;
    n.logn = c[6] >> 4;
    n.shape = (fft_shape_t)c[7];
    n.f1_hz = v[0];  n.bw_hz = v[1];  n.level_db = v[2];
    n.lo_hz = v[3];  n.hi_hz = v[4];  n.threshold_db = v[5];
    n.t_us = (uint16_t)(c[32] | (c[33] << 8));
    if (live && fft_link_apply(&n) != 0) { rejected++; return; }
    cfg = n;
    have_spec = 0;
    count = 0;
    t_data = HAL_GetTick();
    accepted++;
}

static void put16(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }

static void send(uint16_t records)
{
    uint8_t logn = live ? fft_logn : (uint8_t)fft_size(&cfg);
    fft_state_t s = { 0 };
    s.run = cfg.run;
    s.use_gen = cfg.use_gen;
    if (live) fft_link_state(&s);
    uint32_t n = HEAD + records * 8u;
    memcpy(out, "FFTU", 4);
    out[4] = 2;
    out[5] = (uint8_t)((s.run ? 1 : 0) | (s.use_gen ? 2 : 0) | (s.adc_ok ? 4 : 0) | (live ? 0 : 8) | (have_spec ? 16 : 0));
    put16(out + 6, seq++);
    put16(out + 8, fft_lost);
    put16(out + 10, s.overload);
    out[12] = accepted;
    out[13] = rejected;
    out[14] = (uint8_t)fft_averaging(&cfg);
    out[15] = (uint8_t)(cfg.shape | (logn << 4));
    put16(out + 16, records);
    if (have_spec) { memcpy(out + n, spec, 1u << logn); n += 1u << logn; }
    uint16_t c = crc16(out, n);
    out[n++] = (uint8_t)(c >> 8);
    out[n++] = (uint8_t)c;
    CDC_Transmit_FS(out, (uint16_t)n);
    t_sent = HAL_GetTick();
}

void fft_usb_init(void)
{
    USBD_Interface_fops_FS.Receive = receive;               /* приём идёт сюда, файлы Cube не трогаем */
    live = fft_link_init() == 0 && fft_link_apply(&cfg) == 0;
    t_data = t_try = HAL_GetTick();
}

void fft_usb_task(void)
{
    uint32_t now = HAL_GetTick();

    if (cmd_ready) do_command();

    if (!live) {                                            /* ищем Cyclone раз в секунду */
        if (now - t_try >= 1000) {
            t_try = now;
            if (fft_link_init() == 0 && fft_link_apply(&cfg) == 0) {
                live = 1;  count = 0;  have_spec = 0;  t_data = HAL_GetTick();
                return;
            }
        }
        if (now - t_sent >= PERIOD_MS && usb_free()) {
            if (cfg.run) demo();
            send(cfg.run ? RECORDS : 0);
        }
        return;
    }

    if (fft_link_raw_spectrum(spec)) have_spec = 1;
    if (now - t_sent >= PERIOD_MS && usb_free()) collect = 1;    /* пора собирать новый пакет */
    if (fft_link_raw_peaks(pack)) {
        t_data = now;
        if (collect) {
            uint16_t first = (uint16_t)((pack[0] << 8) | pack[1]);
            if (first != next_frame) count = 0;             /* был пропуск: собираем заново */
            next_frame = first + FFT_PEAKS;
            memcpy(out + HEAD + count * 8, pack, 512);
            count += FFT_PEAKS;
            if (count == RECORDS) { send(RECORDS);  count = 0;  collect = 0; }
        }
    } else if (collect && now - t_data > 200 && now - t_sent >= 200) {
        send(0);  count = 0;  collect = 0;                  /* СТОП или нет АЦП: сообщаем состояние */
    }
    if (now - t_data > 500 && now - t_try >= 1000) {        /* тишина: Cyclone ещё отвечает? */
        fft_state_t s;
        t_try = now;
        if (fft_link_state(&s) != 0) { live = 0; count = 0; have_spec = 0; }
    }
}
