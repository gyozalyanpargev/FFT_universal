#include "main.h"
#include "fft_link.h"
#include <string.h>

extern SPI_HandleTypeDef hspi1;

#define CS_LOW()   (GPIOA->BSRR = (uint32_t)GPIO_PIN_4 << 16)
#define CS_HIGH()  (GPIOA->BSRR = GPIO_PIN_4)

#define LEN_PEAKS  (2 + 512)
#define PART       256                 /* спектр читаем кусками по 128 бинов   */
#define NO_PART    255

enum { IDLE, PEAKS, SPEC };

static uint8_t tx[LEN_PEAKS];
static uint8_t rxp[2][LEN_PEAKS];           /* одну пачку принимаем, другую разбираем */
static uint8_t rxs[2 + PART];
static uint8_t spec[2 * FFT_MAX_BINS];
static volatile uint8_t  state = IDLE, running;
static volatile uint8_t  wr, ready, again;  /* ready: 0 нет, 1 или 2 = номер буфера + 1 */
static volatile uint8_t  part = NO_PART, spec_ready, page = 0xFF;
volatile uint8_t  fft_logn = 12;
volatile uint32_t fft_lost;

static void go(uint8_t cmd, uint8_t *rx, uint16_t len, uint8_t st)
{
    /* Конец передачи и конец приёма приходят разными прерываниями. Если приём обработан первым,
       для HAL передатчик ещё занят: новый обмен не начнётся, и SPI останется занятым навсегда.
       Поэтому сначала закрываем прошлую передачу. */
    if (hspi1.hdmatx->State != HAL_DMA_STATE_READY) HAL_DMA_IRQHandler(hspi1.hdmatx);
    state = st;
    tx[0] = cmd;
    CS_LOW();
    if (HAL_SPI_TransmitReceive_DMA(&hspi1, tx, rx, len) != HAL_OK) {
        CS_HIGH();
        state = IDLE;
        fft_lost++;
    }
}

/* короткий обмен с ожиданием, когда DMA свободен */
static int talk(uint8_t *out, uint8_t *in, uint16_t len)
{
    CS_LOW();
    HAL_StatusTypeDef s = HAL_SPI_TransmitReceive(&hspi1, out, in, len, 10);
    CS_HIGH();
    return s != HAL_OK;
}

/* остановить приём и дождаться конца идущего DMA. Если он завис, оборвать */
static int pause(void)
{
    uint32_t t = HAL_GetTick();
    running = 0;
    again = 0;
    while (state != IDLE)
        if (HAL_GetTick() - t > 5) {
            HAL_SPI_Abort(&hspi1);
            CS_HIGH();
            state = IDLE;
            again = 0;
        }
    return 0;
}

static int read_state(fft_state_t *s)
{
    uint8_t out[10] = { 0x03 }, in[10];
    if (talk(out, in, sizeof in) || in[0] != 0xA5 || in[2] != 0x03) return 1;
    fft_parse_state(in + 2, s);
    return 0;
}

int fft_link_init(void)
{
    uint8_t r[6];
    fft_state_t s;
    running = 0;
    CS_HIGH();
    if (HAL_SPI_GetState(&hspi1) != HAL_SPI_STATE_READY) {      /* SPI застрял: включить заново */
        HAL_SPI_DeInit(&hspi1);
        HAL_SPI_Init(&hspi1);
    }
    HAL_Delay(1);
    memset(tx, 0, sizeof tx);
    if (talk(tx, r, sizeof r)) return 1;
    if (r[0] != 0xA5 || memcmp(r + 2, "FFT1", 4) != 0) return 2;
    if (read_state(&s)) return 3;
    fft_logn = s.logn;
    return 0;
}

/* Cyclone сменил размер FFT: спектр старого размера больше не собираем */
static void adopt_logn(uint8_t logn)
{
    if (logn == fft_logn) return;
    fft_logn = logn;
    spec_ready = 0;
    part = NO_PART;
    page = 0xFF;
}

/* состояние со второй попыткой: одна помеха на проводах не должна всё останавливать */
static int read_state_twice(fft_state_t *s)
{
    return read_state(s) && read_state(s);
}

int fft_link_apply(const fft_cfg_t *c)
{
    fft_state_t was, now;
    uint8_t out[2 + FFT_CFG_LEN] = { 0x02 }, in[2 + FFT_CFG_LEN];
    uint8_t old = running;
    if (pause()) return 1;
    if (read_state_twice(&was)) {               /* до Cyclone не достучались: работаем как было */
        running = old;
        return 2;
    }
    fft_encode_cfg(c, out + 2);
    int bad = talk(out, in, sizeof out);
    if (read_state_twice(&now)) {               /* неизвестно, принял ли: приём не останавливаем */
        running = old;
        return 2;
    }
    if (now.applied == was.applied) {           /* не принял: работает по-старому */
        adopt_logn(now.logn);
        running = old;
        return bad ? 2 : 3;
    }
    fft_logn = now.logn;                        /* принял, даже если ответ на сам пакет пришёл с ошибкой */
    ready = 0;                                  /* старые данные выбросить */
    spec_ready = 0;
    part = NO_PART;
    page = 0xFF;
    running = c->run;
    return 0;
}

int fft_link_state(fft_state_t *s)
{
    uint8_t old = running;
    if (pause()) return 1;
    int r = read_state(s);
    if (r == 0) adopt_logn(s->logn);
    running = old;
    return r;
}

void fft_link_drdy(void)
{
    if (!running) return;
    if (state != IDLE) { again = 1; return; }
    go(0x01, rxp[wr], LEN_PEAKS, PEAKS);
}

void fft_link_dma_done(void)
{
    uint8_t was = state;
    CS_HIGH();
    state = IDLE;
    if (was == PEAKS) {
        uint8_t pg = rxp[wr][1] & 1;
        if (ready) fft_lost++;              /* прошлую пачку ещё не забрали: пишем поверх этой */
        else { ready = wr + 1; wr ^= 1; }
        if (page == 0xFF) page = pg;        /* первого спектра ещё нет, ждём смены страницы */
        if (part == NO_PART && !spec_ready && pg != page) { page = pg; part = 0; }
    } else if (was == SPEC) {
        memcpy(spec + part * PART, rxs + 2, PART);
        if (++part == 1u << (fft_logn - 8)) { part = NO_PART; spec_ready = 1; }
    }
    if (again) {                            /* пачка пиков важнее спектра */
        again = 0;
        go(0x01, rxp[wr], LEN_PEAKS, PEAKS);
    } else if (part != NO_PART && running)  /* в паузах читаем спектр кусок за куском */
        go(0x20 + part, rxs, 2 + PART, SPEC);
}

void fft_link_dma_error(void)
{
    CS_HIGH();
    state = IDLE;
    again = 0;
    fft_lost++;
}

int fft_link_raw_peaks(uint8_t d[512])
{
    uint8_t n = ready;
    if (!n) return 0;
    memcpy(d, rxp[n - 1] + 2, 512);
    ready = 0;
    if (!fft_peaks_whole(d)) {              /* читали дольше 64 кадров: пачка смешана с новой */
        fft_lost++;
        return 0;
    }
    return 1;
}

int fft_link_raw_spectrum(uint8_t d[2 * FFT_MAX_BINS])
{
    if (!spec_ready) return 0;
    memcpy(d, spec, 1u << fft_logn);
    spec_ready = 0;
    return 1;
}
