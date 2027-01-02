/* Приём результатов FFT с Cyclone V по SPI. STM32F411, HAL.
 *
 * CubeMX:
 *   HSE 25 МГц, PLL M 25, N 192, P 2, Q 4: SYSCLK и APB2 96 МГц, USB 48 МГц
 *   SPI1: Full-Duplex Master, 8 бит, MSB first, CPOL Low, CPHA 1 Edge, NSS Software, делитель 4 (24 МГц)
 *         PA5 SCK, PA6 MISO, PA7 MOSI, скорость ножек Very High
 *         DMA: SPI1_RX (приоритет Very High) и SPI1_TX, обычный режим, байты
 *   PA4  GPIO Output, начальный уровень High, Very High    -> spi_cs_n
 *   PB0  GPIO_EXTI0, Rising, Pull-down, прерывание          <- drdy
 *
 * Размер FFT меняется на ходу: cfg.logn = 10, 11, 12, 13 (1024, 2048, 4096, 8192) и fft_link_apply().
 */
#ifndef FFT_LINK_H
#define FFT_LINK_H
#include <stdint.h>

#define FFT_FS        200000000.0f  /* частота АЦП, Гц */
#define FFT_PEAKS     64            /* записей в пачке */
#define FFT_MAX_BINS  4096          /* бинов при N = 8192 */

/* настройки Cyclone, действуют только после fft_link_apply() */
typedef enum { FFT_SIN, FFT_SAW, FFT_TRI } fft_shape_t;
typedef struct {
    uint8_t     run;                /* 1 = ПУСК, 0 = СТОП */
    uint8_t     use_gen;            /* 1 = встроенный генератор, 0 = АЦП */
    uint8_t     logn;               /* размер FFT = 2^logn точек, 10..13 */
    uint8_t     avg_log2;           /* средний спектр по 2^avg_log2 кадрам, от 20-logn до 12: чаще STM не успеет его прочитать */
    float       lo_hz, hi_hz;       /* где искать пик */
    float       threshold_db;       /* ниже этого уровня сигнала нет */
    fft_shape_t shape;              /* дальше параметры генератора */
    float       f1_hz, bw_hz;
    uint16_t    t_us;               /* Tпрох., 10..2600: SAW один проход, TRI вверх t_us и вниз t_us */
    float       level_db;
} fft_cfg_t;

#define FFT_CFG_DEFAULT { 1, 1, 12, 10, 1.0e6f, 99.0e6f, -70.0f, FFT_SAW, 22.0e6f, 200.0e3f, 400, -3.0f }
#define FFT_CFG_LEN 25

typedef struct {
    uint8_t  run, use_gen, adc_ok;  /* adc_ok: от АЦП идут отсчёты */
    uint8_t  logn;                  /* размер FFT = 2^logn */
    uint8_t  applied, errors;       /* сколько пакетов настроек принято и отвергнуто */
    uint16_t overload;              /* сколько тактов вход упирался в край шкалы */
    uint16_t frames;                /* кадров с начала ПУСКА, по кругу */
} fft_state_t;

/* разбор байтов, от HAL не зависит */
int  fft_size(const fft_cfg_t *c);                      /* logn и усреднение в допустимых пределах */
int  fft_averaging(const fft_cfg_t *c);
void fft_encode_cfg(const fft_cfg_t *c, uint8_t out[FFT_CFG_LEN]);
void fft_parse_state(const uint8_t *d, fft_state_t *s);                     /* 8 байт */
int  fft_peaks_whole(const uint8_t *d);   /* 1 = номера кадров в пачке из 64 записей идут подряд */

/* работа с железом */
int  fft_link_init(void);           /* 0 = связь есть, иначе проверить провода */
/* Отправить настройки и начать заново. 0 = Cyclone принял. Звать из while(1), не из прерывания. */
int  fft_link_apply(const fft_cfg_t *c);
int  fft_link_state(fft_state_t *s);  /* 0 = прочитано */
void fft_link_drdy(void);           /* звать из HAL_GPIO_EXTI_Callback */
void fft_link_dma_done(void);       /* звать из HAL_SPI_TxRxCpltCallback */
void fft_link_dma_error(void);      /* звать из HAL_SPI_ErrorCallback */

/* Звать в while(1). Данные как есть из Cyclone, в герцы и дБ их переводит компьютер.
   1 = в d новые 64 записи пика по 8 байт. Приходят раз в 64 кадра: от 0.33 мс при 1024 до 2.6 мс при 8192. */
int  fft_link_raw_peaks(uint8_t d[512]);
/* 1 = в d новый средний спектр, по 2 байта на бин, всего 2^fft_logn байт */
int  fft_link_raw_spectrum(uint8_t d[2 * FFT_MAX_BINS]);

extern volatile uint8_t  fft_logn;  /* размер FFT, с которым сейчас работает Cyclone */
extern volatile uint32_t fft_lost;  /* пропущено пачек */
#endif
