/* Проверка fft_link.c и fft_parse.c на компьютере, без платы: SPI и Cyclone заменены заглушкой.
 * Сборка и запуск из этой папки (нужен gcc, например из MSYS2 или WSL):
 *   gcc -std=c11 -Wall -Istub -I../Core/Inc test_link.c ../Core/Src/fft_parse.c -lm -o test_link && ./test_link
 */
#include "../Core/Src/fft_link.c"
#include <stdio.h>

/* ---- заглушка: Cyclone отвечает на команды 0x03 и 0x02 ---- */
static GPIO_TypeDef gpio;
GPIO_TypeDef *GPIOA = &gpio;
static DMA_HandleTypeDef dma_tx = { HAL_DMA_STATE_READY }, dma_rx = { HAL_DMA_STATE_READY };
SPI_HandleTypeDef hspi1 = { 0, &dma_tx, &dma_rx };

static uint8_t fpga_logn = 12, fpga_applied, fpga_run = 1;
static int fail_next;          /* сколько следующих обменов испортить */
static int fail_after_apply;   /* испортить ответ на пакет настроек, но принять его */
static uint32_t tick;

void HAL_DMA_IRQHandler(DMA_HandleTypeDef *h) { h->State = HAL_DMA_STATE_READY; }
HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef *h, uint8_t *o, uint8_t *i, uint16_t n)
{ (void)h; (void)o; (void)i; (void)n; return HAL_OK; }
HAL_StatusTypeDef HAL_SPI_Abort(SPI_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_SPI_StateTypeDef HAL_SPI_GetState(SPI_HandleTypeDef *h) { (void)h; return HAL_SPI_STATE_READY; }
HAL_StatusTypeDef HAL_SPI_DeInit(SPI_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_SPI_Init(SPI_HandleTypeDef *h) { (void)h; return HAL_OK; }
uint32_t HAL_GetTick(void) { return tick++; }
void HAL_Delay(uint32_t ms) { tick += ms; }

HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *h, uint8_t *o, uint8_t *in, uint16_t n, uint32_t t)
{
    (void)h; (void)t;
    memset(in, 0, n);
    if (o[0] == 0x02 && n >= 2 + FFT_CFG_LEN) {
        uint8_t sum = 0xA5;
        for (int k = 0; k < FFT_CFG_LEN - 1; k++) sum += o[2 + k];
        if (sum == o[2 + FFT_CFG_LEN - 1]) { fpga_applied++; fpga_logn = o[3] >> 4; fpga_run = o[2] & 1; }
        if (fail_after_apply) { fail_after_apply = 0; return HAL_ERROR; }
    }
    if (fail_next) { fail_next--; return HAL_ERROR; }
    in[0] = 0xA5;
    if (o[0] == 0x00 && n >= 6) memcpy(in + 2, "FFT1", 4);
    if (o[0] == 0x03 && n >= 10) {
        in[2] = 0x03;
        in[3] = (uint8_t)(fpga_logn << 4 | 2 | fpga_run);
        in[4] = fpga_applied;
    }
    return HAL_OK;
}

static int bad;
#define CHECK(c, what) do { if (!(c)) { bad++; printf("  OSHIBKA: %s\n", what); } } while (0)

static void peaks(uint8_t *d, uint16_t first, int torn_at)
{
    for (int i = 0; i < FFT_PEAKS; i++) {
        uint16_t f = (uint16_t)(first + i + (i >= torn_at ? 128 : 0));
        d[8 * i] = (uint8_t)(f >> 8);
        d[8 * i + 1] = (uint8_t)f;
    }
}

int main(void)
{
    fft_cfg_t c = FFT_CFG_DEFAULT;
    uint8_t d[512];

    printf("1. Svyaz i nastroiki\n");
    CHECK(fft_link_init() == 0, "init");
    CHECK(fft_link_apply(&c) == 0 && running == 1, "apply");

    printf("2. Odna pomeha pri chtenii sostoyaniya: nastroiki prinyaty, priyom idyot\n");
    c.logn = 10;
    fail_next = 1;
    CHECK(fft_link_apply(&c) == 0, "vtoraya popytka");
    CHECK(running == 1 && fft_logn == 10, "rabotaet s 1024");

    printf("3. Cyclone ne otvechaet: priyom ne ostanavlivaetsya\n");
    c.logn = 13;
    fail_next = 4;
    CHECK(fft_link_apply(&c) != 0, "oshibka vozvrashchena");
    CHECK(running == 1, "priyom ne ostanovlen");
    fail_next = 0;

    printf("4. Otvet na paket isporchen, no Cyclone ego prinyal\n");
    c.logn = 11;
    fail_after_apply = 1;
    CHECK(fft_link_apply(&c) == 0 && fft_logn == 11, "razmer 2048 prinyat");

    printf("5. Razmer smenilsya bez vedoma STM: uznayom pri chtenii sostoyaniya\n");
    fft_state_t s;
    fpga_logn = 12;
    CHECK(fft_link_state(&s) == 0 && fft_logn == 12 && running == 1, "razmer 4096");

    printf("6. Pachka pikov\n");
    peaks(d, 65530, 64);
    CHECK(fft_peaks_whole(d), "celaya pachka, nomer kadra perehodit cherez 0");
    peaks(d, 100, 20);
    CHECK(!fft_peaks_whole(d), "smeshannaya pachka");
    peaks(rxp[0] + 2, 200, 30);
    ready = 1;
    uint32_t lost = fft_lost;
    CHECK(fft_link_raw_peaks(d) == 0 && fft_lost == lost + 1 && ready == 0, "smeshannaya pachka otbroshena");
    peaks(rxp[1] + 2, 300, 64);
    ready = 2;
    CHECK(fft_link_raw_peaks(d) == 1 && d[0] == 1 && d[1] == 44, "celaya pachka otdana");

    if (bad == 0) printf("=== PASS ===\n");
    else          printf("=== FAIL: oshibok %d ===\n", bad);
    return bad != 0;
}
