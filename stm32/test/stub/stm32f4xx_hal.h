/* Заглушка HAL для проверки на компьютере: только то, что нужно fft_link.c */
#include <stdint.h>
typedef enum {HAL_OK,HAL_ERROR,HAL_BUSY,HAL_TIMEOUT} HAL_StatusTypeDef;
typedef enum {HAL_DMA_STATE_RESET, HAL_DMA_STATE_READY, HAL_DMA_STATE_BUSY} HAL_DMA_StateTypeDef;
typedef enum {HAL_SPI_STATE_RESET, HAL_SPI_STATE_READY} HAL_SPI_StateTypeDef;
typedef struct { volatile uint32_t BSRR; } GPIO_TypeDef;
typedef struct { HAL_DMA_StateTypeDef State; } DMA_HandleTypeDef;
typedef struct { void *Instance; DMA_HandleTypeDef *hdmatx, *hdmarx; } SPI_HandleTypeDef;
extern GPIO_TypeDef *GPIOA;
#define GPIO_PIN_4 0x10u
void HAL_DMA_IRQHandler(DMA_HandleTypeDef*);
HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef*,uint8_t*,uint8_t*,uint16_t);
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef*,uint8_t*,uint8_t*,uint16_t,uint32_t);
HAL_StatusTypeDef HAL_SPI_Abort(SPI_HandleTypeDef*);
HAL_SPI_StateTypeDef HAL_SPI_GetState(SPI_HandleTypeDef*);
HAL_StatusTypeDef HAL_SPI_DeInit(SPI_HandleTypeDef*); HAL_StatusTypeDef HAL_SPI_Init(SPI_HandleTypeDef*);
uint32_t HAL_GetTick(void); void HAL_Delay(uint32_t);
