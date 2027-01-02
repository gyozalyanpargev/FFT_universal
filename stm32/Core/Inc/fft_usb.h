/* Связь с прибором на компьютере по USB (виртуальный COM-порт).
 *
 * Нужно в CubeMX: USB_OTG_FS Device_Only, USB_DEVICE класс Communication Device Class,
 * такты M 25, N 192, P 2, Q 4 (процессор 96 МГц, USB 48 МГц).
 *
 * Есть Cyclone: в компьютер идут его данные.
 * Нет Cyclone: STM сам создаёт такой же зуб, чтобы проверить USB и прибор. Прибор это показывает.
 */
#ifndef FFT_USB_H
#define FFT_USB_H

void fft_usb_init(void);        /* один раз, после MX_USB_DEVICE_Init() */
void fft_usb_task(void);        /* в while(1), без задержек рядом */

#endif
