/**
 * @file    st7735_port_h7.h
 * @brief   STM32H750 LL + RTX5 hardware port for WeAct 0.96" ST7735 display.
 * @details Implements the low-level SPI4/GPIOE transport and backlight control
 *          used to populate the platform-independent @ref st7735_io_t vtable.
 *
 *          Pin mapping (WeAct MiniSTM32H7xx, SPI4):
 *          - PE10 : Backlight (GPIO Output, Active-LOW by default; TIM1_CH2N capable)
 *          - PE11 : CS        (GPIO Output, software NSS, Active-LOW)
 *          - PE12 : SPI4_SCK  (AF5)
 *          - PE13 : DC / RS   (GPIO Output; NOTE: hardware SPI4_MISO, kept as GPIO!)
 *          - PE14 : SPI4_MOSI (AF5)
 *
 *          Clocking:
 *          - SPI45 kernel clock : HSE (25 MHz) via LL_RCC_SPI45_CLKSOURCE_HSE
 *          - SPI4 bus clock     : APB2 (LL_APB2_GRP1_PERIPH_SPI4)
 *          - Initial prescaler  : DIV4 (6.25 MHz)
 */

#ifndef ST7735_PORT_H7_H
#define ST7735_PORT_H7_H

#ifdef __cplusplus
extern "C" {
#endif

#include "st7735.h"
#include <stdbool.h>
#include <stdint.h>

/**
 * @brief  STM32H750 hardware port context for the ST7735 display driver.
 * @note   Must remain alive for as long as the associated @ref st7735_t
 *         instance uses the populated @ref st7735_io_t interface.
 */
typedef struct
{
    bool     is_initialized;    /**< true after successful st7735_port_h7_init(). */
    bool     bl_active_low;     /**< Backlight polarity; true for WeAct board (0 = ON, 1 = OFF). */
    uint32_t tx_timeout_loops;  /**< Polling safety guard iteration limit for TXP / TXC waits. */
} st7735_port_h7_t;

/**
 * @brief  Initialize RCC, GPIOE, SPI4 (LL, Simplex TX, 8-bit, HSE/4) and
 *         populate the platform-independent @ref st7735_io_t interface.
 * @note   Backlight is left OFF after init so garbage GRAM is never shown.
 *         Must be called before st7735_init().
 * @param[in,out]  port    Pointer to port context (kept alive while display is used).
 * @param[out]     io_out  Pointer to IO vtable to be filled for st7735_init().
 * @return 0 on success, negative on error.
 */
int st7735_port_h7_init(st7735_port_h7_t *port, st7735_io_t *io_out);

/**
 * @brief  Turn backlight off and cleanly disable SPI4.
 * @param[in,out]  port  Pointer to initialized port context.
 * @return 0 on success, negative on error.
 */
int st7735_port_h7_deinit(st7735_port_h7_t *port);

/**
 * @brief  Direct on/off control for backlight pin (PE10).
 * @param[in]  port  Pointer to initialized port context.
 * @param[in]  on    true = backlight ON, false = backlight OFF.
 */
void st7735_port_h7_set_backlight(const st7735_port_h7_t *port, bool on);

#ifdef __cplusplus
}
#endif

#endif /* ST7735_PORT_H7_H */