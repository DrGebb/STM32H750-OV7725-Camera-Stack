/**
 * @file    port_stm32h750_xclk.h
 * @brief   XCLK clock signal generator (PA8) for the OV7725 camera sensor on STM32H750.
 */

#ifndef PORT_STM32H750_XCLK_H
#define PORT_STM32H750_XCLK_H

#include "cam_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Clock source selection for the PA8 (DVP_XCLK) output pin. */
typedef enum {
    PORT_XCLK_SRC_MCO1_HSI48 = 0,   /**< MCO1 (AF0) sourced from HSI48 (48 MHz / div, default 12 MHz). */
    PORT_XCLK_SRC_MCO1_HSE   = 1,   /**< MCO1 (AF0) sourced from HSE (25 MHz / div, e.g., 12.5 MHz). */
    PORT_XCLK_SRC_TIM1_CH1   = 2    /**< TIM1_CH1 50% duty-cycle PWM (AF1). Conflicts with LCD TIM1_CH2N. */
} port_xclk_src_t;

/** @brief Configuration parameters for the XCLK generator. */
typedef struct {
    port_xclk_src_t source;
    uint32_t        target_hz;      /**< Target XCLK frequency in Hz (OV7725 range: 10..48 MHz). */
    uint32_t        src_clk_hz;     /**< Source clock frequency in Hz (HSE: 25 MHz; TIM1: 150 MHz;
                                         0 defaults to 48 MHz for HSI48). */
} port_xclk_h750_cfg_t;

/**
 * @brief  Start XCLK generation on PA8.
 * @param[in]  cfg            Clock source and target frequency configuration.
 * @param[out] out_actual_hz  Optional destination pointer for the achieved frequency in Hz (may be NULL).
 * @return CAM_OK on success, or an error status code on invalid arguments or configuration failure.
 */
cam_status_t port_xclk_h750_start(const port_xclk_h750_cfg_t *cfg,
                                  uint32_t *out_actual_hz);

/**
 * @brief  Stop XCLK generation and reconfigure PA8 as analog input (no pull).
 * @param[in] source  Active XCLK clock source to disable.
 */
void port_xclk_h750_stop(port_xclk_src_t source);

#ifdef __cplusplus
}
#endif

#endif /* PORT_STM32H750_XCLK_H */