/**
 * @file    port_stm32h750_dcmi_dma.h
 * @brief   Bare-metal DCMI + DMAMUX1 + DMA1_Stream0 capture port for STM32H750VBT6 (HAL-free).
 *
 * Pinout (WeAct STM32H750, AF13):
 *   PA4 = HSYNC, PA6 = PIXCLK, PB7 = VSYNC
 *   PC6 = D0, PC7 = D1, PE0 = D2, PE1 = D3, PE4 = D4, PD3 = D5, PE5 = D6, PE6 = D7
 */

#ifndef PORT_STM32H750_DCMI_DMA_H
#define PORT_STM32H750_DCMI_DMA_H

#include "cam_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Configuration parameters for the DCMI + DMA1_Stream0 capture port. */
typedef struct {
    uint32_t dcmi_irq_prio;     /**< NVIC priority for DCMI_IRQn (0..15, e.g., 5). */
    uint32_t dma_irq_prio;      /**< NVIC priority for DMA1_Stream0_IRQn (0..15, e.g., 5). */
    bool     manage_dcache;     /**< True to invoke SCB_InvalidateDCache_by_Addr for frame buffers;
                                     false if buffers reside in a non-cacheable MPU region. */
    bool     enable_dma_fifo;   /**< True to enable the DMA1 FIFO (recommended). */
} port_dcmi_h750_cfg_t;

/** @brief Runtime context for the DCMI + DMA capture port. */
typedef struct {
    port_dcmi_h750_cfg_t   cfg;
    cam_capture_event_cb_t isr_cb;
    void                  *cb_ctx;
    cam_capture_cfg_t      active_cap_cfg;
    uint32_t               active_bytes;
    bool                   double_buf_mode;
    bool                   initialized;
    bool                   configured;
    bool                   running;
} port_dcmi_h750_ctx_t;

/**
 * @brief  Initialize the port context and populate the cam_capture_ops_t vtable.
 *         Hardware initialization of GPIO, DCMI, and DMA occurs inside ops->init().
 * @param[out] ctx      Pointer to capture port context.
 * @param[in]  cfg      Pointer to port configuration parameters.
 * @param[out] out_ops  Destination cam_capture_ops_t operations table.
 * @return CAM_OK on success, or an error status code on invalid arguments.
 */
cam_status_t port_dcmi_h750_bind(port_dcmi_h750_ctx_t *ctx,
                                 const port_dcmi_h750_cfg_t *cfg,
                                 cam_capture_ops_t *out_ops);

/**
 * @brief  DCMI_IRQHandler dispatch routine (call from the interrupt vector handler).
 * @param[in,out] ctx  Pointer to capture port context.
 */
void port_dcmi_h750_dcmi_irq_handler(port_dcmi_h750_ctx_t *ctx);

/**
 * @brief  DMA1_Stream0_IRQHandler dispatch routine (call from the interrupt vector handler).
 * @param[in,out] ctx  Pointer to capture port context.
 */
void port_dcmi_h750_dma_irq_handler(port_dcmi_h750_ctx_t *ctx);

#ifdef __cplusplus
}
#endif

#endif /* PORT_STM32H750_DCMI_DMA_H */