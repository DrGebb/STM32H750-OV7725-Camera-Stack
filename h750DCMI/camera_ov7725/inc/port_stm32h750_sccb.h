/**
 * @file    port_stm32h750_sccb.h
 * @brief   SCCB (I2C1 PB8/PB9) and optional PWDN (PA7/SB1) port for STM32H750VBT6.
 *
 * Implementation notes (in .c):
 *  - bare-metal CMSIS register access without HAL;
 *  - SCCB-compliant framing: register-address write phase terminates with STOP
 *    (no Repeated Start) prior to the read phase;
 *  - automatic I2C_TIMINGR calculation for the configured i2c_clk_hz (~100 kHz);
 *  - bus recovery sequence (9 SCL clock pulses + STOP) for a stuck-low SDA line.
 */

#ifndef PORT_STM32H750_SCCB_H
#define PORT_STM32H750_SCCB_H

#include "cam_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Initialization parameters for the STM32H750 SCCB port. */
typedef struct {
    uint32_t i2c_clk_hz;            /**< I2C1 kernel clock frequency in Hz (e.g., 75000000 Hz PCLK1). */
    uint32_t timeout_ms;            /**< Flag wait timeout per transaction in ms (0 defaults to 20 ms). */
    bool     use_pa7_pwdn;          /**< True if solder bridge SB1 is closed and PA7 drives DVP_PWDN. */
    bool     pwdn_active_high;      /**< PWDN active polarity (true for OV7725). */
    bool     enable_internal_pullup;/**< Enable internal pull-ups on PB8/PB9 in addition to external pull-ups. */
} port_sccb_h750_cfg_t;

/** @brief Runtime context for the SCCB port. */
typedef struct {
    port_sccb_h750_cfg_t  cfg;
    const cam_osal_ops_t *osal;
    bool                  initialized;
} port_sccb_h750_ctx_t;

/**
 * @brief  Initialize I2C1 (PB8/PB9, AF4, open-drain) and optionally PA7 (PWDN).
 *         Populates the cam_bus_ops_t interface for use with ov7725_init_ctx().
 * @param[out] ctx      Pointer to SCCB port context.
 * @param[in]  cfg      Pointer to port configuration parameters.
 * @param[in]  osal     Pointer to OSAL interface for timeouts and delays.
 * @param[out] out_bus  Destination cam_bus_ops_t operations table.
 * @return CAM_OK on success, or an error status code on failure.
 */
cam_status_t port_sccb_h750_init(port_sccb_h750_ctx_t *ctx,
                                 const port_sccb_h750_cfg_t *cfg,
                                 const cam_osal_ops_t *osal,
                                 cam_bus_ops_t *out_bus);

/**
 * @brief  Disable I2C1 and return its clock and GPIO pins to a safe state.
 * @param[in,out] ctx  Pointer to SCCB port context.
 * @return CAM_OK on success, or an error status code on invalid arguments or state.
 */
cam_status_t port_sccb_h750_deinit(port_sccb_h750_ctx_t *ctx);

/**
 * @brief  Recover a stalled SCCB/I2C bus (9 SCL pulses, STOP condition, and I2C1 reset).
 * @param[in,out] ctx  Pointer to SCCB port context.
 * @return CAM_OK on success, or an error status code on failure.
 */
cam_status_t port_sccb_h750_recover(port_sccb_h750_ctx_t *ctx);

#ifdef __cplusplus
}
#endif

#endif /* PORT_STM32H750_SCCB_H */