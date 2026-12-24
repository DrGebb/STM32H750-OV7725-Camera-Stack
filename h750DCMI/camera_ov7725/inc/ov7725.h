/**
 * @file    ov7725.h
 * @brief   OmniVision OV7725 image sensor driver (independent of HAL, CMSIS, and RTOS).
 */

#ifndef OV7725_H
#define OV7725_H

#include "cam_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief OV7725 sensor device context. */
typedef struct {
    const cam_bus_ops_t  *bus;
    const cam_osal_ops_t *osal;
    uint8_t               addr7;        /**< 7-bit SCCB address (typically OV7725_SCCB_ADDR_7BIT = 0x21). */
    uint16_t              width;
    uint16_t              height;
    cam_pixfmt_t          pixfmt;
    bool                  hmirror;
    bool                  vflip;
    bool                  test_pattern;
    uint8_t               clkrc;        /**< Cached CLKRC (0x11) register value. */
    uint8_t               com4_pll;     /**< PLL multiplier field from OV7725_COM4_PLL_*. */
    bool                  initialized;
} ov7725_dev_t;

/**
 * @brief  Initialize the software sensor context without performing bus transactions.
 * @param[out] dev    Pointer to OV7725 device context.
 * @param[in]  bus    SCCB/I2C bus interface with optional PWDN/RESET callbacks.
 * @param[in]  osal   OSAL delay interface (may be NULL only if delays are not required).
 * @param[in]  addr7  7-bit SCCB address (0 selects default OV7725_SCCB_ADDR_7BIT = 0x21).
 * @return CAM_OK on success, or CAM_ERR_INVALID_ARG on invalid arguments.
 */
cam_status_t ov7725_init_ctx(ov7725_dev_t *dev,
                             const cam_bus_ops_t *bus,
                             const cam_osal_ops_t *osal,
                             uint8_t addr7);

/**
 * @brief  Bind an OV7725 device context to the generic cam_sensor_ops_t vtable interface.
 * @param[in]  dev      Pointer to initialized OV7725 device context.
 * @param[out] out_ops  Destination sensor operations table.
 * @return CAM_OK on success, or CAM_ERR_INVALID_ARG on NULL pointers.
 */
cam_status_t ov7725_bind_sensor_ops(ov7725_dev_t *dev, cam_sensor_ops_t *out_ops);

/**
 * @brief  Populate default DCMI synchronization parameters for the OV7725 default register set
 *         (8-bit bus, rising PCLK edge, active-high HREF/VSYNC with blanking LOW).
 * @param[out] out_sync  Destination synchronization configuration structure.
 */
void ov7725_get_default_sync_cfg(cam_sync_cfg_t *out_sync);

/**
 * @brief  Verify sensor presence and read chip identifiers (MIDH:MIDL and PID:VER).
 * @param[in]  dev           Pointer to OV7725 device context.
 * @param[out] out_manuf_id  Optional destination pointer for the manufacturer ID.
 * @param[out] out_dev_id    Optional destination pointer for the device ID.
 * @return CAM_OK on match, CAM_ERR_DEVICE_ID on mismatch, or bus error status.
 */
cam_status_t ov7725_probe(ov7725_dev_t *dev,
                          uint16_t *out_manuf_id,
                          uint16_t *out_dev_id);

/**
 * @brief  Execute hardware (if bus->set_reset is provided) and software reset,
 *         then load the baseline register configuration table.
 * @param[in,out] dev  Pointer to OV7725 device context.
 * @return CAM_OK on success, or an error status code on bus failure.
 */
cam_status_t ov7725_reset(ov7725_dev_t *dev);

/**
 * @brief  Apply a complete camera configuration descriptor.
 *         Outputs the matching cam_sync_cfg_t parameters for DCMI setup
 *         (including byte_skip_enable when CAM_PIXFMT_GRAY8 is selected).
 * @param[in,out] dev       Pointer to OV7725 device context.
 * @param[in]     cfg       Requested camera configuration.
 * @param[out]    out_sync  Optional destination pointer for output synchronization settings.
 * @return CAM_OK on success, or an error status code on invalid settings or bus failure.
 */
cam_status_t ov7725_apply_config(ov7725_dev_t *dev,
                                 const cam_config_t *cfg,
                                 cam_sync_cfg_t *out_sync);

/**
 * @brief  Configure the output pixel format (RGB565_BE, YUV422_YUYV/UYVY, GRAY8, BAYER_RAW8).
 * @param[in,out] dev       Pointer to OV7725 device context.
 * @param[in]     fmt       Target pixel format.
 * @param[out]    out_sync  Optional destination pointer for updated synchronization settings.
 * @return CAM_OK on success, CAM_ERR_NOT_SUPPORTED for unsupported formats, or bus error status.
 */
cam_status_t ov7725_set_pixformat(ov7725_dev_t *dev,
                                  cam_pixfmt_t fmt,
                                  cam_sync_cfg_t *out_sync);

/**
 * @brief  Configure output frame resolution (1..640 x 1..480).
 *         Selects QVGA/VGA sensor window and DSP scaling parameters automatically.
 * @param[in,out] dev     Pointer to OV7725 device context.
 * @param[in]     width   Output width in pixels (1..640).
 * @param[in]     height  Output height in lines (1..480).
 * @return CAM_OK on success, or an error status code on out-of-range dimensions or bus failure.
 */
cam_status_t ov7725_set_framesize(ov7725_dev_t *dev,
                                  uint16_t width,
                                  uint16_t height);

/**
 * @brief  Configure horizontal mirror and vertical flip orientation.
 *         Automatically updates HREF/VSTART alignment when vflip changes state.
 * @param[in,out] dev      Pointer to OV7725 device context.
 * @param[in]     hmirror  Horizontal mirror enable state.
 * @param[in]     vflip    Vertical flip enable state.
 * @return CAM_OK on success, or an error status code on bus failure.
 */
cam_status_t ov7725_set_mirror_flip(ov7725_dev_t *dev, bool hmirror, bool vflip);

/**
 * @brief  Enable or disable the built-in DSP color bar test pattern generator.
 *         Used for verifying D[7:0] bus integrity, sync polarities, and byte ordering.
 * @param[in,out] dev     Pointer to OV7725 device context.
 * @param[in]     enable  True to enable the color bar generator, false to disable.
 * @return CAM_OK on success, or an error status code on bus failure.
 */
cam_status_t ov7725_set_test_pattern(ov7725_dev_t *dev, bool enable);

/**
 * @brief  Enter or exit standby mode via bus->set_pwdn, or COM2_SOFT_SLEEP if unavailable.
 * @param[in,out] dev     Pointer to OV7725 device context.
 * @param[in]     enable  True to enter standby, false to wake.
 * @return CAM_OK on success, or an error status code on bus failure.
 */
cam_status_t ov7725_set_standby(ov7725_dev_t *dev, bool enable);

/**
 * @brief  Configure internal sensor clocking (CLKRC prescaler and COM4 PLL multiplier).
 *         F_int = F_xclk * PLL / ((clkrc[5:0] + 1) * 2).
 * @param[in,out] dev       Pointer to OV7725 device context.
 * @param[in]     clkrc     CLKRC register value (0x11).
 * @param[in]     com4_pll  PLL multiplier bits from OV7725_COM4_PLL_*.
 * @return CAM_OK on success, or an error status code on invalid arguments or bus failure.
 */
cam_status_t ov7725_set_clock(ov7725_dev_t *dev, uint8_t clkrc, uint8_t com4_pll);

/**
 * @brief  Enable or disable automatic gain (AGC), white balance (AWB), and exposure (AEC).
 * @param[in,out] dev     Pointer to OV7725 device context.
 * @param[in]     agc_en  True to enable AGC.
 * @param[in]     awb_en  True to enable AWB.
 * @param[in]     aec_en  True to enable AEC.
 * @return CAM_OK on success, or an error status code on bus failure.
 */
cam_status_t ov7725_set_auto_controls(ov7725_dev_t *dev,
                                      bool agc_en,
                                      bool awb_en,
                                      bool aec_en);

/**
 * @brief  Read a single sensor register directly (for tuning and diagnostics).
 * @param[in]  dev      Pointer to OV7725 device context.
 * @param[in]  reg      Register address.
 * @param[out] out_val  Destination pointer for the register value.
 * @return CAM_OK on success, or an error status code on failure.
 */
cam_status_t ov7725_read_reg(ov7725_dev_t *dev, uint8_t reg, uint8_t *out_val);

/**
 * @brief  Write a single sensor register directly (for tuning and diagnostics).
 * @param[in] dev  Pointer to OV7725 device context.
 * @param[in] reg  Register address.
 * @param[in] val  Value to write.
 * @return CAM_OK on success, or an error status code on failure.
 */
cam_status_t ov7725_write_reg(ov7725_dev_t *dev, uint8_t reg, uint8_t val);

#ifdef __cplusplus
}
#endif

#endif /* OV7725_H */