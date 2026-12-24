/**
 * @file    st7735_regs.h
 * @brief   ST7735 / ST7735S command opcodes and register bit definitions.
 * @details Contains system and panel command opcodes, MADCTL orientation/color
 *          order bit masks, COLMOD pixel format encodings, and standard
 *          reset/wake timing delays.
 * @note    Hardware-independent header (pure C, <stdint.h> only).
 */

#ifndef ST7735_REGS_H
#define ST7735_REGS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* -------------------------------------------------------------------------- */
/* System Function Commands                                                   */
/* -------------------------------------------------------------------------- */
#define ST7735_CMD_NOP          0x00U  /**< No operation. */
#define ST7735_CMD_SWRESET      0x01U  /**< Software reset. */
#define ST7735_CMD_RDDID        0x04U  /**< Read display ID. */
#define ST7735_CMD_RDDST        0x09U  /**< Read display status. */
#define ST7735_CMD_RDDPM        0x0AU  /**< Read display power mode. */
#define ST7735_CMD_RDDMADCTL    0x0BU  /**< Read display MADCTL. */
#define ST7735_CMD_RDDCOLMOD    0x0CU  /**< Read display pixel format. */
#define ST7735_CMD_RDDIM        0x0DU  /**< Read display image mode. */
#define ST7735_CMD_RDDSM        0x0EU  /**< Read display signal mode. */
#define ST7735_CMD_SLPIN        0x10U  /**< Sleep in & booster off. */
#define ST7735_CMD_SLPOUT       0x11U  /**< Sleep out & booster on. */
#define ST7735_CMD_PTLON        0x12U  /**< Partial display mode on. */
#define ST7735_CMD_NORON        0x13U  /**< Normal display mode on. */
#define ST7735_CMD_INVOFF       0x20U  /**< Display inversion off. */
#define ST7735_CMD_INVON        0x21U  /**< Display inversion on. */
#define ST7735_CMD_GAMSET       0x26U  /**< Gamma curve select. */
#define ST7735_CMD_DISPOFF      0x28U  /**< Display off. */
#define ST7735_CMD_DISPON       0x29U  /**< Display on. */
#define ST7735_CMD_CASET        0x2AU  /**< Column address set. */
#define ST7735_CMD_RASET        0x2BU  /**< Row address set. */
#define ST7735_CMD_RAMWR        0x2CU  /**< Memory write. */
#define ST7735_CMD_RGBSET       0x2DU  /**< Color setting for 4K/65K/262K. */
#define ST7735_CMD_RAMRD        0x2EU  /**< Memory read. */
#define ST7735_CMD_PTLAR        0x30U  /**< Partial area. */
#define ST7735_CMD_TEOFF        0x34U  /**< Tearing effect line off. */
#define ST7735_CMD_TEON         0x35U  /**< Tearing effect line on. */
#define ST7735_CMD_MADCTL       0x36U  /**< Memory data access control. */
#define ST7735_CMD_IDMOFF       0x38U  /**< Idle mode off. */
#define ST7735_CMD_IDMON        0x39U  /**< Idle mode on. */
#define ST7735_CMD_COLMOD       0x3AU  /**< Interface pixel format. */
#define ST7735_CMD_RDID1        0xDAU  /**< Read ID1 (manufacturer ID). */
#define ST7735_CMD_RDID2        0xDBU  /**< Read ID2 (module/driver version). */
#define ST7735_CMD_RDID3        0xDCU  /**< Read ID3 (module/driver ID). */

/* -------------------------------------------------------------------------- */
/* Panel Function Commands                                                    */
/* -------------------------------------------------------------------------- */
#define ST7735_CMD_FRMCTR1      0xB1U  /**< Frame rate control (normal mode). */
#define ST7735_CMD_FRMCTR2      0xB2U  /**< Frame rate control (idle mode). */
#define ST7735_CMD_FRMCTR3      0xB3U  /**< Frame rate control (partial mode). */
#define ST7735_CMD_INVCTR       0xB4U  /**< Display inversion control. */
#define ST7735_CMD_DISSET5      0xB6U  /**< Display function setting. */
#define ST7735_CMD_PWCTR1       0xC0U  /**< Power control 1. */
#define ST7735_CMD_PWCTR2       0xC1U  /**< Power control 2. */
#define ST7735_CMD_PWCTR3       0xC2U  /**< Power control 3 (normal mode). */
#define ST7735_CMD_PWCTR4       0xC3U  /**< Power control 4 (idle mode). */
#define ST7735_CMD_PWCTR5       0xC4U  /**< Power control 5 (partial mode). */
#define ST7735_CMD_VMCTR1       0xC5U  /**< VCOM control 1. */
#define ST7735_CMD_VMOFCTR      0xC7U  /**< VCOM offset control. */
#define ST7735_CMD_WRID2        0xD1U  /**< LCM version code. */
#define ST7735_CMD_WRID3        0xD2U  /**< Customer project code. */
#define ST7735_CMD_NVCTR1       0xD9U  /**< NVM control status. */
#define ST7735_CMD_NVCTR2       0xDEU  /**< NVM read command. */
#define ST7735_CMD_NVCTR3       0xDFU  /**< NVM write command. */
#define ST7735_CMD_GMCTRP1      0xE0U  /**< Positive gamma correction. */
#define ST7735_CMD_GMCTRN1      0xE1U  /**< Negative gamma correction. */
#define ST7735_CMD_EXTCTRL      0xF0U  /**< Extension command control. */
#define ST7735_CMD_PWCTR6       0xFCU  /**< Power control 6 (partial + idle). */
#define ST7735_CMD_VCOM4L       0xFFU  /**< VCOM 4-level control. */

/* -------------------------------------------------------------------------- */
/* MADCTL (0x36) Bit Masks                                                    */
/* -------------------------------------------------------------------------- */
#define ST7735_MADCTL_MY        0x80U  /**< Row address order. */
#define ST7735_MADCTL_MX        0x40U  /**< Column address order. */
#define ST7735_MADCTL_MV        0x20U  /**< Row/column exchange. */
#define ST7735_MADCTL_ML        0x10U  /**< Vertical refresh order. */
#define ST7735_MADCTL_BGR       0x08U  /**< Color order: 0 = RGB panel, 1 = BGR panel. */
#define ST7735_MADCTL_MH        0x04U  /**< Horizontal refresh order. */

/* -------------------------------------------------------------------------- */
/* COLMOD (0x3A) Interface Pixel Format Values                                */
/* -------------------------------------------------------------------------- */
#define ST7735_COLMOD_RGB444    0x03U  /**< 12-bit/pixel format (RGB444). */
#define ST7735_COLMOD_RGB565    0x05U  /**< 16-bit/pixel format (RGB565). */
#define ST7735_COLMOD_RGB666    0x06U  /**< 18-bit/pixel format (RGB666). */

/* -------------------------------------------------------------------------- */
/* Standard Timing Delays (ms)                                                */
/* -------------------------------------------------------------------------- */
#define ST7735_DELAY_SWRESET_MS 120U   /**< Wait time after software reset (ms). */
#define ST7735_DELAY_SLPOUT_MS  120U   /**< Wait time after exiting sleep mode (ms). */
#define ST7735_DELAY_SHORT_MS   10U    /**< Short stabilization delay (ms). */

#ifdef __cplusplus
}
#endif

#endif /* ST7735_REGS_H */