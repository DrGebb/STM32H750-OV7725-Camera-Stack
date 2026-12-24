/**
 * @file    ov7725.c
 * @brief   Implementation of the OmniVision OV7725 driver over cam_bus_ops_t.
 */

#include "ov7725.h"
#include "ov7725_regs.h"

/** @brief Maximum supported horizontal resolution in pixels. */
#define OV7725_MAX_WIDTH            (640u)
/** @brief Maximum supported vertical resolution in lines. */
#define OV7725_MAX_HEIGHT           (480u)
/** @brief Compute the number of elements in a static array. */
#define OV7725_ARRAY_SIZE(arr)      (sizeof(arr) / sizeof((arr)[0]))

/** @brief Register address/value initialization pair. */
typedef struct {
    uint8_t reg;
    uint8_t val;
} ov7725_reg_pair_t;

/* Baseline OV7725 initialization register table (OmniVision Application Note).
 * No {0x00, 0x00} sentinel is used; length is computed via OV7725_ARRAY_SIZE.
 * Clocking note:
 *   F_int = F_xclk * PLL / ((CLKRC[5:0] + 1) * 2).
 *   With XCLK = 12 MHz, CLKRC = 0x81 ([5:0] = 1), COM4 = PLL_4X -> F_int = 12 MHz. */
static const ov7725_reg_pair_t k_ov7725_default_regs[] = {
    { OV7725_REG_COM12,      0x03u },
    { OV7725_REG_HSTART,     0x22u },
    { OV7725_REG_HSIZE,      0xA4u },
    { OV7725_REG_VSTART,     0x07u },
    { OV7725_REG_VSIZE,      0xF0u },
    { OV7725_REG_HREF,       0x00u },
    { OV7725_REG_HOUTSIZE,   0xA0u },
    { OV7725_REG_VOUTSIZE,   0xF0u },
    { OV7725_REG_EXHCH,      0x00u },
    { OV7725_REG_CLKRC,      0x81u },

    { OV7725_REG_TGT_B,      0x7Fu },
    { OV7725_REG_FIXGAIN,    0x09u },
    { OV7725_REG_AWB_CTRL0,  0xE0u },
    { OV7725_REG_DSP_CTRL1,  0xFFu },
    { OV7725_REG_DSP_CTRL2,  (uint8_t)(0x20u | OV7725_DSP_CTRL2_VDCW_EN  |
                                               OV7725_DSP_CTRL2_HDCW_EN  |
                                               OV7725_DSP_CTRL2_VZOOM_EN |
                                               OV7725_DSP_CTRL2_HZOOM_EN) },
    { OV7725_REG_DSP_CTRL3,  0x00u },
    { OV7725_REG_DSP_CTRL4,  0x00u }, /* Datasheet default (p. 19) is 0x00; bits [6]/[3] (0x48) suppress HREF. */

    { OV7725_REG_COM10,      OV7725_COM10_VSYNC_NEG },
    { OV7725_REG_COM8,       0xF0u },
    { OV7725_REG_COM4,       OV7725_COM4_PLL_4X },
    { OV7725_REG_COM6,       0xC5u },
    { OV7725_REG_COM9,       0x11u },
    { OV7725_REG_BDBASE,     0x7Fu },
    { OV7725_REG_BDSTEP,     0x03u },
    { OV7725_REG_AEW,        0x40u },
    { OV7725_REG_AEB,        0x30u },
    { OV7725_REG_VPT,        0xA1u },
    { OV7725_REG_EXHCL,      0x00u },
    { OV7725_REG_AWB_CTRL3,  0xAAu },
    { OV7725_REG_COM8,       0xFFu },

    { OV7725_REG_EDGE1,      0x05u },
    { OV7725_REG_DNSOFF,     0x01u },
    { OV7725_REG_EDGE2,      0x03u },
    { OV7725_REG_EDGE3,      0x00u },
    { OV7725_REG_MTX1,       0xB0u },
    { OV7725_REG_MTX2,       0x9Du },
    { OV7725_REG_MTX3,       0x13u },
    { OV7725_REG_MTX4,       0x16u },
    { OV7725_REG_MTX5,       0x7Bu },
    { OV7725_REG_MTX6,       0x91u },
    { OV7725_REG_MTX_CTRL,   0x1Eu },
    { OV7725_REG_BRIGHTNESS, 0x08u },
    { OV7725_REG_CONTRAST,   0x20u },
    { OV7725_REG_UVADJ0,     0x81u },
    { OV7725_REG_SDE,        (uint8_t)(OV7725_SDE_CONT_BRIGHT_EN |
                                       OV7725_SDE_SATURATION_EN) },

    { OV7725_REG_GAM1,       0x0Cu },
    { OV7725_REG_GAM2,       0x16u },
    { OV7725_REG_GAM3,       0x2Au },
    { OV7725_REG_GAM4,       0x4Eu },
    { OV7725_REG_GAM5,       0x61u },
    { OV7725_REG_GAM6,       0x6Fu },
    { OV7725_REG_GAM7,       0x7Bu },
    { OV7725_REG_GAM8,       0x86u },
    { OV7725_REG_GAM9,       0x8Eu },
    { OV7725_REG_GAM10,      0x97u },
    { OV7725_REG_GAM11,      0xA4u },
    { OV7725_REG_GAM12,      0xAFu },
    { OV7725_REG_GAM13,      0xC5u },
    { OV7725_REG_GAM14,      0xD7u },
    { OV7725_REG_GAM15,      0xE8u },
    { OV7725_REG_SLOP,       0x20u },

    { OV7725_REG_DM_LNL,     0x00u },
    { OV7725_REG_BDBASE,     0x7Fu },
    { OV7725_REG_BDSTEP,     0x03u },

    { OV7725_REG_LC_RADI,    0x10u },
    { OV7725_REG_LC_COEF,    0x10u },
    { OV7725_REG_LC_COEFB,   0x14u },
    { OV7725_REG_LC_COEFR,   0x17u },
    { OV7725_REG_LC_CTR,     0x01u },

    { OV7725_REG_COM5,       0xF5u },
    { OV7725_REG_COM7,       (uint8_t)(OV7725_COM7_OUT_RGB | OV7725_COM7_RGB_565) }
};

/* -------------------------------------------------------------------------- */
/* Internal helpers                                                           */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Validate that the device context and required bus callbacks are non-NULL.
 * @param[in] dev  Pointer to OV7725 device context.
 * @return true if valid, false otherwise.
 */
static bool dev_is_valid(const ov7725_dev_t *dev)
{
    return (dev != NULL) &&
           (dev->bus != NULL) &&
           (dev->bus->reg_write8 != NULL) &&
           (dev->bus->reg_read8 != NULL);
}

/**
 * @brief Delay for a specified duration in milliseconds via OSAL if available.
 * @param[in] dev  Pointer to OV7725 device context.
 * @param[in] ms   Delay duration in milliseconds.
 */
static void dev_delay_ms(const ov7725_dev_t *dev, uint32_t ms)
{
    if ((dev->osal != NULL) && (dev->osal->delay_ms != NULL)) {
        dev->osal->delay_ms(dev->osal->ctx, ms);
    }
}

/**
 * @brief  Perform a conditional read-modify-write update on a sensor register.
 * @param[in] dev   Pointer to OV7725 device context.
 * @param[in] reg   Register address.
 * @param[in] mask  Bitmask of bits to update.
 * @param[in] val   Desired bit values within mask.
 * @return CAM_OK on success (including no-op), or bus error status.
 */
static cam_status_t reg_rmw(ov7725_dev_t *dev, uint8_t reg, uint8_t mask, uint8_t val)
{
    uint8_t cur = 0u;
    cam_status_t st = ov7725_read_reg(dev, reg, &cur);
    if (st != CAM_OK) {
        return st;
    }

    uint8_t next = (uint8_t)((cur & (uint8_t)(~mask)) | (val & mask));
    if (next == cur) {
        return CAM_OK;
    }
    return ov7725_write_reg(dev, reg, next);
}

/**
 * @brief  Update horizontal mirror and vertical flip bits in COM3 and cache their states.
 * @param[in,out] dev      Pointer to OV7725 device context.
 * @param[in]     hmirror  Horizontal mirror enable state.
 * @param[in]     vflip    Vertical flip enable state.
 * @return CAM_OK on success, or bus error status.
 */
static cam_status_t write_mirror_flip_bits(ov7725_dev_t *dev, bool hmirror, bool vflip)
{
    uint8_t mask = (uint8_t)(OV7725_COM3_HMIRROR | OV7725_COM3_VFLIP);
    uint8_t val  = 0u;
    if (hmirror) {
        val |= OV7725_COM3_HMIRROR;
    }
    if (vflip) {
        val |= OV7725_COM3_VFLIP;
    }

    cam_status_t st = reg_rmw(dev, OV7725_REG_COM3, mask, val);
    if (st == CAM_OK) {
        dev->hmirror = hmirror;
        dev->vflip   = vflip;
    }
    return st;
}

/**
 * @brief  Configure YUV output byte order via {COM3[4], DSP_CTRL3[7]}.
 * @param[in] dev            Pointer to OV7725 device context.
 * @param[in] swap_yuv_com3  Desired COM3[4] (OV7725_COM3_SWAP_YUV) bit state.
 * @param[in] uv_swap_dsp3   Desired DSP_CTRL3[7] (OV7725_DSP_CTRL3_UV_SWAP) bit state.
 * @return CAM_OK on success, or bus error status.
 */
static cam_status_t write_yuv_order(ov7725_dev_t *dev, bool swap_yuv_com3, bool uv_swap_dsp3)
{
    cam_status_t st = reg_rmw(dev,
                              OV7725_REG_COM3,
                              OV7725_COM3_SWAP_YUV,
                              swap_yuv_com3 ? OV7725_COM3_SWAP_YUV : 0u);
    if (st != CAM_OK) {
        return st;
    }
    return reg_rmw(dev,
                   OV7725_REG_DSP_CTRL3,
                   OV7725_DSP_CTRL3_UV_SWAP,
                   uv_swap_dsp3 ? OV7725_DSP_CTRL3_UV_SWAP : 0u);
}

/* -------------------------------------------------------------------------- */
/* Public API                                                                 */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Read a single sensor register.
 * @param[in]  dev      Pointer to OV7725 device context.
 * @param[in]  reg      Register address.
 * @param[out] out_val  Destination pointer for the register value.
 * @return CAM_OK on success, or an error status code on failure.
 */
cam_status_t ov7725_read_reg(ov7725_dev_t *dev, uint8_t reg, uint8_t *out_val)
{
    if (!dev_is_valid(dev) || (out_val == NULL)) {
        return CAM_ERR_INVALID_ARG;
    }
    return dev->bus->reg_read8(dev->bus->ctx, dev->addr7, reg, out_val);
}

/**
 * @brief  Write a single sensor register.
 * @param[in] dev  Pointer to OV7725 device context.
 * @param[in] reg  Register address.
 * @param[in] val  Value to write.
 * @return CAM_OK on success, or an error status code on failure.
 */
cam_status_t ov7725_write_reg(ov7725_dev_t *dev, uint8_t reg, uint8_t val)
{
    if (!dev_is_valid(dev)) {
        return CAM_ERR_INVALID_ARG;
    }
    return dev->bus->reg_write8(dev->bus->ctx, dev->addr7, reg, val);
}

/**
 * @brief Populate default DCMI synchronization parameters matching the baseline OV7725 setup.
 * @param[out] out_sync  Destination synchronization configuration structure.
 */
void ov7725_get_default_sync_cfg(cam_sync_cfg_t *out_sync)
{
    if (out_sync == NULL) {
        return;
    }
    out_sync->pclk_edge        = CAM_PCLK_RISING;
    out_sync->hsync_pol        = CAM_POL_INACTIVE_LOW;   /* HREF LOW during blanking */
    out_sync->vsync_pol        = CAM_POL_INACTIVE_LOW;   /* COM10_VSYNC_NEG */
    out_sync->bus_width_bits   = 8u;
    out_sync->byte_skip_enable = false;
    out_sync->byte_skip_start  = 0u;
    out_sync->line_skip_enable = false;
    out_sync->line_skip_start  = 0u;
}

/**
 * @brief  Initialize the OV7725 device context without accessing the SCCB bus.
 * @param[out] dev    Pointer to OV7725 device context.
 * @param[in]  bus    Bus operations table.
 * @param[in]  osal   Optional OSAL delay interface.
 * @param[in]  addr7  7-bit SCCB address (0 selects OV7725_SCCB_ADDR_7BIT).
 * @return CAM_OK on success, or CAM_ERR_INVALID_ARG on invalid arguments.
 */
cam_status_t ov7725_init_ctx(ov7725_dev_t *dev,
                             const cam_bus_ops_t *bus,
                             const cam_osal_ops_t *osal,
                             uint8_t addr7)
{
    if ((dev == NULL) || (bus == NULL) ||
        (bus->reg_read8 == NULL) || (bus->reg_write8 == NULL)) {
        return CAM_ERR_INVALID_ARG;
    }

    dev->bus          = bus;
    dev->osal         = osal;
    dev->addr7        = (addr7 == 0u) ? OV7725_SCCB_ADDR_7BIT : addr7;
    dev->width        = 0u;
    dev->height       = 0u;
    dev->pixfmt       = CAM_PIXFMT_INVALID;
    dev->hmirror      = false;
    dev->vflip        = false;
    dev->test_pattern = false;
    dev->clkrc        = 0x81u;
    dev->com4_pll     = OV7725_COM4_PLL_4X;
    dev->initialized  = false;

    return CAM_OK;
}

/**
 * @brief  Read and validate sensor manufacturer and product/revision identifiers.
 * @param[in]  dev           Pointer to OV7725 device context.
 * @param[out] out_manuf_id  Optional destination pointer for MIDH:MIDL.
 * @param[out] out_dev_id    Optional destination pointer for PID:VER.
 * @return CAM_OK on match, CAM_ERR_DEVICE_ID on mismatch, or bus error status.
 */
cam_status_t ov7725_probe(ov7725_dev_t *dev,
                          uint16_t *out_manuf_id,
                          uint16_t *out_dev_id)
{
    if (!dev_is_valid(dev)) {
        return CAM_ERR_INVALID_ARG;
    }

    uint8_t midh = 0u;
    uint8_t midl = 0u;
    uint8_t pid  = 0u;
    uint8_t ver  = 0u;

    cam_status_t st = ov7725_read_reg(dev, OV7725_REG_MIDH, &midh);
    if (st != CAM_OK) {
        return st;
    }
    st = ov7725_read_reg(dev, OV7725_REG_MIDL, &midl);
    if (st != CAM_OK) {
        return st;
    }
    st = ov7725_read_reg(dev, OV7725_REG_PID, &pid);
    if (st != CAM_OK) {
        return st;
    }
    st = ov7725_read_reg(dev, OV7725_REG_VER, &ver);
    if (st != CAM_OK) {
        return st;
    }

    uint16_t manuf_id = (uint16_t)(((uint16_t)midh << 8) | midl);
    uint16_t dev_id   = (uint16_t)(((uint16_t)pid  << 8) | ver);

    if (out_manuf_id != NULL) {
        *out_manuf_id = manuf_id;
    }
    if (out_dev_id != NULL) {
        *out_dev_id = dev_id;
    }

    if ((manuf_id != OV7725_MANUF_ID_EXPECTED) ||
        (dev_id < OV7725_DEV_ID_MIN) ||
        (dev_id > OV7725_DEV_ID_MAX)) {
        return CAM_ERR_DEVICE_ID;
    }

    return CAM_OK;
}

/**
 * @brief  Reset the sensor (hardware pins if present, then software reset) and load default registers.
 * @param[in,out] dev  Pointer to OV7725 device context.
 * @return CAM_OK on success, or an error status code on bus failure.
 */
cam_status_t ov7725_reset(ov7725_dev_t *dev)
{
    if (!dev_is_valid(dev)) {
        return CAM_ERR_INVALID_ARG;
    }

    if (dev->bus->set_pwdn != NULL) {
        dev->bus->set_pwdn(dev->bus->ctx, false);
        dev_delay_ms(dev, 5u);
    }

    if (dev->bus->set_reset != NULL) {
        dev->bus->set_reset(dev->bus->ctx, true);
        dev_delay_ms(dev, 5u);
        dev->bus->set_reset(dev->bus->ctx, false);
        dev_delay_ms(dev, 10u);
    }

    cam_status_t st = ov7725_write_reg(dev, OV7725_REG_COM7, OV7725_COM7_RESET);
    if (st != CAM_OK) {
        return st;
    }
    dev_delay_ms(dev, 5u);

    for (size_t i = 0u; i < OV7725_ARRAY_SIZE(k_ov7725_default_regs); i++) {
        st = ov7725_write_reg(dev,
                              k_ov7725_default_regs[i].reg,
                              k_ov7725_default_regs[i].val);
        if (st != CAM_OK) {
            return st;
        }
    }

    dev_delay_ms(dev, 300u);

    dev->width        = OV7725_MAX_WIDTH;
    dev->height       = OV7725_MAX_HEIGHT;
    dev->pixfmt       = CAM_PIXFMT_RGB565_BE;
    dev->hmirror      = false;
    dev->vflip        = false;
    dev->test_pattern = false;
    dev->clkrc        = 0x81u;
    dev->com4_pll     = OV7725_COM4_PLL_4X;
    dev->initialized  = true;

    return CAM_OK;
}

/**
 * @brief  Configure the sensor output pixel format and return matching DCMI sync parameters.
 * @param[in,out] dev       Pointer to OV7725 device context.
 * @param[in]     fmt       Target pixel format.
 * @param[out]    out_sync  Optional destination pointer for updated synchronization settings.
 * @return CAM_OK on success, CAM_ERR_NOT_SUPPORTED if unsupported, or bus error status.
 */
cam_status_t ov7725_set_pixformat(ov7725_dev_t *dev,
                                  cam_pixfmt_t fmt,
                                  cam_sync_cfg_t *out_sync)
{
    if (!dev_is_valid(dev)) {
        return CAM_ERR_INVALID_ARG;
    }

    cam_sync_cfg_t sync;
    ov7725_get_default_sync_cfg(&sync);

    uint8_t com7_fmt = 0u;
    uint8_t dsp4_out = 0u;
    bool set_yuv_ord = false;
    bool com3_swap   = false;

    switch (fmt) {
    case CAM_PIXFMT_RGB565_BE:
        com7_fmt = (uint8_t)(OV7725_COM7_OUT_RGB | OV7725_COM7_RGB_565);
        dsp4_out = OV7725_DSP_CTRL4_YUV_RGB;
        break;

    case CAM_PIXFMT_YUV422_YUYV:
        com7_fmt    = OV7725_COM7_OUT_YUV;
        dsp4_out    = OV7725_DSP_CTRL4_YUV_RGB;
        set_yuv_ord = true;
        com3_swap   = false;
        break;

    case CAM_PIXFMT_YUV422_UYVY:
        com7_fmt    = OV7725_COM7_OUT_YUV;
        dsp4_out    = OV7725_DSP_CTRL4_YUV_RGB;
        set_yuv_ord = true;
        com3_swap   = true;
        break;

    case CAM_PIXFMT_GRAY8:
        /* Output YUYV (Y on even bytes) and discard odd bytes in hardware via DCMI byte skip. */
        com7_fmt              = OV7725_COM7_OUT_YUV;
        dsp4_out              = OV7725_DSP_CTRL4_YUV_RGB;
        set_yuv_ord           = true;
        com3_swap             = false;
        sync.byte_skip_enable = true;
        sync.byte_skip_start  = 0u;
        break;

    case CAM_PIXFMT_BAYER_RAW8:
        com7_fmt = OV7725_COM7_OUT_P_BAYER;
        dsp4_out = OV7725_DSP_CTRL4_RAW8;
        break;

    default:
        return CAM_ERR_NOT_SUPPORTED;
    }

    cam_status_t st = reg_rmw(dev, OV7725_REG_DSP_CTRL4, OV7725_DSP_CTRL4_OUT_MASK, dsp4_out);
    if (st != CAM_OK) {
        return st;
    }

    if (set_yuv_ord) {
        st = write_yuv_order(dev, com3_swap, false);
        if (st != CAM_OK) {
            return st;
        }
    }

    st = reg_rmw(dev, OV7725_REG_COM7, OV7725_COM7_FMT_MASK, com7_fmt);
    if (st != CAM_OK) {
        return st;
    }

    dev->pixfmt = fmt;
    if (out_sync != NULL) {
        *out_sync = sync;
    }

    return CAM_OK;
}

/**
 * @brief  Configure output resolution and select QVGA or VGA sensor timing window.
 * @param[in,out] dev     Pointer to OV7725 device context.
 * @param[in]     width   Output width in pixels (1..640).
 * @param[in]     height  Output height in lines (1..480).
 * @return CAM_OK on success, or an error status code on invalid dimensions or bus failure.
 */
cam_status_t ov7725_set_framesize(ov7725_dev_t *dev,
                                  uint16_t width,
                                  uint16_t height)
{
    if (!dev_is_valid(dev)) {
        return CAM_ERR_INVALID_ARG;
    }
    if ((width == 0u) || (height == 0u) ||
        (width > OV7725_MAX_WIDTH) || (height > OV7725_MAX_HEIGHT)) {
        return CAM_ERR_INVALID_ARG;
    }

    uint8_t com3 = 0u;
    cam_status_t st = ov7725_read_reg(dev, OV7725_REG_COM3, &com3);
    if (st != CAM_OK) {
        return st;
    }
    uint8_t vflip = ((com3 & OV7725_COM3_VFLIP) != 0u) ? 1u : 0u;

    /* Output size: HOUTSIZE = width >> 2, VOUTSIZE = height >> 1, LSBs in EXHCH[2:0]. */
    st = ov7725_write_reg(dev, OV7725_REG_HOUTSIZE, (uint8_t)(width >> 2));
    if (st != CAM_OK) {
        return st;
    }
    st = ov7725_write_reg(dev, OV7725_REG_VOUTSIZE, (uint8_t)(height >> 1));
    if (st != CAM_OK) {
        return st;
    }

    uint8_t exhch_lsb = (uint8_t)((width & 0x03u) | ((height & 0x01u) << 2));
    st = reg_rmw(dev, OV7725_REG_EXHCH, 0x07u, exhch_lsb);
    if (st != CAM_OK) {
        return st;
    }

    st = reg_rmw(dev,
                 OV7725_REG_HREF,
                 OV7725_HREF_VFLIP_ALIGN,
                 (vflip != 0u) ? OV7725_HREF_VFLIP_ALIGN : 0u);
    if (st != CAM_OK) {
        return st;
    }

    if ((width <= 320u) && (height <= 240u)) {
        st = reg_rmw(dev, OV7725_REG_COM7, OV7725_COM7_RES_MASK, OV7725_COM7_RES_QVGA);
        if (st != CAM_OK) {
            return st;
        }
        st = ov7725_write_reg(dev, OV7725_REG_HSTART, 0x3Fu);
        if (st != CAM_OK) {
            return st;
        }
        st = ov7725_write_reg(dev, OV7725_REG_HSIZE, 0x50u);
        if (st != CAM_OK) {
            return st;
        }
        st = ov7725_write_reg(dev, OV7725_REG_VSTART, (uint8_t)(0x03u - vflip));
        if (st != CAM_OK) {
            return st;
        }
        st = ov7725_write_reg(dev, OV7725_REG_VSIZE, 0x78u);
        if (st != CAM_OK) {
            return st;
        }
        st = ov7725_write_reg(dev, OV7725_REG_DSPAUTO, 0xFFu);
        if (st != CAM_OK) {
            return st;
        }
    } else {
        st = reg_rmw(dev, OV7725_REG_COM7, OV7725_COM7_RES_MASK, OV7725_COM7_RES_VGA);
        if (st != CAM_OK) {
            return st;
        }
        st = ov7725_write_reg(dev, OV7725_REG_HSTART, 0x23u);
        if (st != CAM_OK) {
            return st;
        }
        st = ov7725_write_reg(dev, OV7725_REG_HSIZE, 0xA0u);
        if (st != CAM_OK) {
            return st;
        }
        st = ov7725_write_reg(dev, OV7725_REG_VSTART, (uint8_t)(0x07u - vflip));
        if (st != CAM_OK) {
            return st;
        }
        st = ov7725_write_reg(dev, OV7725_REG_VSIZE, 0xF0u);
        if (st != CAM_OK) {
            return st;
        }
        st = ov7725_write_reg(dev, OV7725_REG_DSPAUTO, 0xF3u);
        if (st != CAM_OK) {
            return st;
        }
        st = ov7725_write_reg(dev, OV7725_REG_SCAL0, 0x00u);
        if (st != CAM_OK) {
            return st;
        }
        st = ov7725_write_reg(dev, OV7725_REG_SCAL1, 0x40u);
        if (st != CAM_OK) {
            return st;
        }
        st = ov7725_write_reg(dev, OV7725_REG_SCAL2, 0x40u);
        if (st != CAM_OK) {
            return st;
        }
    }

    dev->width  = width;
    dev->height = height;

    return CAM_OK;
}

/**
 * @brief  Configure horizontal mirror and vertical flip settings, realigning VSTART/HREF if vflip changes.
 * @param[in,out] dev      Pointer to OV7725 device context.
 * @param[in]     hmirror  Horizontal mirror enable state.
 * @param[in]     vflip    Vertical flip enable state.
 * @return CAM_OK on success, or bus error status.
 */
cam_status_t ov7725_set_mirror_flip(ov7725_dev_t *dev, bool hmirror, bool vflip)
{
    if (!dev_is_valid(dev)) {
        return CAM_ERR_INVALID_ARG;
    }

    bool prev_vflip = dev->vflip;
    cam_status_t st = write_mirror_flip_bits(dev, hmirror, vflip);
    if (st != CAM_OK) {
        return st;
    }

    /* Update VSTART/HREF alignment only if a frame size is active and vflip changed. */
    if ((vflip != prev_vflip) && (dev->width > 0u) && (dev->height > 0u)) {
        st = ov7725_set_framesize(dev, dev->width, dev->height);
    }

    return st;
}

/**
 * @brief  Enable or disable the DSP color bar test pattern generator.
 * @param[in,out] dev     Pointer to OV7725 device context.
 * @param[in]     enable  True to enable, false to disable.
 * @return CAM_OK on success, or bus error status.
 */
cam_status_t ov7725_set_test_pattern(ov7725_dev_t *dev, bool enable)
{
    if (!dev_is_valid(dev)) {
        return CAM_ERR_INVALID_ARG;
    }

    cam_status_t st = reg_rmw(dev,
                              OV7725_REG_DSP_CTRL3,
                              OV7725_DSP_CTRL3_CBAR_EN,
                              enable ? OV7725_DSP_CTRL3_CBAR_EN : 0u);
    if (st == CAM_OK) {
        dev->test_pattern = enable;
    }
    return st;
}

/**
 * @brief  Enter or exit standby mode via hardware PWDN or COM2 soft sleep fallback.
 * @param[in,out] dev     Pointer to OV7725 device context.
 * @param[in]     enable  True to enter standby, false to wake.
 * @return CAM_OK on success, or bus error status.
 */
cam_status_t ov7725_set_standby(ov7725_dev_t *dev, bool enable)
{
    if (!dev_is_valid(dev)) {
        return CAM_ERR_INVALID_ARG;
    }

    if (dev->bus->set_pwdn != NULL) {
        dev->bus->set_pwdn(dev->bus->ctx, enable);
        if (!enable) {
            dev_delay_ms(dev, 5u);
        }
        return CAM_OK;
    }

    return reg_rmw(dev,
                   OV7725_REG_COM2,
                   OV7725_COM2_SOFT_SLEEP,
                   enable ? OV7725_COM2_SOFT_SLEEP : 0u);
}

/**
 * @brief  Program CLKRC prescaler and COM4 PLL multiplier registers.
 * @param[in,out] dev       Pointer to OV7725 device context.
 * @param[in]     clkrc     CLKRC register value (0x11).
 * @param[in]     com4_pll  PLL multiplier bits masked by OV7725_COM4_PLL_MASK.
 * @return CAM_OK on success, or an error status code on invalid arguments or bus failure.
 */
cam_status_t ov7725_set_clock(ov7725_dev_t *dev, uint8_t clkrc, uint8_t com4_pll)
{
    if (!dev_is_valid(dev)) {
        return CAM_ERR_INVALID_ARG;
    }
    if ((com4_pll & (uint8_t)(~OV7725_COM4_PLL_MASK)) != 0u) {
        return CAM_ERR_INVALID_ARG;
    }

    cam_status_t st = ov7725_write_reg(dev, OV7725_REG_CLKRC, clkrc);
    if (st != CAM_OK) {
        return st;
    }
    st = reg_rmw(dev, OV7725_REG_COM4, OV7725_COM4_PLL_MASK, com4_pll);
    if (st != CAM_OK) {
        return st;
    }

    dev->clkrc    = clkrc;
    dev->com4_pll = com4_pll;

    return CAM_OK;
}

/**
 * @brief  Configure AGC, AWB, and AEC enable bits in COM8.
 * @param[in,out] dev     Pointer to OV7725 device context.
 * @param[in]     agc_en  True to enable AGC.
 * @param[in]     awb_en  True to enable AWB.
 * @param[in]     aec_en  True to enable AEC.
 * @return CAM_OK on success, or bus error status.
 */
cam_status_t ov7725_set_auto_controls(ov7725_dev_t *dev,
                                      bool agc_en,
                                      bool awb_en,
                                      bool aec_en)
{
    if (!dev_is_valid(dev)) {
        return CAM_ERR_INVALID_ARG;
    }

    uint8_t mask = (uint8_t)(OV7725_COM8_AGC_EN | OV7725_COM8_AWB_EN | OV7725_COM8_AEC_EN);
    uint8_t val  = 0u;
    if (agc_en) {
        val |= OV7725_COM8_AGC_EN;
    }
    if (awb_en) {
        val |= OV7725_COM8_AWB_EN;
    }
    if (aec_en) {
        val |= OV7725_COM8_AEC_EN;
    }

    return reg_rmw(dev, OV7725_REG_COM8, mask, val);
}

/**
 * @brief  Apply a complete camera configuration and wait for register stabilization.
 * @param[in,out] dev       Pointer to OV7725 device context.
 * @param[in]     cfg       Requested camera configuration.
 * @param[out]    out_sync  Optional destination pointer for output synchronization settings.
 * @return CAM_OK on success, or an error status code on invalid arguments or bus failure.
 */
cam_status_t ov7725_apply_config(ov7725_dev_t *dev,
                                 const cam_config_t *cfg,
                                 cam_sync_cfg_t *out_sync)
{
    if (!dev_is_valid(dev) || (cfg == NULL)) {
        return CAM_ERR_INVALID_ARG;
    }
    if ((cfg->width == 0u) || (cfg->height == 0u) ||
        (cfg->width > OV7725_MAX_WIDTH) || (cfg->height > OV7725_MAX_HEIGHT)) {
        return CAM_ERR_INVALID_ARG;
    }

    cam_status_t st = ov7725_set_pixformat(dev, cfg->pixfmt, out_sync);
    if (st != CAM_OK) {
        return st;
    }

    /* Apply mirror/flip prior to set_framesize to avoid configuring the window twice. */
    st = write_mirror_flip_bits(dev, cfg->hmirror, cfg->vflip);
    if (st != CAM_OK) {
        return st;
    }

    st = ov7725_set_framesize(dev, cfg->width, cfg->height);
    if (st != CAM_OK) {
        return st;
    }

    st = ov7725_set_test_pattern(dev, cfg->test_pattern);
    if (st == CAM_OK) {
        /* Per OV7725 Datasheet (Table 5, t_S:REG): allow ~10 frames for register settling. */
        dev_delay_ms(dev, 150u);
    }
    return st;}

/* -------------------------------------------------------------------------- */
/* Adapters for the abstract cam_sensor_ops_t interface                       */
/* -------------------------------------------------------------------------- */

/** @brief vtable adapter forwarding probe() to ov7725_probe(). */
static cam_status_t sensor_probe_cb(void *ctx, uint16_t *out_mid, uint16_t *out_did)
{
    return ov7725_probe((ov7725_dev_t *)ctx, out_mid, out_did);
}

/** @brief vtable adapter forwarding reset() to ov7725_reset(). */
static cam_status_t sensor_reset_cb(void *ctx)
{
    return ov7725_reset((ov7725_dev_t *)ctx);
}

/** @brief vtable adapter forwarding apply_config() to ov7725_apply_config(). */
static cam_status_t sensor_apply_cfg_cb(void *ctx,
                                        const cam_config_t *cfg,
                                        cam_sync_cfg_t *out_sync)
{
    return ov7725_apply_config((ov7725_dev_t *)ctx, cfg, out_sync);
}

/** @brief vtable adapter forwarding set_mirror_flip() to ov7725_set_mirror_flip(). */
static cam_status_t sensor_mirror_flip_cb(void *ctx, bool hmirror, bool vflip)
{
    return ov7725_set_mirror_flip((ov7725_dev_t *)ctx, hmirror, vflip);
}

/** @brief vtable adapter forwarding set_test_pattern() to ov7725_set_test_pattern(). */
static cam_status_t sensor_test_pattern_cb(void *ctx, bool enable)
{
    return ov7725_set_test_pattern((ov7725_dev_t *)ctx, enable);
}

/** @brief vtable adapter forwarding set_standby() to ov7725_set_standby(). */
static cam_status_t sensor_standby_cb(void *ctx, bool enable)
{
    return ov7725_set_standby((ov7725_dev_t *)ctx, enable);
}

/**
 * @brief  Bind an OV7725 device context to a cam_sensor_ops_t vtable.
 * @param[in]  dev      Pointer to OV7725 device context.
 * @param[out] out_ops  Destination sensor operations table.
 * @return CAM_OK on success, or CAM_ERR_INVALID_ARG on NULL pointers.
 */
cam_status_t ov7725_bind_sensor_ops(ov7725_dev_t *dev, cam_sensor_ops_t *out_ops)
{
    if ((dev == NULL) || (out_ops == NULL)) {
        return CAM_ERR_INVALID_ARG;
    }

    out_ops->ctx              = dev;
    out_ops->probe            = sensor_probe_cb;
    out_ops->reset            = sensor_reset_cb;
    out_ops->apply_config     = sensor_apply_cfg_cb;
    out_ops->set_mirror_flip  = sensor_mirror_flip_cb;
    out_ops->set_test_pattern = sensor_test_pattern_cb;
    out_ops->set_standby      = sensor_standby_cb;

    return CAM_OK;
}