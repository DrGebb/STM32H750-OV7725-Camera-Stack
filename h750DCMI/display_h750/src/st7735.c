/**
 * @file    st7735.c
 * @brief   Hardware-independent ST7735/ST7735S TFT display driver.
 * @details Implements panel initialization sequences, built-in WeAct 0.96"
 *          configuration presets, rotation/GRAM window management, power and
 *          backlight control, and chunked RGB565 streaming primitives.
 */

#include "st7735.h"
#include "st7735_regs.h"

/* -------------------------------------------------------------------------- */
/* Internal Constants                                                         */
/* -------------------------------------------------------------------------- */

#ifndef ST7735_CHUNK_PIXELS
#define ST7735_CHUNK_PIXELS     128U  /**< Stack buffer size in RGB565 pixels per transfer chunk (256 bytes). */
#endif

/**
 * @brief  Descriptor entry for a register initialization command and payload.
 */
typedef struct
{
    uint8_t        cmd;   /**< ST7735 command opcode byte. */
    uint8_t        len;   /**< Number of parameter bytes in @ref data. */
    const uint8_t *data;  /**< Pointer to parameter byte array. */
} st7735_init_cmd_t;

/* -------------------------------------------------------------------------- */
/* Built-in Panel Presets (WeAct 0.96" 80x160)                                */
/* -------------------------------------------------------------------------- */

/** @brief Preset configuration for WeAct 0.96" 80x160 HannStar IPS panel (BGR, inverted). */
const st7735_cfg_t st7735_cfg_weact_096_hannstar =
{
    .native_width       = 80U,
    .native_height      = 160U,
    .x_offset_portrait  = 26U,
    .y_offset_portrait  = 1U,
    .x_offset_landscape = 1U,
    .y_offset_landscape = 26U,
    .rotation           = ST7735_ROT_LANDSCAPE_180,
    .bgr                = true,
    .invert_colors      = true
};

/** @brief Preset configuration for WeAct 0.96" 80x160 BOE panel (RGB, non-inverted). */
const st7735_cfg_t st7735_cfg_weact_096_boe =
{
    .native_width       = 80U,
    .native_height      = 160U,
    .x_offset_portrait  = 24U,
    .y_offset_portrait  = 0U,
    .x_offset_landscape = 0U,   /* Fixes Xpos+=1 typo from WeAct reference */
    .y_offset_landscape = 24U,
    .rotation           = ST7735_ROT_LANDSCAPE_180,
    .bgr                = false,
    .invert_colors      = false
};

/* -------------------------------------------------------------------------- */
/* Initialization Tables (derived from WeAct reference driver)                */
/* -------------------------------------------------------------------------- */

/** @brief Base MADCTL (0x36) bit masks indexed by @ref st7735_rotation_t. */
static const uint8_t s_madctl_table[4] =
{
    (uint8_t)(ST7735_MADCTL_MY | ST7735_MADCTL_MX),  /* PORTRAIT      (0xC0) */
    (uint8_t)(0x00U),                                /* PORTRAIT_180  (0x00) */
    (uint8_t)(ST7735_MADCTL_MX | ST7735_MADCTL_MV),  /* LANDSCAPE     (0x60) */
    (uint8_t)(ST7735_MADCTL_MY | ST7735_MADCTL_MV)   /* LANDSCAPE_180 (0xA0) */
};

static const uint8_t s_frmctr1[] = { 0x01U, 0x2CU, 0x2DU }; /**< FRMCTR1 parameters (normal mode). */
static const uint8_t s_frmctr2[] = { 0x01U, 0x2CU, 0x2DU }; /**< FRMCTR2 parameters (idle mode). */
static const uint8_t s_frmctr3[] = { 0x01U, 0x2CU, 0x2DU, 0x01U, 0x2CU, 0x2DU }; /**< FRMCTR3 parameters (partial mode). */
static const uint8_t s_invctr[]  = { 0x07U }; /**< INVCTR parameters (display inversion control). */
static const uint8_t s_pwctr1[]  = { 0xA2U, 0x02U, 0x84U }; /**< PWCTR1 parameters. */
static const uint8_t s_pwctr2[]  = { 0xC5U }; /**< PWCTR2 parameters. */
static const uint8_t s_pwctr3[]  = { 0x0AU, 0x00U }; /**< PWCTR3 parameters (normal mode). */
static const uint8_t s_pwctr4[]  = { 0x8AU, 0x2AU }; /**< PWCTR4 parameters (idle mode). */
static const uint8_t s_pwctr5[]  = { 0x8AU, 0xEEU }; /**< PWCTR5 parameters (partial mode). */
static const uint8_t s_vmctr1[]  = { 0x0EU }; /**< VMCTR1 parameters (VCOM control 1). */
static const uint8_t s_colmod[]  = { ST7735_COLMOD_RGB565 }; /**< COLMOD parameter (16-bit RGB565). */
/** @brief GMCTRP1 positive gamma correction curve parameters. */
static const uint8_t s_gmctrp1[] =
{
    0x02U, 0x1CU, 0x07U, 0x12U, 0x37U, 0x32U, 0x29U, 0x2DU,
    0x29U, 0x25U, 0x2BU, 0x39U, 0x00U, 0x01U, 0x03U, 0x10U
};
/** @brief GMCTRN1 negative gamma correction curve parameters. */
static const uint8_t s_gmctrn1[] =
{
    0x03U, 0x1DU, 0x07U, 0x06U, 0x2EU, 0x2CU, 0x29U, 0x2DU,
    0x2EU, 0x2EU, 0x37U, 0x3FU, 0x00U, 0x00U, 0x02U, 0x10U
};

/** @brief Ordered register initialization sequence executed during st7735_init(). */
static const st7735_init_cmd_t s_init_seq[] =
{
    { ST7735_CMD_FRMCTR1, (uint8_t)sizeof(s_frmctr1), s_frmctr1 },
    { ST7735_CMD_FRMCTR2, (uint8_t)sizeof(s_frmctr2), s_frmctr2 },
    { ST7735_CMD_FRMCTR3, (uint8_t)sizeof(s_frmctr3), s_frmctr3 },
    { ST7735_CMD_INVCTR,  (uint8_t)sizeof(s_invctr),  s_invctr  },
    { ST7735_CMD_PWCTR1,  (uint8_t)sizeof(s_pwctr1),  s_pwctr1  },
    { ST7735_CMD_PWCTR2,  (uint8_t)sizeof(s_pwctr2),  s_pwctr2  },
    { ST7735_CMD_PWCTR3,  (uint8_t)sizeof(s_pwctr3),  s_pwctr3  },
    { ST7735_CMD_PWCTR4,  (uint8_t)sizeof(s_pwctr4),  s_pwctr4  },
    { ST7735_CMD_PWCTR5,  (uint8_t)sizeof(s_pwctr5),  s_pwctr5  },
    { ST7735_CMD_VMCTR1,  (uint8_t)sizeof(s_vmctr1),  s_vmctr1  },
    { ST7735_CMD_COLMOD,  (uint8_t)sizeof(s_colmod),  s_colmod  },
    { ST7735_CMD_GMCTRP1, (uint8_t)sizeof(s_gmctrp1), s_gmctrp1 },
    { ST7735_CMD_GMCTRN1, (uint8_t)sizeof(s_gmctrn1), s_gmctrn1 }
};

/* -------------------------------------------------------------------------- */
/* Private Helpers                                                            */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Validate that the driver instance pointer is non-NULL and initialized.
 * @param[in]  dev  Pointer to the ST7735 device instance.
 * @return @ref ST7735_OK if ready, @ref ST7735_ERR_NULL if @p dev is NULL,
 *         or @ref ST7735_ERR_NOT_INIT if the instance is not initialized.
 */
static st7735_status_t check_ready(const st7735_t *dev)
{
    if (dev == NULL)
    {
        return ST7735_ERR_NULL;
    }
    if (!dev->is_initialized)
    {
        return ST7735_ERR_NOT_INIT;
    }
    return ST7735_OK;
}

/**
 * @brief  Send a command byte followed by optional parameter data bytes.
 * @param[in]  dev     Pointer to the ST7735 device instance.
 * @param[in]  cmd     Command opcode byte.
 * @param[in]  params  Optional parameter buffer (may be NULL when @p len is 0).
 * @param[in]  len     Number of parameter bytes to transmit.
 * @return @ref ST7735_OK on success, or @ref ST7735_ERR_IO if a platform
 *         callback returns a non-zero status.
 */
static st7735_status_t write_cmd_params(const st7735_t *dev,
                                        uint8_t cmd,
                                        const uint8_t *params,
                                        size_t len)
{
    if (dev->io.write_cmd(dev->io.ctx, cmd) != 0)
    {
        return ST7735_ERR_IO;
    }
    if ((params != NULL) && (len > 0U))
    {
        if (dev->io.write_data(dev->io.ctx, params, len) != 0)
        {
            return ST7735_ERR_IO;
        }
    }
    return ST7735_OK;
}

/**
 * @brief  Validate bounds and program CASET, RASET, and RAMWR for a region.
 * @details Adds the active GRAM offsets (`dev->x_offset`, `dev->y_offset`)
 *          before transmitting column and row ranges.
 * @param[in]  dev  Pointer to the ST7735 device instance.
 * @param[in]  x    X coordinate of the top-left corner in pixels.
 * @param[in]  y    Y coordinate of the top-left corner in pixels.
 * @param[in]  w    Window width in pixels (must be > 0).
 * @param[in]  h    Window height in pixels (must be > 0).
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_PARAM if @p w or @p h is 0,
 *         @ref ST7735_ERR_OUT_OF_RANGE if the region exceeds display bounds,
 *         or @ref ST7735_ERR_IO on transport failure.
 */
static st7735_status_t write_window(const st7735_t *dev,
                                    uint16_t x, uint16_t y,
                                    uint16_t w, uint16_t h)
{
    st7735_status_t st;
    uint32_t x0;
    uint32_t x1;
    uint32_t y0;
    uint32_t y1;
    uint8_t  buf[4];

    if ((w == 0U) || (h == 0U))
    {
        return ST7735_ERR_PARAM;
    }
    if ((x >= dev->width) || (y >= dev->height) ||
        (w > (uint16_t)(dev->width - x)) || (h > (uint16_t)(dev->height - y)))
    {
        return ST7735_ERR_OUT_OF_RANGE;
    }

    x0 = (uint32_t)x + (uint32_t)dev->x_offset;
    x1 = x0 + (uint32_t)w - 1U;
    y0 = (uint32_t)y + (uint32_t)dev->y_offset;
    y1 = y0 + (uint32_t)h - 1U;

    buf[0] = (uint8_t)(x0 >> 8U);
    buf[1] = (uint8_t)(x0 & 0xFFU);
    buf[2] = (uint8_t)(x1 >> 8U);
    buf[3] = (uint8_t)(x1 & 0xFFU);
    st = write_cmd_params(dev, ST7735_CMD_CASET, buf, sizeof(buf));
    if (st != ST7735_OK)
    {
        return st;
    }

    buf[0] = (uint8_t)(y0 >> 8U);
    buf[1] = (uint8_t)(y0 & 0xFFU);
    buf[2] = (uint8_t)(y1 >> 8U);
    buf[3] = (uint8_t)(y1 & 0xFFU);
    st = write_cmd_params(dev, ST7735_CMD_RASET, buf, sizeof(buf));
    if (st != ST7735_OK)
    {
        return st;
    }

    return write_cmd_params(dev, ST7735_CMD_RAMWR, NULL, 0U);
}

/**
 * @brief  Update logical dimensions, GRAM offsets, MADCTL, and full-screen window.
 * @param[in,out]  dev       Pointer to the ST7735 device instance.
 * @param[in]      rotation  Target logical orientation.
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_PARAM for an invalid
 *         rotation value, or a propagated error from command/window writes.
 */
static st7735_status_t apply_rotation(st7735_t *dev, st7735_rotation_t rotation)
{
    uint8_t madctl;

    if ((uint32_t)rotation > (uint32_t)ST7735_ROT_LANDSCAPE_180)
    {
        return ST7735_ERR_PARAM;
    }

    if ((rotation == ST7735_ROT_PORTRAIT) ||
        (rotation == ST7735_ROT_PORTRAIT_180))
    {
        dev->width    = dev->cfg.native_width;
        dev->height   = dev->cfg.native_height;
        dev->x_offset = dev->cfg.x_offset_portrait;
        dev->y_offset = dev->cfg.y_offset_portrait;
    }
    else
    {
        dev->width    = dev->cfg.native_height;
        dev->height   = dev->cfg.native_width;
        dev->x_offset = dev->cfg.x_offset_landscape;
        dev->y_offset = dev->cfg.y_offset_landscape;
    }

    dev->cfg.rotation = rotation;
    madctl = s_madctl_table[(uint32_t)rotation];
    if (dev->cfg.bgr)
    {
        madctl |= ST7735_MADCTL_BGR;
    }

    st7735_status_t st = write_cmd_params(dev, ST7735_CMD_MADCTL, &madctl, 1U);
    if (st != ST7735_OK)
    {
        return st;
    }

    return write_window(dev, 0U, 0U, dev->width, dev->height);
}

/**
 * @brief  Stream a repeated RGB565 color value into the currently open window.
 * @details Uses the optional @ref st7735_io_t::fill_color callback when
 *          provided; otherwise falls back to chunked big-endian `write_data()`
 *          transfers using a stack buffer of @ref ST7735_CHUNK_PIXELS pixels.
 * @param[in]  dev          Pointer to the ST7735 device instance.
 * @param[in]  color        Solid color in host-endian RGB565 format.
 * @param[in]  pixel_count  Number of pixels to stream.
 * @return @ref ST7735_OK on success, or @ref ST7735_ERR_IO on transport error.
 */
static st7735_status_t stream_solid_color(const st7735_t *dev,
                                          uint16_t color,
                                          size_t pixel_count)
{
    if (dev->io.fill_color != NULL)
    {
        if (dev->io.fill_color(dev->io.ctx, color, pixel_count) != 0)
        {
            return ST7735_ERR_IO;
        }
        return ST7735_OK;
    }

    uint8_t buf[ST7735_CHUNK_PIXELS * 2U];
    const uint8_t hi = (uint8_t)(color >> 8U);
    const uint8_t lo = (uint8_t)(color & 0xFFU);
    const size_t  pre_fill = (pixel_count < ST7735_CHUNK_PIXELS)
                             ? pixel_count
                             : ST7735_CHUNK_PIXELS;

    for (size_t i = 0U; i < pre_fill; ++i)
    {
        buf[i * 2U]      = hi;
        buf[i * 2U + 1U] = lo;
    }

    size_t remaining = pixel_count;
    while (remaining > 0U)
    {
        const size_t chunk = (remaining > ST7735_CHUNK_PIXELS)
                             ? ST7735_CHUNK_PIXELS
                             : remaining;
        if (dev->io.write_data(dev->io.ctx, buf, chunk * 2U) != 0)
        {
            return ST7735_ERR_IO;
        }
        remaining -= chunk;
    }

    return ST7735_OK;
}

/* -------------------------------------------------------------------------- */
/* Lifecycle & Configuration API                                              */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Initialize an ST7735 driver instance and bring the panel online.
 * @details Performs optional hardware reset, mandatory SWRESET and SLPOUT,
 *          executes @ref s_init_seq, configures inversion and normal mode,
 *          applies orientation/offsets/window, and issues DISPON.
 * @param[out]  dev  Pointer to the driver instance handle to initialize.
 * @param[in]   io   Pointer to the platform I/O callback table.
 * @param[in]   cfg  Pointer to the panel configuration descriptor.
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_NULL if any pointer is
 *         NULL, @ref ST7735_ERR_PARAM for missing required callbacks or invalid
 *         panel dimensions/rotation, or @ref ST7735_ERR_IO on transport error.
 */
st7735_status_t st7735_init(st7735_t *dev,
                            const st7735_io_t *io,
                            const st7735_cfg_t *cfg)
{
    st7735_status_t st;

    if ((dev == NULL) || (io == NULL) || (cfg == NULL))
    {
        return ST7735_ERR_NULL;
    }
    if ((io->write_cmd == NULL) || (io->write_data == NULL) ||
        (io->delay_ms == NULL))
    {
        return ST7735_ERR_PARAM;
    }
    if ((cfg->native_width == 0U) || (cfg->native_height == 0U) ||
        ((uint32_t)cfg->rotation > (uint32_t)ST7735_ROT_LANDSCAPE_180))
    {
        return ST7735_ERR_PARAM;
    }

    dev->io             = *io;
    dev->cfg            = *cfg;
    dev->width          = 0U;
    dev->height         = 0U;
    dev->x_offset       = 0U;
    dev->y_offset       = 0U;
    dev->is_initialized = false;

    /* Optional hardware reset pulse */
    if (dev->io.set_reset != NULL)
    {
        if (dev->io.set_reset(dev->io.ctx, true) != 0)
        {
            return ST7735_ERR_IO;
        }
        dev->io.delay_ms(dev->io.ctx, ST7735_DELAY_SHORT_MS);
        if (dev->io.set_reset(dev->io.ctx, false) != 0)
        {
            return ST7735_ERR_IO;
        }
        dev->io.delay_ms(dev->io.ctx, ST7735_DELAY_SWRESET_MS);
    }

    /* Software reset (mandatory when RST pin is not controlled) */
    st = write_cmd_params(dev, ST7735_CMD_SWRESET, NULL, 0U);
    if (st != ST7735_OK)
    {
        return st;
    }
    dev->io.delay_ms(dev->io.ctx, ST7735_DELAY_SWRESET_MS);

    /* Exit sleep mode */
    st = write_cmd_params(dev, ST7735_CMD_SLPOUT, NULL, 0U);
    if (st != ST7735_OK)
    {
        return st;
    }
    dev->io.delay_ms(dev->io.ctx, ST7735_DELAY_SLPOUT_MS);

    /* Frame rate, power, VCOM, pixel format, gamma */
    const size_t count = sizeof(s_init_seq) / sizeof(s_init_seq[0]);
    for (size_t i = 0U; i < count; ++i)
    {
        st = write_cmd_params(dev, s_init_seq[i].cmd,
                              s_init_seq[i].data, s_init_seq[i].len);
        if (st != ST7735_OK)
        {
            return st;
        }
    }

    /* Display inversion setting (INVON for HannStar IPS, INVOFF for BOE) */
    st = write_cmd_params(dev,
                          dev->cfg.invert_colors ? ST7735_CMD_INVON
                                                 : ST7735_CMD_INVOFF,
                          NULL, 0U);
    if (st != ST7735_OK)
    {
        return st;
    }

    /* Normal display mode on */
    st = write_cmd_params(dev, ST7735_CMD_NORON, NULL, 0U);
    if (st != ST7735_OK)
    {
        return st;
    }
    dev->io.delay_ms(dev->io.ctx, ST7735_DELAY_SHORT_MS);

    /* Apply orientation, GRAM offsets and initial full-screen window */
    st = apply_rotation(dev, dev->cfg.rotation);
    if (st != ST7735_OK)
    {
        return st;
    }

    /* Turn display panel on */
    st = write_cmd_params(dev, ST7735_CMD_DISPON, NULL, 0U);
    if (st != ST7735_OK)
    {
        return st;
    }
    dev->io.delay_ms(dev->io.ctx, ST7735_DELAY_SHORT_MS);

    dev->is_initialized = true;
    return ST7735_OK;
}

/**
 * @brief  Change the active logical screen orientation.
 * @param[in,out]  dev       Pointer to the ST7735 device instance.
 * @param[in]      rotation  Desired orientation mode.
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_NULL if @p dev is NULL,
 *         @ref ST7735_ERR_NOT_INIT if uninitialized, @ref ST7735_ERR_PARAM for
 *         an invalid rotation, or a propagated error from apply_rotation().
 */
st7735_status_t st7735_set_rotation(st7735_t *dev, st7735_rotation_t rotation)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }
    return apply_rotation(dev, rotation);
}

/**
 * @brief  Enable or disable hardware color inversion (`INVON`/`INVOFF`).
 * @param[in,out]  dev     Pointer to the ST7735 device instance.
 * @param[in]      invert  true for INVON, false for INVOFF.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_set_invert(st7735_t *dev, bool invert)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }
    st = write_cmd_params(dev, invert ? ST7735_CMD_INVON : ST7735_CMD_INVOFF,
                          NULL, 0U);
    if (st == ST7735_OK)
    {
        dev->cfg.invert_colors = invert;
    }
    return st;
}

/**
 * @brief  Turn display output on or off (`DISPON`/`DISPOFF`).
 * @param[in,out]  dev  Pointer to the ST7735 device instance.
 * @param[in]      on   true to enable panel output, false to disable it.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_set_display_on(st7735_t *dev, bool on)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }
    st = write_cmd_params(dev, on ? ST7735_CMD_DISPON : ST7735_CMD_DISPOFF,
                          NULL, 0U);
    if (st == ST7735_OK)
    {
        dev->io.delay_ms(dev->io.ctx, ST7735_DELAY_SHORT_MS);
    }
    return st;
}

/**
 * @brief  Enter or exit display sleep mode (`SLPIN`/`SLPOUT`).
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      sleep  true to enter sleep mode, false to wake up.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_set_sleep(st7735_t *dev, bool sleep)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }
    st = write_cmd_params(dev, sleep ? ST7735_CMD_SLPIN : ST7735_CMD_SLPOUT,
                          NULL, 0U);
    if (st == ST7735_OK)
    {
        dev->io.delay_ms(dev->io.ctx, ST7735_DELAY_SLPOUT_MS);
    }
    return st;
}

/**
 * @brief  Set backlight brightness via the optional platform callback.
 * @details Acts as a no-op returning @ref ST7735_OK when
 *          @ref st7735_io_t::set_backlight is NULL.
 * @param[in,out]  dev      Pointer to the ST7735 device instance.
 * @param[in]      percent  Target brightness percentage (`0..100`).
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_NULL if @p dev is NULL,
 *         @ref ST7735_ERR_NOT_INIT if uninitialized, @ref ST7735_ERR_PARAM if
 *         @p percent > 100, or @ref ST7735_ERR_IO if the callback fails.
 */
st7735_status_t st7735_set_backlight(st7735_t *dev, uint8_t percent)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }
    if (percent > 100U)
    {
        return ST7735_ERR_PARAM;
    }
    /* Optional feature: no-op if platform does not provide backlight control */
    if (dev->io.set_backlight == NULL)
    {
        return ST7735_OK;
    }
    return (dev->io.set_backlight(dev->io.ctx, percent) == 0)
           ? ST7735_OK
           : ST7735_ERR_IO;
}

/**
 * @brief  Return the active logical display width after rotation.
 * @param[in]  dev  Pointer to the ST7735 device instance.
 * @return Width in pixels, or 0 if @p dev is NULL or uninitialized.
 */
uint16_t st7735_get_width(const st7735_t *dev)
{
    if ((dev == NULL) || !dev->is_initialized)
    {
        return 0U;
    }
    return dev->width;
}

/**
 * @brief  Return the active logical display height after rotation.
 * @param[in]  dev  Pointer to the ST7735 device instance.
 * @return Height in pixels, or 0 if @p dev is NULL or uninitialized.
 */
uint16_t st7735_get_height(const st7735_t *dev)
{
    if ((dev == NULL) || !dev->is_initialized)
    {
        return 0U;
    }
    return dev->height;
}

/* -------------------------------------------------------------------------- */
/* Drawing API                                                                */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Open the GRAM address window for `(x, y, w, h)` and issue RAMWR.
 * @param[in,out]  dev  Pointer to the ST7735 device instance.
 * @param[in]      x    X coordinate of the top-left corner in pixels.
 * @param[in]      y    Y coordinate of the top-left corner in pixels.
 * @param[in]      w    Window width in pixels.
 * @param[in]      h    Window height in pixels.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_set_window(st7735_t *dev,
                                  uint16_t x, uint16_t y,
                                  uint16_t w, uint16_t h)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }
    return write_window(dev, x, y, w, h);
}

/**
 * @brief  Draw a single RGB565 pixel at `(x, y)`.
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      x      X coordinate in pixels.
 * @param[in]      y      Y coordinate in pixels.
 * @param[in]      color  Pixel color in host-endian RGB565 format.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_draw_pixel(st7735_t *dev,
                                  uint16_t x, uint16_t y,
                                  uint16_t color)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }
    st = write_window(dev, x, y, 1U, 1U);
    if (st != ST7735_OK)
    {
        return st;
    }

    const uint8_t px[2] =
    {
        (uint8_t)(color >> 8U),
        (uint8_t)(color & 0xFFU)
    };
    return (dev->io.write_data(dev->io.ctx, px, sizeof(px)) == 0)
           ? ST7735_OK
           : ST7735_ERR_IO;
}

/**
 * @brief  Fill rectangle `(x, y, w, h)` with a solid RGB565 color.
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      x      X coordinate of the top-left corner in pixels.
 * @param[in]      y      Y coordinate of the top-left corner in pixels.
 * @param[in]      w      Rectangle width in pixels.
 * @param[in]      h      Rectangle height in pixels.
 * @param[in]      color  Fill color in host-endian RGB565 format.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_fill_rect(st7735_t *dev,
                                 uint16_t x, uint16_t y,
                                 uint16_t w, uint16_t h,
                                 uint16_t color)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }
    st = write_window(dev, x, y, w, h);
    if (st != ST7735_OK)
    {
        return st;
    }
    return stream_solid_color(dev, color, (size_t)w * (size_t)h);
}

/**
 * @brief  Fill the entire active display with a solid RGB565 color.
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      color  Fill color in host-endian RGB565 format.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_fill_screen(st7735_t *dev, uint16_t color)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }
    return st7735_fill_rect(dev, 0U, 0U, dev->width, dev->height, color);
}

/**
 * @brief  Draw a horizontal line starting at `(x, y)` with length @p len.
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      x      Start X coordinate in pixels.
 * @param[in]      y      Y coordinate in pixels.
 * @param[in]      len    Line length in pixels.
 * @param[in]      color  Line color in host-endian RGB565 format.
 * @return Status returned by st7735_fill_rect().
 */
st7735_status_t st7735_draw_hline(st7735_t *dev,
                                  uint16_t x, uint16_t y,
                                  uint16_t len, uint16_t color)
{
    return st7735_fill_rect(dev, x, y, len, 1U, color);
}

/**
 * @brief  Draw a vertical line starting at `(x, y)` with length @p len.
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      x      X coordinate in pixels.
 * @param[in]      y      Start Y coordinate in pixels.
 * @param[in]      len    Line length in pixels.
 * @param[in]      color  Line color in host-endian RGB565 format.
 * @return Status returned by st7735_fill_rect().
 */
st7735_status_t st7735_draw_vline(st7735_t *dev,
                                  uint16_t x, uint16_t y,
                                  uint16_t len, uint16_t color)
{
    return st7735_fill_rect(dev, x, y, 1U, len, color);
}

/**
 * @brief  Draw a 1-pixel rectangular outline strictly within display bounds.
 * @details Uses single-line fast paths when @p w or @p h is 1 and avoids
 *          overdrawing corner pixels when `h > 2`.
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      x      X coordinate of the top-left corner in pixels.
 * @param[in]      y      Y coordinate of the top-left corner in pixels.
 * @param[in]      w      Rectangle width in pixels (must be > 0).
 * @param[in]      h      Rectangle height in pixels (must be > 0).
 * @param[in]      color  Outline color in host-endian RGB565 format.
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_NULL if @p dev is NULL,
 *         @ref ST7735_ERR_NOT_INIT if uninitialized, @ref ST7735_ERR_PARAM if
 *         @p w or @p h is 0, @ref ST7735_ERR_OUT_OF_RANGE if the rectangle
 *         exceeds display bounds, or a propagated I/O error.
 */
st7735_status_t st7735_draw_rect(st7735_t *dev,
                                 uint16_t x, uint16_t y,
                                 uint16_t w, uint16_t h,
                                 uint16_t color)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }
    if ((w == 0U) || (h == 0U))
    {
        return ST7735_ERR_PARAM;
    }
    if ((x >= dev->width) || (y >= dev->height) ||
        (w > (uint16_t)(dev->width - x)) || (h > (uint16_t)(dev->height - y)))
    {
        return ST7735_ERR_OUT_OF_RANGE;
    }

    if (w == 1U)
    {
        return st7735_draw_vline(dev, x, y, h, color);
    }
    if (h == 1U)
    {
        return st7735_draw_hline(dev, x, y, w, color);
    }

    st = st7735_draw_hline(dev, x, y, w, color);
    if (st != ST7735_OK)
    {
        return st;
    }
    st = st7735_draw_hline(dev, x, (uint16_t)(y + h - 1U), w, color);
    if (st != ST7735_OK)
    {
        return st;
    }
    if (h > 2U)
    {
        st = st7735_draw_vline(dev, x, (uint16_t)(y + 1U),
                               (uint16_t)(h - 2U), color);
        if (st != ST7735_OK)
        {
            return st;
        }
        st = st7735_draw_vline(dev, (uint16_t)(x + w - 1U), (uint16_t)(y + 1U),
                               (uint16_t)(h - 2U), color);
    }
    return st;
}

/**
 * @brief  Convert host-endian RGB565 pixels to big-endian and stream in chunks.
 * @details Uses a stack buffer of `ST7735_CHUNK_PIXELS * 2` bytes per
 *          @ref st7735_io_t::write_data call.
 * @param[in]  dev     Pointer to the ST7735 device instance.
 * @param[in]  pixels  Pointer to source host-endian RGB565 pixel array.
 * @param[in]  count   Number of pixels to stream.
 * @return @ref ST7735_OK on success, or @ref ST7735_ERR_IO on transport error.
 */
static st7735_status_t push_rgb565_stream(const st7735_t *dev,
                                          const uint16_t *pixels,
                                          size_t count)
{
    uint8_t buf[ST7735_CHUNK_PIXELS * 2U];
    size_t  remaining = count;
    size_t  offset    = 0U;

    while (remaining > 0U)
    {
        const size_t chunk = (remaining > ST7735_CHUNK_PIXELS)
                             ? ST7735_CHUNK_PIXELS
                             : remaining;
        for (size_t i = 0U; i < chunk; ++i)
        {
            const uint16_t c = pixels[offset + i];
            buf[i * 2U]      = (uint8_t)(c >> 8U);
            buf[i * 2U + 1U] = (uint8_t)(c & 0xFFU);
        }
        if (dev->io.write_data(dev->io.ctx, buf, chunk * 2U) != 0)
        {
            return ST7735_ERR_IO;
        }
        offset    += chunk;
        remaining -= chunk;
    }

    return ST7735_OK;
}

/**
 * @brief  Stream host-endian RGB565 pixels into the previously opened window.
 * @note   Caller must invoke st7735_set_window() before calling this function.
 * @param[in,out]  dev     Pointer to the ST7735 device instance.
 * @param[in]      pixels  Pointer to host-endian RGB565 pixel buffer.
 * @param[in]      count   Number of pixels to transmit (0 is a no-op).
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_NULL if @p dev or
 *         @p pixels is NULL, @ref ST7735_ERR_NOT_INIT if uninitialized, or
 *         @ref ST7735_ERR_IO on transport failure.
 */
st7735_status_t st7735_push_rgb565(st7735_t *dev,
                                   const uint16_t *pixels,
                                   size_t count)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }
    if (pixels == NULL)
    {
        return ST7735_ERR_NULL;
    }
    if (count == 0U)
    {
        return ST7735_OK;
    }
    return push_rgb565_stream(dev, pixels, count);
}

/* Stream pre-packed big-endian RGB565 bytes straight into the opened window
 * (zero-copy, no byte-swap, no intermediate chunk buffer). */
st7735_status_t st7735_push_rgb565_be(st7735_t *dev,
                                      const uint8_t *data_be,
                                      size_t pixel_count)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }
    if (data_be == NULL)
    {
        return ST7735_ERR_NULL;
    }
    if (pixel_count == 0U)
    {
        return ST7735_OK;
    }
    if (pixel_count > (SIZE_MAX / 2U))
    {
        return ST7735_ERR_PARAM;
    }

    return (dev->io.write_data(dev->io.ctx, data_be, pixel_count * 2U) == 0)
           ? ST7735_OK
           : ST7735_ERR_IO;
}

/**
 * @brief  Blit a host-endian RGB565 pixel buffer into rectangle `(x, y, w, h)`.
 * @param[in,out]  dev     Pointer to the ST7735 device instance.
 * @param[in]      x       X coordinate of the top-left corner in pixels.
 * @param[in]      y       Y coordinate of the top-left corner in pixels.
 * @param[in]      w       Destination width in pixels.
 * @param[in]      h       Destination height in pixels.
 * @param[in]      pixels  Pointer to source buffer (`w * h` RGB565 pixels).
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_NULL if @p dev or
 *         @p pixels is NULL, @ref ST7735_ERR_NOT_INIT if uninitialized, or a
 *         negative error from write_window() / push_rgb565_stream().
 */
st7735_status_t st7735_blit_rgb565(st7735_t *dev,
                                   uint16_t x, uint16_t y,
                                   uint16_t w, uint16_t h,
                                   const uint16_t *pixels)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }
    if (pixels == NULL)
    {
        return ST7735_ERR_NULL;
    }

    st = write_window(dev, x, y, w, h);
    if (st != ST7735_OK)
    {
        return st;
    }

    return push_rgb565_stream(dev, pixels, (size_t)w * (size_t)h);
}

