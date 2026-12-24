/**
 * @file    st7735_gfx.c
 * @brief   Hardware-independent text and number rendering for ST7735.
 * @details Implements font validation, glyph lookup with fallback, opaque and
 *          transparent character/string rendering, integer/hex formatting
 *          without `sprintf`, and single-line text width measurement.
 */

#include "st7735_gfx.h"
#include <stddef.h>

#ifndef ST7735_GFX_GLYPH_CHUNK_PX
#define ST7735_GFX_GLYPH_CHUNK_PX   128U  /**< Stack pixel buffer size for opaque glyph streaming (128 px = 256 bytes). */
#endif

/* -------------------------------------------------------------------------- */
/* Private Helpers                                                            */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Validate a font descriptor pointer and its geometry metadata.
 * @param[in]  font  Pointer to the bitmap font descriptor.
 * @return @ref ST7735_OK if valid, @ref ST7735_ERR_NULL if @p font is NULL, or
 *         @ref ST7735_ERR_PARAM if `data` is NULL, `width` is outside `1..16`,
 *         or `height`/`char_count` is zero.
 */
static st7735_status_t validate_font(const st7735_font_t *font)
{
    if (font == NULL)
    {
        return ST7735_ERR_NULL;
    }
    if ((font->data == NULL) || (font->width == 0U) ||
        (font->width > 16U) || (font->height == 0U) ||
        (font->char_count == 0U))
    {
        return ST7735_ERR_PARAM;
    }
    return ST7735_OK;
}

/**
 * @brief  Locate the row-major bitmap pointer for a character in @p font.
 * @details If @p ch lies outside the font's character range, falls back to the
 *          ASCII space glyph (`0x20`) if present; otherwise returns the first
 *          glyph in @p font->data.
 * @param[in]  font  Pointer to a validated bitmap font descriptor.
 * @param[in]  ch    Character code to look up.
 * @return Pointer to the first row word of the selected glyph bitmap.
 */
static const uint16_t *get_glyph(const st7735_font_t *font, char ch)
{
    const uint32_t code  = (uint32_t)(uint8_t)ch;
    const uint32_t first = (uint32_t)font->first_char;
    const uint32_t end   = first + (uint32_t)font->char_count;

    if ((code >= first) && (code < end))
    {
        return &font->data[(size_t)(code - first) * (size_t)font->height];
    }

    /* Fallback to space (0x20) if present, otherwise first glyph in table */
    if ((0x20U >= first) && (0x20U < end))
    {
        return &font->data[(size_t)(0x20U - first) * (size_t)font->height];
    }
    return font->data;
}

/**
 * @brief  Shared implementation for opaque and transparent string rendering.
 * @details Ignores `'\r'`, advances to starting @p x on the next row for
 *          `'\n'`, stops vertically when another full glyph row cannot fit,
 *          and either wraps back to @p x or clips the rest of the line when
 *          reaching the right display boundary.
 * @param[in,out]  dev          Pointer to the ST7735 device instance.
 * @param[in]      x            Starting X coordinate in pixels.
 * @param[in]      y            Starting Y coordinate in pixels.
 * @param[in]      str          Pointer to NUL-terminated ASCII string.
 * @param[in]      font         Pointer to the bitmap font descriptor.
 * @param[in]      fg           Foreground text color in RGB565 format.
 * @param[in]      bg           Background color in RGB565 format (ignored if @p transparent is true).
 * @param[in]      transparent  If true, leaves background pixels untouched.
 * @param[in]      wrap         If true, wraps lines at the right edge to starting @p x.
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_NULL if @p dev, @p str, or
 *         @p font is NULL, @ref ST7735_ERR_PARAM for an invalid font,
 *         @ref ST7735_ERR_NOT_INIT if uninitialized, or a propagated draw error.
 */
static st7735_status_t draw_string_internal(st7735_t *dev,
                                            uint16_t x, uint16_t y,
                                            const char *str,
                                            const st7735_font_t *font,
                                            uint16_t fg, uint16_t bg,
                                            bool transparent,
                                            bool wrap)
{
    st7735_status_t st;

    if ((dev == NULL) || (str == NULL))
    {
        return ST7735_ERR_NULL;
    }
    st = validate_font(font);
    if (st != ST7735_OK)
    {
        return st;
    }
    if (!dev->is_initialized)
    {
        return ST7735_ERR_NOT_INIT;
    }

    const uint16_t scr_w = dev->width;
    const uint16_t scr_h = dev->height;
    uint16_t cx = x;
    uint16_t cy = y;

    while (*str != '\0')
    {
        const char ch = *str++;

        if (ch == '\r')
        {
            continue;
        }
        if (ch == '\n')
        {
            cx = x;
            if (font->height > (uint16_t)(scr_h - cy))
            {
                break;
            }
            cy = (uint16_t)(cy + font->height);
            continue;
        }

        if ((cy >= scr_h) || (font->height > (uint16_t)(scr_h - cy)))
        {
            break;
        }

        if ((cx >= scr_w) || (font->width > (uint16_t)(scr_w - cx)))
        {
            if (!wrap)
            {
                /* Clip remainder of current line until '\n' or '\0' */
                continue;
            }
            cx = x;
            if (font->height > (uint16_t)(scr_h - cy))
            {
                break;
            }
            cy = (uint16_t)(cy + font->height);
            if ((cy >= scr_h) || (font->height > (uint16_t)(scr_h - cy)) ||
                (cx >= scr_w) || (font->width > (uint16_t)(scr_w - cx)))
            {
                break;
            }
        }

        if (transparent)
        {
            st = st7735_gfx_draw_char_transp(dev, cx, cy, ch, font, fg);
        }
        else
        {
            st = st7735_gfx_draw_char(dev, cx, cy, ch, font, fg, bg);
        }

        if (st != ST7735_OK)
        {
            return st;
        }

        cx = (uint16_t)(cx + font->width);
    }

    return ST7735_OK;
}

/* -------------------------------------------------------------------------- */
/* Character & String Rendering                                               */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Render a single ASCII glyph with an opaque background.
 * @details Opens a single GRAM window for the glyph bounding box and streams
 *          pixels in chunks of @ref ST7735_GFX_GLYPH_CHUNK_PX pixels to avoid
 *          flicker when overwriting dynamic values.
 * @param[in,out]  dev   Pointer to the ST7735 device instance.
 * @param[in]      x     X coordinate of the top-left corner in pixels.
 * @param[in]      y     Y coordinate of the top-left corner in pixels.
 * @param[in]      ch    ASCII character to render.
 * @param[in]      font  Pointer to the bitmap font descriptor.
 * @param[in]      fg    Foreground (glyph) color in RGB565 format.
 * @param[in]      bg    Background color in RGB565 format.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error
 *         from font validation, st7735_set_window(), or st7735_push_rgb565().
 */
st7735_status_t st7735_gfx_draw_char(st7735_t *dev,
                                     uint16_t x, uint16_t y,
                                     char ch,
                                     const st7735_font_t *font,
                                     uint16_t fg, uint16_t bg)
{
    st7735_status_t st = validate_font(font);
    if (st != ST7735_OK)
    {
        return st;
    }

    st = st7735_set_window(dev, x, y, font->width, font->height);
    if (st != ST7735_OK)
    {
        return st;
    }

    const uint16_t *glyph = get_glyph(font, ch);
    uint16_t buf[ST7735_GFX_GLYPH_CHUNK_PX];
    size_t   used = 0U;

    for (uint16_t row = 0U; row < font->height; ++row)
    {
        const uint16_t bits = glyph[row];
        for (uint16_t col = 0U; col < font->width; ++col)
        {
            buf[used++] = ((bits & (uint16_t)(0x8000U >> col)) != 0U) ? fg : bg;
            if (used == ST7735_GFX_GLYPH_CHUNK_PX)
            {
                st = st7735_push_rgb565(dev, buf, used);
                if (st != ST7735_OK)
                {
                    return st;
                }
                used = 0U;
            }
        }
    }

    if (used > 0U)
    {
        st = st7735_push_rgb565(dev, buf, used);
        if (st != ST7735_OK)
        {
            return st;
        }
    }


    return ST7735_OK;
}

/**
 * @brief  Render a single ASCII glyph with a transparent background.
 * @details Batches contiguous set pixels on each row into st7735_draw_hline()
 *          calls, leaving unset background pixels untouched.
 * @param[in,out]  dev   Pointer to the ST7735 device instance.
 * @param[in]      x     X coordinate of the top-left corner in pixels.
 * @param[in]      y     Y coordinate of the top-left corner in pixels.
 * @param[in]      ch    ASCII character to render.
 * @param[in]      font  Pointer to the bitmap font descriptor.
 * @param[in]      fg    Foreground (glyph) color in RGB565 format.
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_NULL if @p dev or @p font
 *         is NULL, @ref ST7735_ERR_PARAM for an invalid font,
 *         @ref ST7735_ERR_NOT_INIT if uninitialized,
 *         @ref ST7735_ERR_OUT_OF_RANGE if the glyph box exceeds display bounds,
 *         or a propagated I/O error.
 */
st7735_status_t st7735_gfx_draw_char_transp(st7735_t *dev,
                                            uint16_t x, uint16_t y,
                                            char ch,
                                            const st7735_font_t *font,
                                            uint16_t fg)
{
    st7735_status_t st;

    if (dev == NULL)
    {
        return ST7735_ERR_NULL;
    }
    st = validate_font(font);
    if (st != ST7735_OK)
    {
        return st;
    }
    if (!dev->is_initialized)
    {
        return ST7735_ERR_NOT_INIT;
    }
    if ((x >= dev->width) || (y >= dev->height) ||
        (font->width > (uint16_t)(dev->width - x)) ||
        (font->height > (uint16_t)(dev->height - y)))
    {
        return ST7735_ERR_OUT_OF_RANGE;
    }

    const uint16_t *glyph = get_glyph(font, ch);

    for (uint16_t row = 0U; row < font->height; ++row)
    {
        const uint16_t bits = glyph[row];
        uint16_t col = 0U;

        while (col < font->width)
        {
            while ((col < font->width) &&
                   ((bits & (uint16_t)(0x8000U >> col)) == 0U))
            {
                ++col;
            }
            const uint16_t run_start = col;
            while ((col < font->width) &&
                   ((bits & (uint16_t)(0x8000U >> col)) != 0U))
            {
                ++col;
            }
            if (col > run_start)
            {
                st = st7735_draw_hline(dev,
                                       (uint16_t)(x + run_start),
                                       (uint16_t)(y + row),
                                       (uint16_t)(col - run_start),
                                       fg);
                if (st != ST7735_OK)
                {
                    return st;
                }
            }
        }
    }

    return ST7735_OK;
}

/**
 * @brief  Render a NUL-terminated ASCII string with an opaque background.
 * @param[in,out]  dev   Pointer to the ST7735 device instance.
 * @param[in]      x     Starting X coordinate in pixels.
 * @param[in]      y     Starting Y coordinate in pixels.
 * @param[in]      str   Pointer to NUL-terminated ASCII string.
 * @param[in]      font  Pointer to the bitmap font descriptor.
 * @param[in]      fg    Foreground text color in RGB565 format.
 * @param[in]      bg    Background color in RGB565 format.
 * @param[in]      wrap  If true, wraps lines at the right edge to starting @p x.
 * @return Status returned by draw_string_internal().
 */
st7735_status_t st7735_gfx_draw_string(st7735_t *dev,
                                       uint16_t x, uint16_t y,
                                       const char *str,
                                       const st7735_font_t *font,
                                       uint16_t fg, uint16_t bg,
                                       bool wrap)
{
    return draw_string_internal(dev, x, y, str, font, fg, bg, false, wrap);
}

/**
 * @brief  Render a NUL-terminated ASCII string with a transparent background.
 * @param[in,out]  dev   Pointer to the ST7735 device instance.
 * @param[in]      x     Starting X coordinate in pixels.
 * @param[in]      y     Starting Y coordinate in pixels.
 * @param[in]      str   Pointer to NUL-terminated ASCII string.
 * @param[in]      font  Pointer to the bitmap font descriptor.
 * @param[in]      fg    Foreground text color in RGB565 format.
 * @param[in]      wrap  If true, wraps lines at the right edge to starting @p x.
 * @return Status returned by draw_string_internal().
 */
st7735_status_t st7735_gfx_draw_string_transp(st7735_t *dev,
                                              uint16_t x, uint16_t y,
                                              const char *str,
                                              const st7735_font_t *font,
                                              uint16_t fg,
                                              bool wrap)
{
    return draw_string_internal(dev, x, y, str, font, fg, 0U, true, wrap);
}

/* -------------------------------------------------------------------------- */
/* Numeric Formatting Helpers (no sprintf)                                    */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Format and draw an unsigned 32-bit decimal integer without `sprintf`.
 * @details Clamps @p min_digits to 10 (maximum decimal digits in `uint32_t`)
 *          and zero-pads the left side when fewer digits are produced.
 * @param[in,out]  dev         Pointer to the ST7735 device instance.
 * @param[in]      x           X coordinate of the top-left corner in pixels.
 * @param[in]      y           Y coordinate of the top-left corner in pixels.
 * @param[in]      value       Unsigned 32-bit value to display.
 * @param[in]      min_digits  Minimum number of decimal digits (0..10; >10 clamped to 10).
 * @param[in]      font        Pointer to the bitmap font descriptor.
 * @param[in]      fg          Foreground text color in RGB565 format.
 * @param[in]      bg          Background color in RGB565 format.
 * @return Status returned by st7735_gfx_draw_string().
 */
st7735_status_t st7735_gfx_draw_uint(st7735_t *dev,
                                     uint16_t x, uint16_t y,
                                     uint32_t value,
                                     uint8_t min_digits,
                                     const st7735_font_t *font,
                                     uint16_t fg, uint16_t bg)
{
    char buf[11];  /* Max uint32_t = 10 digits + '\0' */
    size_t pos = sizeof(buf) - 1U;
    uint8_t count = 0U;

    if (min_digits > 10U)
    {
        min_digits = 10U;
    }

    buf[pos] = '\0';
    do
    {
        --pos;
        buf[pos] = (char)('0' + (uint8_t)(value % 10U));
        value /= 10U;
        ++count;
    } while ((value > 0U) || (count < min_digits));

    return st7735_gfx_draw_string(dev, x, y, &buf[pos], font, fg, bg, false);
}

/**
 * @brief  Format and draw a signed 32-bit decimal integer without `sprintf`.
 * @details Computes the magnitude in unsigned arithmetic so `INT32_MIN` is
 *          formatted safely without signed overflow.
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      x      X coordinate of the top-left corner in pixels.
 * @param[in]      y      Y coordinate of the top-left corner in pixels.
 * @param[in]      value  Signed 32-bit value to display.
 * @param[in]      font   Pointer to the bitmap font descriptor.
 * @param[in]      fg     Foreground text color in RGB565 format.
 * @param[in]      bg     Background color in RGB565 format.
 * @return Status returned by st7735_gfx_draw_string().
 */
st7735_status_t st7735_gfx_draw_int(st7735_t *dev,
                                    uint16_t x, uint16_t y,
                                    int32_t value,
                                    const st7735_font_t *font,
                                    uint16_t fg, uint16_t bg)
{
    char buf[12];  /* '-' + 10 digits + '\0' */
    size_t pos = sizeof(buf) - 1U;
    uint32_t mag;
    const bool neg = (value < 0);

    if (neg)
    {
        /* Safe for INT32_MIN without signed overflow */
        mag = (uint32_t)(-(value + 1)) + 1U;
    }
    else
    {
        mag = (uint32_t)value;
    }

    buf[pos] = '\0';
    do
    {
        --pos;
        buf[pos] = (char)('0' + (uint8_t)(mag % 10U));
        mag /= 10U;
    } while (mag > 0U);

    if (neg)
    {
        --pos;
        buf[pos] = '-';
    }

    return st7735_gfx_draw_string(dev, x, y, &buf[pos], font, fg, bg, false);
}

/**
 * @brief  Format and draw an uppercase hexadecimal value without `sprintf`.
 * @param[in,out]  dev     Pointer to the ST7735 device instance.
 * @param[in]      x       X coordinate of the top-left corner in pixels.
 * @param[in]      y       Y coordinate of the top-left corner in pixels.
 * @param[in]      value   Unsigned 32-bit value to display in hexadecimal.
 * @param[in]      digits  Number of hex digits to output (must be in `1..8`).
 * @param[in]      prefix  If true, prepends `"0x"` before the hex digits.
 * @param[in]      font    Pointer to the bitmap font descriptor.
 * @param[in]      fg      Foreground text color in RGB565 format.
 * @param[in]      bg      Background color in RGB565 format.
 * @return @ref ST7735_ERR_PARAM if @p digits is 0 or > 8; otherwise the status
 *         returned by st7735_gfx_draw_string().
 */
st7735_status_t st7735_gfx_draw_hex(st7735_t *dev,
                                    uint16_t x, uint16_t y,
                                    uint32_t value,
                                    uint8_t digits,
                                    bool prefix,
                                    const st7735_font_t *font,
                                    uint16_t fg, uint16_t bg)
{
    static const char s_hex[] = "0123456789ABCDEF";
    char buf[11];  /* "0x" + 8 hex digits + '\0' */
    size_t pos = sizeof(buf) - 1U;

    if ((digits == 0U) || (digits > 8U))
    {
        return ST7735_ERR_PARAM;
    }

    buf[pos] = '\0';
    for (uint8_t i = 0U; i < digits; ++i)
    {
        --pos;
        buf[pos] = s_hex[value & 0x0FU];
        value >>= 4U;
    }

    if (prefix)
    {
        buf[--pos] = 'x';
        buf[--pos] = '0';
    }

    return st7735_gfx_draw_string(dev, x, y, &buf[pos], font, fg, bg, false);
}

/* -------------------------------------------------------------------------- */
/* Layout Helper                                                              */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Calculate the rendered pixel width of the first line of @p str.
 * @details Counts printable/non-`'\r'` characters up to `'\0'` or `'\n'`.
 *          Returns 0 if either pointer is NULL and saturates at `0xFFFFU`.
 * @param[in]  str   Pointer to NUL-terminated string.
 * @param[in]  font  Pointer to the bitmap font descriptor.
 * @return Single-line width in pixels, saturated to `UINT16_MAX`.
 */
uint16_t st7735_gfx_text_width(const char *str, const st7735_font_t *font)
{
    uint32_t len = 0U;

    if ((str == NULL) || (font == NULL))
    {
        return 0U;
    }

    while ((*str != '\0') && (*str != '\n'))
    {
        if (*str != '\r')
        {
            ++len;
        }
        ++str;
    }

    const uint32_t px = len * (uint32_t)font->width;
    return (px > 0xFFFFU) ? 0xFFFFU : (uint16_t)px;
}