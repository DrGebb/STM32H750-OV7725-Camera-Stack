/**
 * @file    st7735_gfx.h
 * @brief   Hardware-independent text and number rendering for ST7735.
 * @details Provides ASCII glyph and string rendering (opaque and transparent),
 *          integer/hexadecimal formatting helpers, and text width measurement.
 * @note    No sprintf, no malloc, no RTOS/MCU dependencies.
 */

#ifndef ST7735_GFX_H
#define ST7735_GFX_H

#ifdef __cplusplus
extern "C" {
#endif

#include "st7735.h"
#include "st7735_fonts.h"
#include <stdbool.h>
#include <stdint.h>

/* -------------------------------------------------------------------------- */
/* Character & String Rendering                                               */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Draw a single ASCII glyph with solid background.
 * @details Writes the glyph within a single GRAM window so overwriting live
 *          values produces no flicker.
 * @param[in,out]  dev   Pointer to the ST7735 device instance.
 * @param[in]      x     X coordinate of the top-left corner in pixels.
 * @param[in]      y     Y coordinate of the top-left corner in pixels.
 * @param[in]      ch    ASCII character to render.
 * @param[in]      font  Pointer to the bitmap font descriptor.
 * @param[in]      fg    Foreground (glyph) color in RGB565 format.
 * @param[in]      bg    Background color in RGB565 format.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_gfx_draw_char(st7735_t *dev,
                                     uint16_t x, uint16_t y,
                                     char ch,
                                     const st7735_font_t *font,
                                     uint16_t fg, uint16_t bg);

/**
 * @brief  Draw a single ASCII glyph with transparent background.
 * @details Only foreground glyph pixels are written; background pixels remain
 *          untouched.
 * @param[in,out]  dev   Pointer to the ST7735 device instance.
 * @param[in]      x     X coordinate of the top-left corner in pixels.
 * @param[in]      y     Y coordinate of the top-left corner in pixels.
 * @param[in]      ch    ASCII character to render.
 * @param[in]      font  Pointer to the bitmap font descriptor.
 * @param[in]      fg    Foreground (glyph) color in RGB565 format.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_gfx_draw_char_transp(st7735_t *dev,
                                            uint16_t x, uint16_t y,
                                            char ch,
                                            const st7735_font_t *font,
                                            uint16_t fg);

/**
 * @brief  Draw a NUL-terminated ASCII string with solid background.
 * @details Supports `'\n'` newline characters. When @p wrap is true, text
 *          wraps back to the starting X coordinate on the next line.
 * @param[in,out]  dev   Pointer to the ST7735 device instance.
 * @param[in]      x     Starting X coordinate of the top-left corner in pixels.
 * @param[in]      y     Starting Y coordinate of the top-left corner in pixels.
 * @param[in]      str   Pointer to NUL-terminated ASCII string.
 * @param[in]      font  Pointer to the bitmap font descriptor.
 * @param[in]      fg    Foreground (text) color in RGB565 format.
 * @param[in]      bg    Background color in RGB565 format.
 * @param[in]      wrap  If true, wraps lines to starting @p x when reaching edge.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_gfx_draw_string(st7735_t *dev,
                                       uint16_t x, uint16_t y,
                                       const char *str,
                                       const st7735_font_t *font,
                                       uint16_t fg, uint16_t bg,
                                       bool wrap);

/**
 * @brief  Draw a NUL-terminated ASCII string with transparent background.
 * @details Supports `'\n'` newline characters. Background pixels remain
 *          untouched. When @p wrap is true, text wraps back to starting @p x
 *          on the next line.
 * @param[in,out]  dev   Pointer to the ST7735 device instance.
 * @param[in]      x     Starting X coordinate of the top-left corner in pixels.
 * @param[in]      y     Starting Y coordinate of the top-left corner in pixels.
 * @param[in]      str   Pointer to NUL-terminated ASCII string.
 * @param[in]      font  Pointer to the bitmap font descriptor.
 * @param[in]      fg    Foreground (text) color in RGB565 format.
 * @param[in]      wrap  If true, wraps lines to starting @p x when reaching edge.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_gfx_draw_string_transp(st7735_t *dev,
                                              uint16_t x, uint16_t y,
                                              const char *str,
                                              const st7735_font_t *font,
                                              uint16_t fg,
                                              bool wrap);

/* -------------------------------------------------------------------------- */
/* Numeric Formatting Helpers (no sprintf)                                    */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Draw unsigned 32-bit decimal integer (zero-padded if min_digits > 0).
 * @param[in,out]  dev         Pointer to the ST7735 device instance.
 * @param[in]      x           X coordinate of the top-left corner in pixels.
 * @param[in]      y           Y coordinate of the top-left corner in pixels.
 * @param[in]      value       Unsigned 32-bit value to render in base 10.
 * @param[in]      min_digits  Minimum digit count (zero-padded when > 0).
 * @param[in]      font        Pointer to the bitmap font descriptor.
 * @param[in]      fg          Foreground (text) color in RGB565 format.
 * @param[in]      bg          Background color in RGB565 format.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_gfx_draw_uint(st7735_t *dev,
                                     uint16_t x, uint16_t y,
                                     uint32_t value,
                                     uint8_t min_digits,
                                     const st7735_font_t *font,
                                     uint16_t fg, uint16_t bg);

/**
 * @brief  Draw signed 32-bit decimal integer (handles INT32_MIN safely).
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      x      X coordinate of the top-left corner in pixels.
 * @param[in]      y      Y coordinate of the top-left corner in pixels.
 * @param[in]      value  Signed 32-bit value to render in base 10.
 * @param[in]      font   Pointer to the bitmap font descriptor.
 * @param[in]      fg     Foreground (text) color in RGB565 format.
 * @param[in]      bg     Background color in RGB565 format.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_gfx_draw_int(st7735_t *dev,
                                    uint16_t x, uint16_t y,
                                    int32_t value,
                                    const st7735_font_t *font,
                                    uint16_t fg, uint16_t bg);

/**
 * @brief  Draw 32-bit uppercase hexadecimal value (optional "0x" prefix).
 * @param[in,out]  dev     Pointer to the ST7735 device instance.
 * @param[in]      x       X coordinate of the top-left corner in pixels.
 * @param[in]      y       Y coordinate of the top-left corner in pixels.
 * @param[in]      value   Unsigned 32-bit value to render in hexadecimal.
 * @param[in]      digits  Number of hex digits to display (1..8).
 * @param[in]      prefix  If true, prepends `"0x"` before the hex digits.
 * @param[in]      font    Pointer to the bitmap font descriptor.
 * @param[in]      fg      Foreground (text) color in RGB565 format.
 * @param[in]      bg      Background color in RGB565 format.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_gfx_draw_hex(st7735_t *dev,
                                    uint16_t x, uint16_t y,
                                    uint32_t value,
                                    uint8_t digits,
                                    bool prefix,
                                    const st7735_font_t *font,
                                    uint16_t fg, uint16_t bg);

/* -------------------------------------------------------------------------- */
/* Layout Helper                                                              */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Calculate single-line pixel width of a string (stops at '\0' or '\n').
 * @param[in]  str   Pointer to NUL-terminated string.
 * @param[in]  font  Pointer to the bitmap font descriptor.
 * @return Rendered width in pixels for the first line of @p str.
 */
uint16_t st7735_gfx_text_width(const char *str, const st7735_font_t *font);

#ifdef __cplusplus
}
#endif

#endif /* ST7735_GFX_H */