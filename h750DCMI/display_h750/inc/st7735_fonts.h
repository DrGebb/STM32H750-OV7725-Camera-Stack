/**
 * @file    st7735_fonts.h
 * @brief   Font descriptor and compile-time selection for SSD1306-format fonts.
 * @details Expected bitmap format (matches standard stm32-ssd1306 fonts):
 *          - `uint16_t` array, 1 element per horizontal row, `height` elements per glyph.
 *          - MSB-first, left-aligned in `uint16_t`: pixel `(col, row) = (row_bits & (0x8000U >> col))`.
 *          - Printable ASCII starting at `first_char` (0x20 `' '`, 95 glyphs for 0x20..0x7E).
 *
 *          To exclude unused fonts from Flash, override macros to `0` via compiler defines
 *          (e.g. `-DST7735_FONT_16X26_ENABLE=0`) or edit the defaults below.
 */

#ifndef ST7735_FONTS_H
#define ST7735_FONTS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* -------------------------------------------------------------------------- */
/* Compile-time Font Selection (1 = included in Flash, 0 = excluded)          */
/* -------------------------------------------------------------------------- */
#ifndef ST7735_FONT_6X8_ENABLE
#define ST7735_FONT_6X8_ENABLE      1 /**< Enable 6x8 font in Flash (1 = on, 0 = off). */
#endif

#ifndef ST7735_FONT_7X10_ENABLE
#define ST7735_FONT_7X10_ENABLE     1 /**< Enable 7x10 font in Flash (1 = on, 0 = off). */
#endif

#ifndef ST7735_FONT_11X18_ENABLE
#define ST7735_FONT_11X18_ENABLE    1 /**< Enable 11x18 font in Flash (1 = on, 0 = off). */
#endif

#ifndef ST7735_FONT_16X26_ENABLE
#define ST7735_FONT_16X26_ENABLE    1 /**< Enable 16x26 font in Flash (1 = on, 0 = off). */
#endif

/* -------------------------------------------------------------------------- */
/* Font Descriptor                                                            */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Descriptor for a fixed-width MSB-first `uint16_t` bitmap font.
 */
typedef struct
{
    uint8_t         width;       /**< Glyph width in pixels (1..16). */
    uint8_t         height;      /**< Glyph height in pixels (rows per glyph). */
    uint8_t         first_char;  /**< First ASCII code in @ref data (e.g. 0x20). */
    uint8_t         char_count;  /**< Number of glyphs in @ref data (e.g. 95 for 0x20..0x7E). */
    const uint16_t *data;        /**< Pointer to row-major glyph bitmap table. */
} st7735_font_t;

/* -------------------------------------------------------------------------- */
/* Exported Font Instances                                                    */
/* -------------------------------------------------------------------------- */
#if ST7735_FONT_6X8_ENABLE
/** @brief Fixed-width 6x8 pixel ASCII bitmap font. */
extern const st7735_font_t st7735_font_6x8;
#endif

#if ST7735_FONT_7X10_ENABLE
/** @brief Fixed-width 7x10 pixel ASCII bitmap font. */
extern const st7735_font_t st7735_font_7x10;
#endif

#if ST7735_FONT_11X18_ENABLE
/** @brief Fixed-width 11x18 pixel ASCII bitmap font. */
extern const st7735_font_t st7735_font_11x18;
#endif

#if ST7735_FONT_16X26_ENABLE
/** @brief Fixed-width 16x26 pixel ASCII bitmap font. */
extern const st7735_font_t st7735_font_16x26;
#endif

#ifdef __cplusplus
}
#endif

#endif /* ST7735_FONTS_H */