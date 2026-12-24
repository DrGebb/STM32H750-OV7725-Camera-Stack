/**
 * @file    st7735_draw.h
 * @brief   Hardware-independent 2D drawing primitives for ST7735 (pure integer).
 * @details Provides integer-only geometry types, RGB565 color blending, lines,
 *          polylines, rectangles, rounded rectangles, vertical gradients,
 *          circles, triangles, and 1-bpp monochrome bitmap rendering.
 * @note    No float, no malloc, no RTOS/MCU dependencies.
 *          Geometric primitives clip cleanly to the active display bounds.
 */

#ifndef ST7735_DRAW_H
#define ST7735_DRAW_H

#ifdef __cplusplus
extern "C" {
#endif

#include "st7735.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* -------------------------------------------------------------------------- */
/* Common Geometry Types                                                      */
/* -------------------------------------------------------------------------- */

/**
 * @brief  2D point with unsigned pixel coordinates.
 */
typedef struct
{
    uint16_t x; /**< X coordinate in pixels. */
    uint16_t y; /**< Y coordinate in pixels. */
} st7735_point_t;

/**
 * @brief  Axis-aligned rectangle defined by origin and dimensions.
 */
typedef struct
{
    uint16_t x; /**< X coordinate of the top-left corner in pixels. */
    uint16_t y; /**< Y coordinate of the top-left corner in pixels. */
    uint16_t w; /**< Width of the rectangle in pixels. */
    uint16_t h; /**< Height of the rectangle in pixels. */
} st7735_rect_t;

/* -------------------------------------------------------------------------- */
/* Color Utilities                                                            */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Linearly blend two RGB565 colors using integer math.
 * @details Computes an interpolated RGB565 color between @p c0 and @p c1
 *          without using floating-point arithmetic.
 * @param[in]  c0  Start color in RGB565 format.
 * @param[in]  c1  End color in RGB565 format.
 * @param[in]  t   Interpolation factor (0 = @p c0, 255 = @p c1).
 * @return Blended color in RGB565 format.
 */
uint16_t st7735_color_lerp(uint16_t c0, uint16_t c1, uint8_t t);

/* -------------------------------------------------------------------------- */
/* Lines & Polylines                                                          */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Draw line between (x0, y0) and (x1, y1) using Bresenham algorithm.
 * @details Uses fast horizontal/vertical line paths for axis-aligned segments.
 *          Signed coordinates allow endpoints outside the active display bounds;
 *          drawing is clipped cleanly to the display area.
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      x0     Start point X coordinate in pixels.
 * @param[in]      y0     Start point Y coordinate in pixels.
 * @param[in]      x1     End point X coordinate in pixels.
 * @param[in]      y1     End point Y coordinate in pixels.
 * @param[in]      color  Line color in RGB565 format.
 * @return Operation status code (`st7735_status_t`).
 */
st7735_status_t st7735_draw_line(st7735_t *dev,
                                 int32_t x0, int32_t y0,
                                 int32_t x1, int32_t y1,
                                 uint16_t color);

/**
 * @brief  Draw connected line segments through an array of points.
 * @details Connects consecutive vertices from @p pts[0] through
 *          @p pts[count - 1].
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      pts    Pointer to the array of vertices.
 * @param[in]      count  Number of points in @p pts.
 * @param[in]      color  Line color in RGB565 format.
 * @return Operation status code (`st7735_status_t`).
 */
st7735_status_t st7735_draw_polyline(st7735_t *dev,
                                     const st7735_point_t *pts,
                                     size_t count,
                                     uint16_t color);

/* -------------------------------------------------------------------------- */
/* Rectangles & Rounded Rectangles                                            */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Draw rectangular outline with configurable border thickness (px).
 * @param[in,out]  dev        Pointer to the ST7735 device instance.
 * @param[in]      x          X coordinate of the top-left corner in pixels.
 * @param[in]      y          Y coordinate of the top-left corner in pixels.
 * @param[in]      w          Rectangle width in pixels.
 * @param[in]      h          Rectangle height in pixels.
 * @param[in]      thickness  Border thickness in pixels.
 * @param[in]      color      Border color in RGB565 format.
 * @return Operation status code (`st7735_status_t`).
 */
st7735_status_t st7735_draw_rect_thick(st7735_t *dev,
                                       uint16_t x, uint16_t y,
                                       uint16_t w, uint16_t h,
                                       uint16_t thickness,
                                       uint16_t color);

/**
 * @brief  Draw rounded rectangle outline with corner radius r.
 * @note   Radius @p r is automatically clamped to min(@p w, @p h) / 2.
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      x      X coordinate of the top-left corner in pixels.
 * @param[in]      y      Y coordinate of the top-left corner in pixels.
 * @param[in]      w      Rectangle width in pixels.
 * @param[in]      h      Rectangle height in pixels.
 * @param[in]      r      Corner radius in pixels.
 * @param[in]      color  Outline color in RGB565 format.
 * @return Operation status code (`st7735_status_t`).
 */
st7735_status_t st7735_draw_round_rect(st7735_t *dev,
                                       uint16_t x, uint16_t y,
                                       uint16_t w, uint16_t h,
                                       uint16_t r,
                                       uint16_t color);

/**
 * @brief  Draw filled rounded rectangle with corner radius r.
 * @note   Radius @p r is automatically clamped to min(@p w, @p h) / 2.
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      x      X coordinate of the top-left corner in pixels.
 * @param[in]      y      Y coordinate of the top-left corner in pixels.
 * @param[in]      w      Rectangle width in pixels.
 * @param[in]      h      Rectangle height in pixels.
 * @param[in]      r      Corner radius in pixels.
 * @param[in]      color  Fill color in RGB565 format.
 * @return Operation status code (`st7735_status_t`).
 */
st7735_status_t st7735_fill_round_rect(st7735_t *dev,
                                       uint16_t x, uint16_t y,
                                       uint16_t w, uint16_t h,
                                       uint16_t r,
                                       uint16_t color);

/**
 * @brief  Fill rectangle with vertical RGB565 gradient (top_color -> bot_color).
 * @param[in,out]  dev        Pointer to the ST7735 device instance.
 * @param[in]      x          X coordinate of the top-left corner in pixels.
 * @param[in]      y          Y coordinate of the top-left corner in pixels.
 * @param[in]      w          Rectangle width in pixels.
 * @param[in]      h          Rectangle height in pixels.
 * @param[in]      top_color  Color at the top edge in RGB565 format.
 * @param[in]      bot_color  Color at the bottom edge in RGB565 format.
 * @return Operation status code (`st7735_status_t`).
 */
st7735_status_t st7735_fill_gradient_v(st7735_t *dev,
                                       uint16_t x, uint16_t y,
                                       uint16_t w, uint16_t h,
                                       uint16_t top_color,
                                       uint16_t bot_color);

/* -------------------------------------------------------------------------- */
/* Circles                                                                    */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Draw circle outline centered at (cx, cy) with radius r (midpoint alg).
 * @details Signed center coordinates allow partially or fully off-screen
 *          circles; drawing is clipped cleanly to the display bounds.
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      cx     Center X coordinate in pixels.
 * @param[in]      cy     Center Y coordinate in pixels.
 * @param[in]      r      Circle radius in pixels.
 * @param[in]      color  Outline color in RGB565 format.
 * @return Operation status code (`st7735_status_t`).
 */
st7735_status_t st7735_draw_circle(st7735_t *dev,
                                   int32_t cx, int32_t cy,
                                   uint16_t r,
                                   uint16_t color);

/**
 * @brief  Draw filled circle centered at (cx, cy) with radius r (hline spans).
 * @details Signed center coordinates allow partially or fully off-screen
 *          circles; drawing is clipped cleanly to the display bounds.
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      cx     Center X coordinate in pixels.
 * @param[in]      cy     Center Y coordinate in pixels.
 * @param[in]      r      Circle radius in pixels.
 * @param[in]      color  Fill color in RGB565 format.
 * @return Operation status code (`st7735_status_t`).
 */
st7735_status_t st7735_fill_circle(st7735_t *dev,
                                   int32_t cx, int32_t cy,
                                   uint16_t r,
                                   uint16_t color);

/* -------------------------------------------------------------------------- */
/* Triangles                                                                  */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Draw triangle outline connecting (x0,y0), (x1,y1), (x2,y2).
 * @details Signed vertex coordinates allow partially or fully off-screen
 *          triangles; edges are clipped cleanly to the display bounds.
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      x0     First vertex X coordinate in pixels.
 * @param[in]      y0     First vertex Y coordinate in pixels.
 * @param[in]      x1     Second vertex X coordinate in pixels.
 * @param[in]      y1     Second vertex Y coordinate in pixels.
 * @param[in]      x2     Third vertex X coordinate in pixels.
 * @param[in]      y2     Third vertex Y coordinate in pixels.
 * @param[in]      color  Outline color in RGB565 format.
 * @return Operation status code (`st7735_status_t`).
 */
st7735_status_t st7735_draw_triangle(st7735_t *dev,
                                     int32_t x0, int32_t y0,
                                     int32_t x1, int32_t y1,
                                     int32_t x2, int32_t y2,
                                     uint16_t color);

/**
 * @brief  Draw filled triangle (scanline rasterizer, pure integer).
 * @details Signed vertex coordinates allow partially or fully off-screen
 *          triangles; fill spans are clipped cleanly to the display bounds.
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      x0     First vertex X coordinate in pixels.
 * @param[in]      y0     First vertex Y coordinate in pixels.
 * @param[in]      x1     Second vertex X coordinate in pixels.
 * @param[in]      y1     Second vertex Y coordinate in pixels.
 * @param[in]      x2     Third vertex X coordinate in pixels.
 * @param[in]      y2     Third vertex Y coordinate in pixels.
 * @param[in]      color  Fill color in RGB565 format.
 * @return Operation status code (`st7735_status_t`).
 */
st7735_status_t st7735_fill_triangle(st7735_t *dev,
                                     int32_t x0, int32_t y0,
                                     int32_t x1, int32_t y1,
                                     int32_t x2, int32_t y2,
                                     uint16_t color);

/* -------------------------------------------------------------------------- */
/* 1-bpp Monochrome Bitmaps / Icons (SSD1306 / image2cpp horizontal format)   */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Draw 1-bpp row-major MSB-first monochrome bitmap.
 * @details Expects data in horizontal row-major MSB-first format (compatible
 *          with SSD1306 / image2cpp horizontal output), where each row is
 *          padded to whole bytes (`row_bytes = (w + 7) / 8`).
 * @param[in,out]  dev          Pointer to the ST7735 device instance.
 * @param[in]      x            X coordinate of the top-left corner in pixels.
 * @param[in]      y            Y coordinate of the top-left corner in pixels.
 * @param[in]      w            Bitmap width in pixels.
 * @param[in]      h            Bitmap height in pixels.
 * @param[in]      bitmap       Pointer to 1-bpp pixel data buffer.
 * @param[in]      fg           Foreground color (1-bits) in RGB565 format.
 * @param[in]      bg           Background color (0-bits) in RGB565 format.
 * @param[in]      transparent  If true, only 1-bits are drawn (@p fg) and
 *                              0-bits are left untouched; otherwise 0-bits
 *                              are drawn with @p bg.
 * @return Operation status code (`st7735_status_t`).
 */
st7735_status_t st7735_draw_bitmap_1bpp(st7735_t *dev,
                                        uint16_t x, uint16_t y,
                                        uint16_t w, uint16_t h,
                                        const uint8_t *bitmap,
                                        uint16_t fg, uint16_t bg,
                                        bool transparent);

#ifdef __cplusplus
}
#endif

#endif /* ST7735_DRAW_H */