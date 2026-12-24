/**
 * @file    st7735_draw.c
 * @brief   Hardware-independent 2D drawing primitives for ST7735 (pure integer).
 * @details Implements integer-only clipping helpers, RGB565 color blending,
 *          Bresenham lines, polylines, thick and rounded rectangles, vertical
 *          gradients, midpoint circles, scanline-filled triangles, and 1-bpp
 *          monochrome bitmap rendering.
 */

#include "st7735_draw.h"

/* -------------------------------------------------------------------------- */
/* Internal Helpers                                                           */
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
 * @brief  Compute the absolute value of a signed 32-bit integer.
 * @param[in]  v  Input value.
 * @return Non-negative magnitude of @p v.
 */
static inline int32_t iabs32(int32_t v)
{
    return (v < 0) ? -v : v;
}

/**
 * @brief  Swap two signed 32-bit integers in place.
 * @param[in,out]  a  Pointer to the first integer.
 * @param[in,out]  b  Pointer to the second integer.
 */
static inline void swap_i32(int32_t *a, int32_t *b)
{
    const int32_t t = *a;
    *a = *b;
    *b = t;
}

/**
 * @brief  Draw a single pixel clipped to the active display bounds.
 * @details Out-of-bounds coordinates are silently ignored.
 * @param[in,out]  dev    Pointer to the initialized ST7735 device instance.
 * @param[in]      x      X coordinate in pixels.
 * @param[in]      y      Y coordinate in pixels.
 * @param[in]      color  Pixel color in RGB565 format.
 * @return @ref ST7735_OK if clipped or written successfully; otherwise the
 *         status returned by st7735_draw_pixel().
 */
static st7735_status_t plot_clipped(st7735_t *dev,
                                    int32_t x, int32_t y,
                                    uint16_t color)
{
    if ((x < 0) || (y < 0) ||
        (x >= (int32_t)dev->width) || (y >= (int32_t)dev->height))
    {
        return ST7735_OK;
    }
    return st7735_draw_pixel(dev, (uint16_t)x, (uint16_t)y, color);
}

/**
 * @brief  Draw a horizontal line span clipped to the active display bounds.
 * @details Uses 64-bit arithmetic when computing the end coordinate to prevent
 *          signed 32-bit overflow. Non-positive lengths and fully off-screen
 *          spans are silently ignored.
 * @param[in,out]  dev    Pointer to the initialized ST7735 device instance.
 * @param[in]      x      Starting X coordinate in pixels.
 * @param[in]      y      Y coordinate in pixels.
 * @param[in]      len    Span length in pixels.
 * @param[in]      color  Line color in RGB565 format.
 * @return @ref ST7735_OK if clipped or drawn successfully; otherwise the
 *         status returned by st7735_draw_hline().
 */
static st7735_status_t hline_clipped(st7735_t *dev,
                                     int32_t x, int32_t y,
                                     int32_t len, uint16_t color)
{
    if ((len <= 0) || (y < 0) || (y >= (int32_t)dev->height) ||
        (x >= (int32_t)dev->width))
    {
        return ST7735_OK;
    }

    const int64_t x1_64 = (int64_t)x + (int64_t)len - 1;
    if (x1_64 < 0)
    {
        return ST7735_OK;
    }

    const int32_t x0 = (x < 0) ? 0 : x;
    const int32_t x1 = (x1_64 >= (int64_t)dev->width)
                       ? ((int32_t)dev->width - 1)
                       : (int32_t)x1_64;
    if (x1 < x0)
    {
        return ST7735_OK;
    }

    return st7735_draw_hline(dev, (uint16_t)x0, (uint16_t)y,
                             (uint16_t)(x1 - x0 + 1), color);
}

/**
 * @brief  Draw a vertical line span clipped to the active display bounds.
 * @details Uses 64-bit arithmetic when computing the end coordinate to prevent
 *          signed 32-bit overflow. Non-positive lengths and fully off-screen
 *          spans are silently ignored.
 * @param[in,out]  dev    Pointer to the initialized ST7735 device instance.
 * @param[in]      x      X coordinate in pixels.
 * @param[in]      y      Starting Y coordinate in pixels.
 * @param[in]      len    Span length in pixels.
 * @param[in]      color  Line color in RGB565 format.
 * @return @ref ST7735_OK if clipped or drawn successfully; otherwise the
 *         status returned by st7735_draw_vline().
 */
static st7735_status_t vline_clipped(st7735_t *dev,
                                     int32_t x, int32_t y,
                                     int32_t len, uint16_t color)
{
    if ((len <= 0) || (x < 0) || (x >= (int32_t)dev->width) ||
        (y >= (int32_t)dev->height))
    {
        return ST7735_OK;
    }

    const int64_t y1_64 = (int64_t)y + (int64_t)len - 1;
    if (y1_64 < 0)
    {
        return ST7735_OK;
    }

    const int32_t y0 = (y < 0) ? 0 : y;
    const int32_t y1 = (y1_64 >= (int64_t)dev->height)
                       ? ((int32_t)dev->height - 1)
                       : (int32_t)y1_64;
    if (y1 < y0)
    {
        return ST7735_OK;
    }

    return st7735_draw_vline(dev, (uint16_t)x, (uint16_t)y0,
                             (uint16_t)(y1 - y0 + 1), color);
}

/**
 * @brief  Fill a rectangle clipped to the active display bounds.
 * @details Uses 64-bit arithmetic when computing the bottom-right corner to
 *          prevent signed 32-bit overflow. Non-positive dimensions and fully
 *          off-screen rectangles are silently ignored.
 * @param[in,out]  dev    Pointer to the initialized ST7735 device instance.
 * @param[in]      x      X coordinate of the top-left corner in pixels.
 * @param[in]      y      Y coordinate of the top-left corner in pixels.
 * @param[in]      w      Rectangle width in pixels.
 * @param[in]      h      Rectangle height in pixels.
 * @param[in]      color  Fill color in RGB565 format.
 * @return @ref ST7735_OK if clipped or filled successfully; otherwise the
 *         status returned by st7735_fill_rect().
 */
static st7735_status_t fill_rect_clipped(st7735_t *dev,
                                         int32_t x, int32_t y,
                                         int32_t w, int32_t h,
                                         uint16_t color)
{
    if ((w <= 0) || (h <= 0) ||
        (x >= (int32_t)dev->width) || (y >= (int32_t)dev->height))
    {
        return ST7735_OK;
    }

    const int64_t x1_64 = (int64_t)x + (int64_t)w - 1;
    const int64_t y1_64 = (int64_t)y + (int64_t)h - 1;
    if ((x1_64 < 0) || (y1_64 < 0))
    {
        return ST7735_OK;
    }

    const int32_t x0 = (x < 0) ? 0 : x;
    const int32_t y0 = (y < 0) ? 0 : y;
    const int32_t x1 = (x1_64 >= (int64_t)dev->width)
                       ? ((int32_t)dev->width - 1)
                       : (int32_t)x1_64;
    const int32_t y1 = (y1_64 >= (int64_t)dev->height)
                       ? ((int32_t)dev->height - 1)
                       : (int32_t)y1_64;
    if ((x1 < x0) || (y1 < y0))
    {
        return ST7735_OK;
    }

    return st7735_fill_rect(dev, (uint16_t)x0, (uint16_t)y0,
                            (uint16_t)(x1 - x0 + 1),
                            (uint16_t)(y1 - y0 + 1), color);
}

/**
 * @brief  Rasterize selected circular arc quadrants using the midpoint algorithm.
 * @note   Does not plot the four cardinal axis points `(cx, cy +/- r)` and
 *         `(cx +/- r, cy)`.
 * @param[in,out]  dev          Pointer to the initialized ST7735 device instance.
 * @param[in]      cx           Center X coordinate in pixels.
 * @param[in]      cy           Center Y coordinate in pixels.
 * @param[in]      r            Circle radius in pixels.
 * @param[in]      corner_mask  Bitmask selecting quadrants to draw:
 *                              - bit 0 (`0x01`): top-left (TL)
 *                              - bit 1 (`0x02`): top-right (TR)
 *                              - bit 2 (`0x04`): bottom-right (BR)
 *                              - bit 3 (`0x08`): bottom-left (BL)
 * @param[in]      color        Outline color in RGB565 format.
 * @return @ref ST7735_OK on success, or the first error returned while plotting.
 */
/* corner_mask: bit0=TL, bit1=TR, bit2=BR, bit3=BL */
static st7735_status_t draw_circle_quadrants(st7735_t *dev,
                                             int32_t cx, int32_t cy,
                                             uint16_t r,
                                             uint8_t corner_mask,
                                             uint16_t color)
{
    int32_t f     = 1 - (int32_t)r;
    int32_t ddF_x = 1;
    int32_t ddF_y = -2 * (int32_t)r;
    int32_t x     = 0;
    int32_t y     = (int32_t)r;
    st7735_status_t st = ST7735_OK;

    while (x < y)
    {
        if (f >= 0)
        {
            --y;
            ddF_y += 2;
            f     += ddF_y;
        }
        ++x;
        ddF_x += 2;
        f     += ddF_x;

        if ((corner_mask & 0x04U) != 0U)
        {
            st = plot_clipped(dev, cx + x, cy + y, color);
            if (st != ST7735_OK) { return st; }
            st = plot_clipped(dev, cx + y, cy + x, color);
            if (st != ST7735_OK) { return st; }
        }
        if ((corner_mask & 0x02U) != 0U)
        {
            st = plot_clipped(dev, cx + x, cy - y, color);
            if (st != ST7735_OK) { return st; }
            st = plot_clipped(dev, cx + y, cy - x, color);
            if (st != ST7735_OK) { return st; }
        }
        if ((corner_mask & 0x01U) != 0U)
        {
            st = plot_clipped(dev, cx - y, cy - x, color);
            if (st != ST7735_OK) { return st; }
            st = plot_clipped(dev, cx - x, cy - y, color);
            if (st != ST7735_OK) { return st; }
        }
        if ((corner_mask & 0x08U) != 0U)
        {
            st = plot_clipped(dev, cx - y, cy + x, color);
            if (st != ST7735_OK) { return st; }
            st = plot_clipped(dev, cx - x, cy + y, color);
            if (st != ST7735_OK) { return st; }
        }
    }

    return ST7735_OK;
}

/**
 * @brief  Fill top and/or bottom circular halves using horizontal midpoint spans.
 * @details Supports extending each span horizontally by @p delta pixels to fill
 *          rounded rectangle end caps without redundant draw calls. Does not
 *          draw the center row at @p cy.
 * @param[in,out]  dev        Pointer to the initialized ST7735 device instance.
 * @param[in]      cx         Left arc center X coordinate in pixels.
 * @param[in]      cy         Center Y coordinate in pixels.
 * @param[in]      r          Arc radius in pixels.
 * @param[in]      half_mask  Bitmask selecting halves to fill:
 *                            - bit 0 (`0x01`): top half
 *                            - bit 1 (`0x02`): bottom half
 * @param[in]      delta      Additional width added to each horizontal span (px).
 * @param[in]      color      Fill color in RGB565 format.
 * @return @ref ST7735_OK on success, or the first error returned by hline_clipped().
 */
/* half_mask: bit0=top half, bit1=bottom half; delta extends center span width */
static st7735_status_t fill_circle_halves_h(st7735_t *dev,
                                            int32_t cx, int32_t cy,
                                            uint16_t r,
                                            uint8_t half_mask,
                                            int32_t delta,
                                            uint16_t color)
{
    int32_t f     = 1 - (int32_t)r;
    int32_t ddF_x = 1;
    int32_t ddF_y = -2 * (int32_t)r;
    int32_t x     = 0;
    int32_t y     = (int32_t)r;
    int32_t px    = x;
    int32_t py    = y;
    st7735_status_t st = ST7735_OK;

    while (x < y)
    {
        if (f >= 0)
        {
            --y;
            ddF_y += 2;
            f     += ddF_y;
        }
        ++x;
        ddF_x += 2;
        f     += ddF_x;

        if (x < (y + 1))
        {
            const int32_t span_w = 2 * y + 1 + delta;
            if ((half_mask & 0x01U) != 0U)
            {
                st = hline_clipped(dev, cx - y, cy - x, span_w, color);
                if (st != ST7735_OK) { return st; }
            }
            if ((half_mask & 0x02U) != 0U)
            {
                st = hline_clipped(dev, cx - y, cy + x, span_w, color);
                if (st != ST7735_OK) { return st; }
            }
        }
        if (y != py)
        {
            const int32_t span_w = 2 * px + 1 + delta;
            if ((half_mask & 0x01U) != 0U)
            {
                st = hline_clipped(dev, cx - px, cy - py, span_w, color);
                if (st != ST7735_OK) { return st; }
            }
            if ((half_mask & 0x02U) != 0U)
            {
                st = hline_clipped(dev, cx - px, cy + py, span_w, color);
                if (st != ST7735_OK) { return st; }
            }
            py = y;
        }
        px = x;
    }

    return ST7735_OK;
}

/* -------------------------------------------------------------------------- */
/* Color Utilities                                                            */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Linearly blend two RGB565 colors using rounded integer arithmetic.
 * @param[in]  c0  Start color in RGB565 format.
 * @param[in]  c1  End color in RGB565 format.
 * @param[in]  t   Blend factor (0 = @p c0, 255 = @p c1).
 * @return Blended RGB565 color.
 */
uint16_t st7735_color_lerp(uint16_t c0, uint16_t c1, uint8_t t)
{
    const uint32_t r0 = (uint32_t)((c0 >> 11U) & 0x1FU);
    const uint32_t g0 = (uint32_t)((c0 >> 5U)  & 0x3FU);
    const uint32_t b0 = (uint32_t)(c0          & 0x1FU);

    const uint32_t r1 = (uint32_t)((c1 >> 11U) & 0x1FU);
    const uint32_t g1 = (uint32_t)((c1 >> 5U)  & 0x3FU);
    const uint32_t b1 = (uint32_t)(c1          & 0x1FU);

    const uint32_t wt  = (uint32_t)t;
    const uint32_t inv = 255U - wt;

    const uint32_t r = (r0 * inv + r1 * wt + 127U) / 255U;
    const uint32_t g = (g0 * inv + g1 * wt + 127U) / 255U;
    const uint32_t b = (b0 * inv + b1 * wt + 127U) / 255U;

    return (uint16_t)((r << 11U) | (g << 5U) | b);
}

/* -------------------------------------------------------------------------- */
/* Lines & Polylines                                                          */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Draw a clipped line between `(x0, y0)` and `(x1, y1)`.
 * @details Uses fast clipped hline/vline paths for axis-aligned segments and
 *          the integer Bresenham algorithm for diagonal segments.
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      x0     Start X coordinate in pixels.
 * @param[in]      y0     Start Y coordinate in pixels.
 * @param[in]      x1     End X coordinate in pixels.
 * @param[in]      y1     End Y coordinate in pixels.
 * @param[in]      color  Line color in RGB565 format.
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_NULL if @p dev is NULL,
 *         @ref ST7735_ERR_NOT_INIT if uninitialized, or a propagated I/O error.
 */
st7735_status_t st7735_draw_line(st7735_t *dev,
                                 int32_t x0, int32_t y0,
                                 int32_t x1, int32_t y1,
                                 uint16_t color)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }

    /* Fast paths for axis-aligned segments */
    if (y0 == y1)
    {
        if (x0 > x1) { swap_i32(&x0, &x1); }
        return hline_clipped(dev, x0, y0, x1 - x0 + 1, color);
    }
    if (x0 == x1)
    {
        if (y0 > y1) { swap_i32(&y0, &y1); }
        return vline_clipped(dev, x0, y0, y1 - y0 + 1, color);
    }

    const int32_t dx =  iabs32(x1 - x0);
    const int32_t dy = -iabs32(y1 - y0);
    const int32_t sx = (x0 < x1) ? 1 : -1;
    const int32_t sy = (y0 < y1) ? 1 : -1;
    int32_t err = dx + dy;

    for (;;)
    {
        st = plot_clipped(dev, x0, y0, color);
        if (st != ST7735_OK)
        {
            return st;
        }
        if ((x0 == x1) && (y0 == y1))
        {
            break;
        }

        const int32_t e2 = 2 * err;
        if (e2 >= dy)
        {
            err += dy;
            x0  += sx;
        }
        if (e2 <= dx)
        {
            err += dx;
            y0  += sy;
        }
    }

    return ST7735_OK;
}

/**
 * @brief  Draw connected line segments through an array of vertices.
 * @details If @p count is less than 2, nothing is drawn and @ref ST7735_OK is
 *          returned (after validating @p dev and @p pts).
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      pts    Pointer to the vertex array.
 * @param[in]      count  Number of vertices in @p pts.
 * @param[in]      color  Line color in RGB565 format.
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_NULL if @p dev or @p pts
 *         is NULL, @ref ST7735_ERR_NOT_INIT if uninitialized, or a propagated error.
 */
st7735_status_t st7735_draw_polyline(st7735_t *dev,
                                     const st7735_point_t *pts,
                                     size_t count,
                                     uint16_t color)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }
    if (pts == NULL)
    {
        return ST7735_ERR_NULL;
    }
    if (count < 2U)
    {
        return ST7735_OK;
    }

    for (size_t i = 0U; i < (count - 1U); ++i)
    {
        st = st7735_draw_line(dev,
                              (int32_t)pts[i].x, (int32_t)pts[i].y,
                              (int32_t)pts[i + 1U].x, (int32_t)pts[i + 1U].y,
                              color);
        if (st != ST7735_OK)
        {
            return st;
        }
    }

    return ST7735_OK;
}

/* -------------------------------------------------------------------------- */
/* Rectangles & Rounded Rectangles                                            */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Draw a rectangular outline with inward border thickness.
 * @details If `thickness * 2 >= w` or `thickness * 2 >= h`, the entire
 *          rectangle is filled with @p color.
 * @param[in,out]  dev        Pointer to the ST7735 device instance.
 * @param[in]      x          X coordinate of the top-left corner in pixels.
 * @param[in]      y          Y coordinate of the top-left corner in pixels.
 * @param[in]      w          Rectangle width in pixels.
 * @param[in]      h          Rectangle height in pixels.
 * @param[in]      thickness  Inward border thickness in pixels.
 * @param[in]      color      Border color in RGB565 format.
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_NULL if @p dev is NULL,
 *         @ref ST7735_ERR_NOT_INIT if uninitialized, @ref ST7735_ERR_PARAM if
 *         @p w, @p h, or @p thickness is 0, or a propagated I/O error.
 */
st7735_status_t st7735_draw_rect_thick(st7735_t *dev,
                                       uint16_t x, uint16_t y,
                                       uint16_t w, uint16_t h,
                                       uint16_t thickness,
                                       uint16_t color)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }
    if ((w == 0U) || (h == 0U) || (thickness == 0U))
    {
        return ST7735_ERR_PARAM;
    }

    if (((uint32_t)thickness * 2U >= (uint32_t)w) ||
        ((uint32_t)thickness * 2U >= (uint32_t)h))
    {
        return fill_rect_clipped(dev, (int32_t)x, (int32_t)y,
                                 (int32_t)w, (int32_t)h, color);
    }

    const int32_t ix = (int32_t)x;
    const int32_t iy = (int32_t)y;
    const int32_t iw = (int32_t)w;
    const int32_t ih = (int32_t)h;
    const int32_t it = (int32_t)thickness;

    st = fill_rect_clipped(dev, ix, iy, iw, it, color);
    if (st != ST7735_OK) { return st; }

    st = fill_rect_clipped(dev, ix, iy + ih - it, iw, it, color);
    if (st != ST7735_OK) { return st; }

    st = fill_rect_clipped(dev, ix, iy + it, it, ih - 2 * it, color);
    if (st != ST7735_OK) { return st; }

    return fill_rect_clipped(dev, ix + iw - it, iy + it, it, ih - 2 * it, color);
}

/**
 * @brief  Draw a 1-pixel rounded rectangle outline.
 * @details Clamps @p r to `min(w, h) / 2`. When the resulting radius is 0,
 *          delegates to st7735_draw_rect_thick() with thickness 1.
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      x      X coordinate of the top-left corner in pixels.
 * @param[in]      y      Y coordinate of the top-left corner in pixels.
 * @param[in]      w      Rectangle width in pixels.
 * @param[in]      h      Rectangle height in pixels.
 * @param[in]      r      Corner radius in pixels (clamped automatically).
 * @param[in]      color  Outline color in RGB565 format.
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_NULL if @p dev is NULL,
 *         @ref ST7735_ERR_NOT_INIT if uninitialized, @ref ST7735_ERR_PARAM if
 *         @p w or @p h is 0, or a propagated I/O error.
 */
st7735_status_t st7735_draw_round_rect(st7735_t *dev,
                                       uint16_t x, uint16_t y,
                                       uint16_t w, uint16_t h,
                                       uint16_t r,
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

    const uint16_t max_r = ((w < h) ? w : h) / 2U;
    if (r > max_r)
    {
        r = max_r;
    }
    if (r == 0U)
    {
        return st7735_draw_rect_thick(dev, x, y, w, h, 1U, color);
    }

    const int32_t ix = (int32_t)x;
    const int32_t iy = (int32_t)y;
    const int32_t iw = (int32_t)w;
    const int32_t ih = (int32_t)h;
    const int32_t ir = (int32_t)r;

    /* Straight sides */
    st = hline_clipped(dev, ix + ir, iy, iw - 2 * ir, color);
    if (st != ST7735_OK) { return st; }
    st = hline_clipped(dev, ix + ir, iy + ih - 1, iw - 2 * ir, color);
    if (st != ST7735_OK) { return st; }
    st = vline_clipped(dev, ix, iy + ir, ih - 2 * ir, color);
    if (st != ST7735_OK) { return st; }
    st = vline_clipped(dev, ix + iw - 1, iy + ir, ih - 2 * ir, color);
    if (st != ST7735_OK) { return st; }

    /* Four corner arcs */
    st = draw_circle_quadrants(dev, ix + ir, iy + ir, r, 0x01U, color);
    if (st != ST7735_OK) { return st; }
    st = draw_circle_quadrants(dev, ix + iw - ir - 1, iy + ir, r, 0x02U, color);
    if (st != ST7735_OK) { return st; }
    st = draw_circle_quadrants(dev, ix + iw - ir - 1, iy + ih - ir - 1,
                               r, 0x04U, color);
    if (st != ST7735_OK) { return st; }
    return draw_circle_quadrants(dev, ix + ir, iy + ih - ir - 1,
                                 r, 0x08U, color);
}

/**
 * @brief  Draw a filled rounded rectangle.
 * @details Clamps @p r to `min(w, h) / 2`. When the resulting radius is 0,
 *          delegates to fill_rect_clipped().
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      x      X coordinate of the top-left corner in pixels.
 * @param[in]      y      Y coordinate of the top-left corner in pixels.
 * @param[in]      w      Rectangle width in pixels.
 * @param[in]      h      Rectangle height in pixels.
 * @param[in]      r      Corner radius in pixels (clamped automatically).
 * @param[in]      color  Fill color in RGB565 format.
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_NULL if @p dev is NULL,
 *         @ref ST7735_ERR_NOT_INIT if uninitialized, @ref ST7735_ERR_PARAM if
 *         @p w or @p h is 0, or a propagated I/O error.
 */
st7735_status_t st7735_fill_round_rect(st7735_t *dev,
                                       uint16_t x, uint16_t y,
                                       uint16_t w, uint16_t h,
                                       uint16_t r,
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

    const uint16_t max_r = ((w < h) ? w : h) / 2U;
    if (r > max_r)
    {
        r = max_r;
    }
    if (r == 0U)
    {
        return fill_rect_clipped(dev, (int32_t)x, (int32_t)y,
                                 (int32_t)w, (int32_t)h, color);
    }

    const int32_t ix    = (int32_t)x;
    const int32_t iy    = (int32_t)y;
    const int32_t iw    = (int32_t)w;
    const int32_t ih    = (int32_t)h;
    const int32_t ir    = (int32_t)r;
    const int32_t mid_h = ih - 2 * ir;
    const int32_t delta = iw - 2 * ir - 1;

    if (mid_h > 0)
    {
        st = fill_rect_clipped(dev, ix, iy + ir, iw, mid_h, color);
        if (st != ST7735_OK) { return st; }
    }

    st = fill_circle_halves_h(dev, ix + ir, iy + ir, r, 0x01U, delta, color);
    if (st != ST7735_OK) { return st; }

    return fill_circle_halves_h(dev, ix + ir, iy + ih - 1 - ir,
                                r, 0x02U, delta, color);
}

/**
 * @brief  Fill a rectangle with a vertical RGB565 linear gradient.
 * @details When @p h is 1, draws a single horizontal line using @p top_color.
 * @param[in,out]  dev        Pointer to the ST7735 device instance.
 * @param[in]      x          X coordinate of the top-left corner in pixels.
 * @param[in]      y          Y coordinate of the top-left corner in pixels.
 * @param[in]      w          Rectangle width in pixels.
 * @param[in]      h          Rectangle height in pixels.
 * @param[in]      top_color  Start color at the top row in RGB565 format.
 * @param[in]      bot_color  End color at the bottom row in RGB565 format.
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_NULL if @p dev is NULL,
 *         @ref ST7735_ERR_NOT_INIT if uninitialized, @ref ST7735_ERR_PARAM if
 *         @p w or @p h is 0, or a propagated I/O error.
 */
st7735_status_t st7735_fill_gradient_v(st7735_t *dev,
                                       uint16_t x, uint16_t y,
                                       uint16_t w, uint16_t h,
                                       uint16_t top_color,
                                       uint16_t bot_color)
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
    if (h == 1U)
    {
        return hline_clipped(dev, (int32_t)x, (int32_t)y,
                             (int32_t)w, top_color);
    }

    for (uint16_t row = 0U; row < h; ++row)
    {
        const uint8_t  t = (uint8_t)(((uint32_t)row * 255U) /
                                     (uint32_t)(h - 1U));
        const uint16_t c = st7735_color_lerp(top_color, bot_color, t);
        st = hline_clipped(dev, (int32_t)x, (int32_t)y + (int32_t)row,
                           (int32_t)w, c);
        if (st != ST7735_OK)
        {
            return st;
        }
    }

    return ST7735_OK;
}

/* -------------------------------------------------------------------------- */
/* Circles                                                                    */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Draw a clipped circle outline using the midpoint algorithm.
 * @details Plots a single pixel when @p r is 0.
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      cx     Center X coordinate in pixels.
 * @param[in]      cy     Center Y coordinate in pixels.
 * @param[in]      r      Circle radius in pixels.
 * @param[in]      color  Outline color in RGB565 format.
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_NULL if @p dev is NULL,
 *         @ref ST7735_ERR_NOT_INIT if uninitialized, or a propagated I/O error.
 */
st7735_status_t st7735_draw_circle(st7735_t *dev,
                                   int32_t cx, int32_t cy,
                                   uint16_t r,
                                   uint16_t color)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }
    if (r == 0U)
    {
        return plot_clipped(dev, cx, cy, color);
    }

    const int32_t ir = (int32_t)r;
    st = plot_clipped(dev, cx, cy + ir, color);
    if (st != ST7735_OK) { return st; }
    st = plot_clipped(dev, cx, cy - ir, color);
    if (st != ST7735_OK) { return st; }
    st = plot_clipped(dev, cx + ir, cy, color);
    if (st != ST7735_OK) { return st; }
    st = plot_clipped(dev, cx - ir, cy, color);
    if (st != ST7735_OK) { return st; }

    return draw_circle_quadrants(dev, cx, cy, r, 0x0FU, color);
}

/**
 * @brief  Draw a clipped filled circle using horizontal midpoint spans.
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      cx     Center X coordinate in pixels.
 * @param[in]      cy     Center Y coordinate in pixels.
 * @param[in]      r      Circle radius in pixels.
 * @param[in]      color  Fill color in RGB565 format.
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_NULL if @p dev is NULL,
 *         @ref ST7735_ERR_NOT_INIT if uninitialized, or a propagated I/O error.
 */
st7735_status_t st7735_fill_circle(st7735_t *dev,
                                   int32_t cx, int32_t cy,
                                   uint16_t r,
                                   uint16_t color)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }

    const int32_t ir = (int32_t)r;
    st = hline_clipped(dev, cx - ir, cy, 2 * ir + 1, color);
    if (st != ST7735_OK)
    {
        return st;
    }
    if (r == 0U)
    {
        return ST7735_OK;
    }

    return fill_circle_halves_h(dev, cx, cy, r, 0x03U, 0, color);
}

/* -------------------------------------------------------------------------- */
/* Triangles                                                                  */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Draw a clipped triangle outline by connecting its three vertices.
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      x0     First vertex X coordinate in pixels.
 * @param[in]      y0     First vertex Y coordinate in pixels.
 * @param[in]      x1     Second vertex X coordinate in pixels.
 * @param[in]      y1     Second vertex Y coordinate in pixels.
 * @param[in]      x2     Third vertex X coordinate in pixels.
 * @param[in]      y2     Third vertex Y coordinate in pixels.
 * @param[in]      color  Outline color in RGB565 format.
 * @return @ref ST7735_OK on success, or the first error returned by st7735_draw_line().
 */
st7735_status_t st7735_draw_triangle(st7735_t *dev,
                                     int32_t x0, int32_t y0,
                                     int32_t x1, int32_t y1,
                                     int32_t x2, int32_t y2,
                                     uint16_t color)
{
    st7735_status_t st;

    st = st7735_draw_line(dev, x0, y0, x1, y1, color);
    if (st != ST7735_OK) { return st; }

    st = st7735_draw_line(dev, x1, y1, x2, y2, color);
    if (st != ST7735_OK) { return st; }

    return st7735_draw_line(dev, x2, y2, x0, y0, color);
}

/**
 * @brief  Fill a clipped triangle using a pure-integer scanline rasterizer.
 * @details Sorts vertices by ascending Y coordinate, handles degenerate
 *          collinear-horizontal triangles directly, and fills the upper and
 *          lower halves with clipped horizontal spans.
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      x0     First vertex X coordinate in pixels.
 * @param[in]      y0     First vertex Y coordinate in pixels.
 * @param[in]      x1     Second vertex X coordinate in pixels.
 * @param[in]      y1     Second vertex Y coordinate in pixels.
 * @param[in]      x2     Third vertex X coordinate in pixels.
 * @param[in]      y2     Third vertex Y coordinate in pixels.
 * @param[in]      color  Fill color in RGB565 format.
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_NULL if @p dev is NULL,
 *         @ref ST7735_ERR_NOT_INIT if uninitialized, or a propagated I/O error.
 */
st7735_status_t st7735_fill_triangle(st7735_t *dev,
                                     int32_t x0, int32_t y0,
                                     int32_t x1, int32_t y1,
                                     int32_t x2, int32_t y2,
                                     uint16_t color)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }

    /* Sort vertices by Y ascending (y0 <= y1 <= y2) */
    if (y0 > y1) { swap_i32(&y0, &y1); swap_i32(&x0, &x1); }
    if (y1 > y2) { swap_i32(&y1, &y2); swap_i32(&x1, &x2); }
    if (y0 > y1) { swap_i32(&y0, &y1); swap_i32(&x0, &x1); }

    /* Degenerate horizontal triangle */
    if (y0 == y2)
    {
        int32_t min_x = x0;
        int32_t max_x = x0;
        if (x1 < min_x) { min_x = x1; } else if (x1 > max_x) { max_x = x1; }
        if (x2 < min_x) { min_x = x2; } else if (x2 > max_x) { max_x = x2; }
        return hline_clipped(dev, min_x, y0, max_x - min_x + 1, color);
    }

    const int32_t dx01 = x1 - x0;
    const int32_t dy01 = y1 - y0;
    const int32_t dx02 = x2 - x0;
    const int32_t dy02 = y2 - y0;
    const int32_t dx12 = x2 - x1;
    const int32_t dy12 = y2 - y1;
    int32_t sa = 0;
    int32_t sb = 0;

    const int32_t last = (y1 == y2) ? y1 : (y1 - 1);
    int32_t y;

    /* Upper half */
    for (y = y0; y <= last; ++y)
    {
        int32_t a = x0 + ((dy01 != 0) ? (sa / dy01) : 0);
        int32_t b = x0 + (sb / dy02);
        sa += dx01;
        sb += dx02;
        if (a > b) { swap_i32(&a, &b); }
        st = hline_clipped(dev, a, y, b - a + 1, color);
        if (st != ST7735_OK) { return st; }
    }

    /* Lower half */
    sa = dx12 * (y - y1);
    sb = dx02 * (y - y0);
    for (; y <= y2; ++y)
    {
        int32_t a = x1 + ((dy12 != 0) ? (sa / dy12) : 0);
        int32_t b = x0 + (sb / dy02);
        sa += dx12;
        sb += dx02;
        if (a > b) { swap_i32(&a, &b); }
        st = hline_clipped(dev, a, y, b - a + 1, color);
        if (st != ST7735_OK) { return st; }
    }

    return ST7735_OK;
}

/* -------------------------------------------------------------------------- */
/* 1-bpp Monochrome Bitmaps / Icons                                           */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Render a 1-bpp row-major MSB-first monochrome bitmap.
 * @details Rows are padded to whole bytes (`row_bytes = (w + 7) / 8`). Drawing
 *          is clipped to the active display bounds. In transparent mode,
 *          contiguous 1-bit runs are batched into st7735_draw_hline() calls.
 *          In opaque mode, pixels are streamed through a single GRAM window
 *          using a 32-pixel (64-byte) stack buffer.
 * @param[in,out]  dev          Pointer to the ST7735 device instance.
 * @param[in]      x            X coordinate of the top-left corner in pixels.
 * @param[in]      y            Y coordinate of the top-left corner in pixels.
 * @param[in]      w            Bitmap width in pixels.
 * @param[in]      h            Bitmap height in pixels.
 * @param[in]      bitmap       Pointer to the 1-bpp bitmap buffer.
 * @param[in]      fg           Foreground color (1-bits) in RGB565 format.
 * @param[in]      bg           Background color (0-bits) in RGB565 format.
 * @param[in]      transparent  If true, leaves 0-bits untouched.
 * @return @ref ST7735_OK on success (including fully off-screen origin),
 *         @ref ST7735_ERR_NULL if @p dev or @p bitmap is NULL,
 *         @ref ST7735_ERR_NOT_INIT if uninitialized, @ref ST7735_ERR_PARAM if
 *         @p w or @p h is 0, or a propagated I/O error.
 */
st7735_status_t st7735_draw_bitmap_1bpp(st7735_t *dev,
                                        uint16_t x, uint16_t y,
                                        uint16_t w, uint16_t h,
                                        const uint8_t *bitmap,
                                        uint16_t fg, uint16_t bg,
                                        bool transparent)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }
    if (bitmap == NULL)
    {
        return ST7735_ERR_NULL;
    }
    if ((w == 0U) || (h == 0U))
    {
        return ST7735_ERR_PARAM;
    }
    if ((x >= dev->width) || (y >= dev->height))
    {
        return ST7735_OK;
    }

    const size_t   row_bytes = (size_t)(((uint32_t)w + 7U) / 8U);
    const uint16_t vis_w = (w > (uint16_t)(dev->width - x))
                           ? (uint16_t)(dev->width - x) : w;
    const uint16_t vis_h = (h > (uint16_t)(dev->height - y))
                           ? (uint16_t)(dev->height - y) : h;

    if (transparent)
    {
        for (uint16_t row = 0U; row < vis_h; ++row)
        {
            const uint8_t *row_ptr = &bitmap[(size_t)row * row_bytes];
            uint16_t col = 0U;

            while (col < vis_w)
            {
                while ((col < vis_w) &&
                       ((row_ptr[col >> 3U] & (uint8_t)(0x80U >> (col & 7U))) == 0U))
                {
                    ++col;
                }
                const uint16_t run_start = col;
                while ((col < vis_w) &&
                       ((row_ptr[col >> 3U] & (uint8_t)(0x80U >> (col & 7U))) != 0U))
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
                    if (st != ST7735_OK) { return st; }
                }
            }
        }
        return ST7735_OK;
    }

    /* Opaque mode: single window + compact 64-byte stack chunk buffer */
    st = st7735_set_window(dev, x, y, vis_w, vis_h);
    if (st != ST7735_OK)
    {
        return st;
    }

    uint16_t buf[32];
    size_t   used = 0U;

    for (uint16_t row = 0U; row < vis_h; ++row)
    {
        const uint8_t *row_ptr = &bitmap[(size_t)row * row_bytes];
        for (uint16_t col = 0U; col < vis_w; ++col)
        {
            const bool set = (row_ptr[col >> 3U] &
                              (uint8_t)(0x80U >> (col & 7U))) != 0U;
            buf[used++] = set ? fg : bg;
            if (used == (sizeof(buf) / sizeof(buf[0])))
            {
                st = st7735_push_rgb565(dev, buf, used);
                if (st != ST7735_OK) { return st; }
                used = 0U;
            }
        }
    }

    if (used > 0U)
    {
        return st7735_push_rgb565(dev, buf, used);
    }

    return ST7735_OK;
}