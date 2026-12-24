/**
 * @file    st7735_ui.c
 * @brief   Hardware-independent mini-UI widgets for ST7735 displays.
 * @details Implements integer-only UI widgets on top of `st7735`, `st7735_gfx`,
 *          and `st7735_draw`: aligned text, headers, rounded panels, badges,
 *          progress bars, horizontal sliders, toggle switches, bar charts, and
 *          sparkline plots.
 */

#include "st7735_ui.h"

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
 * @brief  Map a signed sample value onto a vertical pixel coordinate.
 * @details Clamps @p val to `[min_val, max_val]` and scales it linearly in
 *          64-bit integer arithmetic with an inverted Y axis so @p max_val
 *          maps to @p py and @p min_val maps to `py + ph - 1`.
 * @pre    `max_val > min_val` and `ph >= 1`.
 * @param[in]  val      Sample value to map.
 * @param[in]  min_val  Lower vertical scale bound.
 * @param[in]  max_val  Upper vertical scale bound.
 * @param[in]  py       Top Y coordinate of the plot area in pixels.
 * @param[in]  ph       Height of the plot area in pixels.
 * @return Mapped screen Y coordinate in pixels.
 */
static int32_t map_sample_y(int32_t val,
                            int32_t min_val, int32_t max_val,
                            uint16_t py, uint16_t ph)
{
    int64_t v = (int64_t)val;
    const int64_t lo    = (int64_t)min_val;
    const int64_t hi    = (int64_t)max_val;
    const int64_t range = hi - lo;

    if (v < lo) { v = lo; }
    if (v > hi) { v = hi; }

    const int64_t span = (int64_t)(ph - 1U);
    const int64_t dy   = ((v - lo) * span) / range;
    return (int32_t)py + (int32_t)(span - dy);
}

/* -------------------------------------------------------------------------- */
/* Text Layout & Chrome                                                       */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Draw single-line text horizontally aligned and vertically centered
 *         inside @p rect.
 * @details Optionally clears @p rect to @p bg before drawing. Horizontal
 *          alignment is applied only when the text width is narrower than
 *          `rect.w`; vertical centering is applied when `font->height < rect.h`.
 * @param[in,out]  dev      Pointer to the ST7735 device instance.
 * @param[in]      rect     Target bounding rectangle.
 * @param[in]      str      NUL-terminated string to render.
 * @param[in]      font     Pointer to the bitmap font descriptor.
 * @param[in]      fg       Text foreground color in RGB565 format.
 * @param[in]      bg       Background color in RGB565 format.
 * @param[in]      align    Horizontal alignment mode.
 * @param[in]      fill_bg  If true, fills @p rect with @p bg before drawing.
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_NULL if @p dev, @p str, or
 *         @p font is NULL, @ref ST7735_ERR_NOT_INIT if uninitialized,
 *         @ref ST7735_ERR_PARAM if `rect.w` or `rect.h` is 0, or a propagated error.
 */
st7735_status_t st7735_ui_draw_text_aligned(st7735_t *dev,
                                            st7735_rect_t rect,
                                            const char *str,
                                            const st7735_font_t *font,
                                            uint16_t fg, uint16_t bg,
                                            st7735_align_t align,
                                            bool fill_bg)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }
    if ((str == NULL) || (font == NULL))
    {
        return ST7735_ERR_NULL;
    }
    if ((rect.w == 0U) || (rect.h == 0U))
    {
        return ST7735_ERR_PARAM;
    }

    if (fill_bg)
    {
        st = st7735_fill_rect(dev, rect.x, rect.y, rect.w, rect.h, bg);
        if (st != ST7735_OK)
        {
            return st;
        }
    }

    const uint16_t tw = st7735_gfx_text_width(str, font);
    uint16_t tx = rect.x;
    uint16_t ty = rect.y;

    if (tw < rect.w)
    {
        if (align == ST7735_ALIGN_CENTER)
        {
            tx = (uint16_t)(rect.x + (rect.w - tw) / 2U);
        }
        else if (align == ST7735_ALIGN_RIGHT)
        {
            tx = (uint16_t)(rect.x + (rect.w - tw));
        }
    }

    if (font->height < rect.h)
    {
        ty = (uint16_t)(rect.y + (rect.h - font->height) / 2U);
    }

    return st7735_gfx_draw_string(dev, tx, ty, str, font, fg, bg, false);
}

/**
 * @brief  Draw a full-width top header bar with title, optional right label,
 *         and a 1-px bottom accent divider.
 * @details Uses a 4-px horizontal inset on left/right edges when space allows.
 * @param[in,out]  dev         Pointer to the ST7735 device instance.
 * @param[in]      height      Total header height in pixels (`2..dev->height`).
 * @param[in]      title       NUL-terminated left-aligned title string.
 * @param[in]      right_text  Optional NUL-terminated right-aligned text (may be NULL).
 * @param[in]      font        Pointer to the bitmap font descriptor.
 * @param[in]      fg          Text foreground color in RGB565 format.
 * @param[in]      bg          Header background color in RGB565 format.
 * @param[in]      accent      Bottom 1-px divider color in RGB565 format.
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_NULL if @p dev, @p title,
 *         or @p font is NULL, @ref ST7735_ERR_NOT_INIT if uninitialized,
 *         @ref ST7735_ERR_PARAM if @p height is `< 2` or `> dev->height`,
 *         or a propagated error.
 */
st7735_status_t st7735_ui_draw_header(st7735_t *dev,
                                      uint16_t height,
                                      const char *title,
                                      const char *right_text,
                                      const st7735_font_t *font,
                                      uint16_t fg, uint16_t bg,
                                      uint16_t accent)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }
    if ((title == NULL) || (font == NULL))
    {
        return ST7735_ERR_NULL;
    }
    if ((height < 2U) || (height > dev->height))
    {
        return ST7735_ERR_PARAM;
    }

    const uint16_t w     = dev->width;
    const uint16_t bar_h = (uint16_t)(height - 1U);

    st = st7735_fill_rect(dev, 0U, 0U, w, bar_h, bg);
    if (st != ST7735_OK) { return st; }

    st = st7735_draw_hline(dev, 0U, bar_h, w, accent);
    if (st != ST7735_OK) { return st; }

    const uint16_t ty = (font->height < bar_h)
                        ? (uint16_t)((bar_h - font->height) / 2U)
                        : 0U;

    st = st7735_gfx_draw_string(dev, (w > 8U) ? 4U : 0U, ty,
                                title, font, fg, bg, false);
    if (st != ST7735_OK) { return st; }

    if (right_text != NULL)
    {
        const uint16_t rw = st7735_gfx_text_width(right_text, font);
        const uint16_t rx = (w > (uint32_t)rw + 4U)
                            ? (uint16_t)(w - 4U - rw)
                            : 0U;
        st = st7735_gfx_draw_string(dev, rx, ty,
                                    right_text, font, fg, bg, false);
    }

    return st;
}

/**
 * @brief  Draw a filled rounded card/panel with an optional 1-px rounded border.
 * @details Skips the outline draw call when @p border equals @p bg.
 * @param[in,out]  dev     Pointer to the ST7735 device instance.
 * @param[in]      rect    Panel bounding rectangle.
 * @param[in]      radius  Corner radius in pixels (clamped by st7735_draw).
 * @param[in]      bg      Panel fill color in RGB565 format.
 * @param[in]      border  Border outline color in RGB565 format.
 * @return Status returned by st7735_fill_round_rect() or st7735_draw_round_rect().
 */
st7735_status_t st7735_ui_draw_panel(st7735_t *dev,
                                     st7735_rect_t rect,
                                     uint16_t radius,
                                     uint16_t bg,
                                     uint16_t border)
{
    st7735_status_t st = st7735_fill_round_rect(dev, rect.x, rect.y,
                                                rect.w, rect.h, radius, bg);
    if ((st != ST7735_OK) || (border == bg))
    {
        return st;
    }

    return st7735_draw_round_rect(dev, rect.x, rect.y,
                                  rect.w, rect.h, radius, border);
}

/**
 * @brief  Draw a compact rounded pill badge auto-sized around @p text.
 * @details Renders the label transparently on top of the filled pill so the
 *          rounded corners remain intact.
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      x      X coordinate of the top-left corner in pixels.
 * @param[in]      y      Y coordinate of the top-left corner in pixels.
 * @param[in]      pad_x  Horizontal inner padding per side in pixels.
 * @param[in]      pad_y  Vertical inner padding per side in pixels.
 * @param[in]      text   NUL-terminated badge label string.
 * @param[in]      font   Pointer to the bitmap font descriptor.
 * @param[in]      fg     Text color in RGB565 format.
 * @param[in]      bg     Pill fill color in RGB565 format.
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_NULL if @p dev, @p text,
 *         or @p font is NULL, @ref ST7735_ERR_NOT_INIT if uninitialized,
 *         @ref ST7735_ERR_PARAM if computed badge dimensions are 0 or exceed
 *         `UINT16_MAX`, or a propagated error.
 */
st7735_status_t st7735_ui_draw_badge(st7735_t *dev,
                                     uint16_t x, uint16_t y,
                                     uint16_t pad_x, uint16_t pad_y,
                                     const char *text,
                                     const st7735_font_t *font,
                                     uint16_t fg, uint16_t bg)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }
    if ((text == NULL) || (font == NULL))
    {
        return ST7735_ERR_NULL;
    }

    const uint32_t tw = (uint32_t)st7735_gfx_text_width(text, font);
    const uint32_t bw = tw + (uint32_t)pad_x * 2U;
    const uint32_t bh = (uint32_t)font->height + (uint32_t)pad_y * 2U;
    if ((bw == 0U) || (bh == 0U) || (bw > 0xFFFFU) || (bh > 0xFFFFU))
    {
        return ST7735_ERR_PARAM;
    }

    const uint16_t r = (uint16_t)(bh / 2U);
    st = st7735_fill_round_rect(dev, x, y, (uint16_t)bw, (uint16_t)bh, r, bg);
    if (st != ST7735_OK)
    {
        return st;
    }

    /* Transparent text keeps rounded pill corners completely intact */
    return st7735_gfx_draw_string_transp(dev,
                                         (uint16_t)(x + pad_x),
                                         (uint16_t)(y + pad_y),
                                         text, font, fg, false);
}

/* -------------------------------------------------------------------------- */
/* Controls & Indicators                                                      */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Draw a horizontal progress bar with optional outer 1-px border.
 * @details Clamps @p value to @p max_value and computes the inner fill width
 *          using 64-bit integer scaling. Set @p draw_border to false on live
 *          updates to redraw only the interior without border flicker.
 * @param[in,out]  dev           Pointer to the ST7735 device instance.
 * @param[in]      rect          Progress bar bounding rectangle (min 3x3 px).
 * @param[in]      value         Current progress value (clamped to @p max_value).
 * @param[in]      max_value     Full-scale value (must be > 0).
 * @param[in]      fill_color    Filled bar color in RGB565 format.
 * @param[in]      track_color   Unfilled track color in RGB565 format.
 * @param[in]      border_color  Outer border color in RGB565 format.
 * @param[in]      draw_border   If true, draws the outer 1-px border first.
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_NULL if @p dev is NULL,
 *         @ref ST7735_ERR_NOT_INIT if uninitialized, @ref ST7735_ERR_PARAM if
 *         `rect.w < 3`, `rect.h < 3`, or @p max_value is 0, or a propagated error.
 */
st7735_status_t st7735_ui_draw_progress_bar(st7735_t *dev,
                                            st7735_rect_t rect,
                                            uint32_t value,
                                            uint32_t max_value,
                                            uint16_t fill_color,
                                            uint16_t track_color,
                                            uint16_t border_color,
                                            bool draw_border)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }
    if ((rect.w < 3U) || (rect.h < 3U) || (max_value == 0U))
    {
        return ST7735_ERR_PARAM;
    }

    if (draw_border)
    {
        st = st7735_draw_rect(dev, rect.x, rect.y, rect.w, rect.h,
                              border_color);
        if (st != ST7735_OK)
        {
            return st;
        }
    }

    if (value > max_value)
    {
        value = max_value;
    }

    const uint16_t inner_x = (uint16_t)(rect.x + 1U);
    const uint16_t inner_y = (uint16_t)(rect.y + 1U);
    const uint16_t inner_w = (uint16_t)(rect.w - 2U);
    const uint16_t inner_h = (uint16_t)(rect.h - 2U);

    const uint16_t fill_w = (uint16_t)(((uint64_t)value * (uint64_t)inner_w) /
                                       (uint64_t)max_value);

    if (fill_w > 0U)
    {
        st = st7735_fill_rect(dev, inner_x, inner_y,
                              fill_w, inner_h, fill_color);
        if (st != ST7735_OK)
        {
            return st;
        }
    }

    if (fill_w < inner_w)
    {
        st = st7735_fill_rect(dev,
                              (uint16_t)(inner_x + fill_w), inner_y,
                              (uint16_t)(inner_w - fill_w), inner_h,
                              track_color);
    }

    return st;
}

/**
 * @brief  Draw a horizontal slider with active track segment and round knob.
 * @details Clears @p rect to @p bg_color, clamps @p value to @p max_value,
 *          draws a rounded inactive track (`4 px` tall when `rect.h >= 8`,
 *          else `2 px`), overlays the active left segment, and renders the
 *          filled circular knob scaled with 64-bit integer arithmetic.
 * @param[in,out]  dev           Pointer to the ST7735 device instance.
 * @param[in]      rect          Slider bounding rectangle (min 6x4 px).
 * @param[in]      value         Current slider value (clamped to @p max_value).
 * @param[in]      max_value     Full-scale value (must be > 0).
 * @param[in]      active_color  Active track color in RGB565 format.
 * @param[in]      track_color   Inactive track color in RGB565 format.
 * @param[in]      knob_color    Knob fill color in RGB565 format.
 * @param[in]      bg_color      Background clear color in RGB565 format.
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_NULL if @p dev is NULL,
 *         @ref ST7735_ERR_NOT_INIT if uninitialized, @ref ST7735_ERR_PARAM if
 *         `rect.w < 6`, `rect.h < 4`, or @p max_value is 0, or a propagated error.
 */
st7735_status_t st7735_ui_draw_slider_h(st7735_t *dev,
                                        st7735_rect_t rect,
                                        uint32_t value,
                                        uint32_t max_value,
                                        uint16_t active_color,
                                        uint16_t track_color,
                                        uint16_t knob_color,
                                        uint16_t bg_color)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }
    if ((rect.w < 6U) || (rect.h < 4U) || (max_value == 0U))
    {
        return ST7735_ERR_PARAM;
    }

    if (value > max_value)
    {
        value = max_value;
    }

    st = st7735_fill_rect(dev, rect.x, rect.y, rect.w, rect.h, bg_color);
    if (st != ST7735_OK) { return st; }

    const uint16_t track_h = (rect.h >= 8U) ? 4U : 2U;
    const uint16_t track_y = (uint16_t)(rect.y + (rect.h - track_h) / 2U);
    const uint16_t knob_r  = (uint16_t)((rect.h - 2U) / 2U);
    const uint16_t x_min   = (uint16_t)(rect.x + knob_r);
    const uint16_t x_max   = (uint16_t)(rect.x + rect.w - 1U - knob_r);
    const uint16_t track_w = (x_max >= x_min)
                             ? (uint16_t)(x_max - x_min + 1U) : 1U;
    const uint16_t travel  = (x_max > x_min)
                             ? (uint16_t)(x_max - x_min) : 0U;

    const uint16_t knob_cx = (uint16_t)(x_min +
                                        (((uint64_t)value * (uint64_t)travel) /
                                         (uint64_t)max_value));
    const int32_t  knob_cy = (int32_t)rect.y + (int32_t)((rect.h - 1U) / 2U);

    /* Inactive track */
    st = st7735_fill_round_rect(dev, x_min, track_y, track_w, track_h,
                                (uint16_t)(track_h / 2U), track_color);
    if (st != ST7735_OK) { return st; }

    /* Active track segment */
    const uint16_t act_w = (uint16_t)(knob_cx - x_min + 1U);
    if (act_w > 0U)
    {
        st = st7735_fill_round_rect(dev, x_min, track_y, act_w, track_h,
                                    (uint16_t)(track_h / 2U), active_color);
        if (st != ST7735_OK) { return st; }
    }

    /* Thumb knob */
    return st7735_fill_circle(dev, (int32_t)knob_cx, knob_cy,
                              knob_r, knob_color);
}

/**
 * @brief  Draw a rounded pill toggle switch (OFF = knob left, ON = knob right).
 * @details Uses a 2-pixel inner margin between the pill edge and the knob.
 * @param[in,out]  dev         Pointer to the ST7735 device instance.
 * @param[in]      x           X coordinate of the top-left corner in pixels.
 * @param[in]      y           Y coordinate of the top-left corner in pixels.
 * @param[in]      w           Switch width in pixels (must be >= 8).
 * @param[in]      h           Switch height in pixels (must be >= 6).
 * @param[in]      on          Switch state (true = ON, false = OFF).
 * @param[in]      on_color    Pill fill color when ON in RGB565 format.
 * @param[in]      off_color   Pill fill color when OFF in RGB565 format.
 * @param[in]      knob_color  Knob fill color in RGB565 format.
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_NULL if @p dev is NULL,
 *         @ref ST7735_ERR_NOT_INIT if uninitialized, @ref ST7735_ERR_PARAM if
 *         `w < 8` or `h < 6`, or a propagated error.
 */
st7735_status_t st7735_ui_draw_toggle(st7735_t *dev,
                                      uint16_t x, uint16_t y,
                                      uint16_t w, uint16_t h,
                                      bool on,
                                      uint16_t on_color,
                                      uint16_t off_color,
                                      uint16_t knob_color)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }
    if ((w < 8U) || (h < 6U))
    {
        return ST7735_ERR_PARAM;
    }

    const uint16_t pill_r = (uint16_t)(h / 2U);
    const uint16_t knob_r = (uint16_t)(pill_r - 2U);
    const int32_t  cy     = (int32_t)y + (int32_t)((h - 1U) / 2U);
    const int32_t  cx     = on
                            ? ((int32_t)x + (int32_t)w - 1 - (int32_t)knob_r - 2)
                            : ((int32_t)x + (int32_t)knob_r + 2);

    st = st7735_fill_round_rect(dev, x, y, w, h, pill_r,
                                on ? on_color : off_color);
    if (st != ST7735_OK)
    {
        return st;
    }

    return st7735_fill_circle(dev, cx, cy, knob_r, knob_color);
}

/* -------------------------------------------------------------------------- */
/* Data Visualization                                                         */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Draw a vertical bar chart inside @p rect.
 * @details Validates that gaps and bars fit within `rect.w` with at least 1 px
 *          per bar. Clears @p rect to @p bg_color, clamps each sample to
 *          @p max_value, skips track drawing when `track_color == bg_color`,
 *          and scales bar heights in 64-bit integer arithmetic.
 * @param[in,out]  dev          Pointer to the ST7735 device instance.
 * @param[in]      rect         Chart bounding rectangle.
 * @param[in]      values       Pointer to array of unsigned sample values.
 * @param[in]      count        Number of bars (must be > 0).
 * @param[in]      max_value    Full-scale value (must be > 0).
 * @param[in]      gap          Horizontal gap between adjacent bars in pixels.
 * @param[in]      bar_color    Filled bar color in RGB565 format.
 * @param[in]      track_color  Unfilled bar track color in RGB565 format.
 * @param[in]      bg_color     Background clear color in RGB565 format.
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_NULL if @p dev or
 *         @p values is NULL, @ref ST7735_ERR_NOT_INIT if uninitialized,
 *         @ref ST7735_ERR_PARAM for invalid geometry/count/max_value or if bars
 *         do not fit horizontally, or a propagated error.
 */
st7735_status_t st7735_ui_draw_bar_chart(st7735_t *dev,
                                         st7735_rect_t rect,
                                         const uint16_t *values,
                                         size_t count,
                                         uint16_t max_value,
                                         uint16_t gap,
                                         uint16_t bar_color,
                                         uint16_t track_color,
                                         uint16_t bg_color)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }
    if (values == NULL)
    {
        return ST7735_ERR_NULL;
    }
    if ((rect.w == 0U) || (rect.h == 0U) || (count == 0U) || (max_value == 0U))
    {
        return ST7735_ERR_PARAM;
    }

    const uint64_t total_gap = (uint64_t)gap * (uint64_t)(count - 1U);
    if (total_gap >= (uint64_t)rect.w)
    {
        return ST7735_ERR_PARAM;
    }

    const uint16_t bar_w = (uint16_t)(((uint64_t)rect.w - total_gap) /
                                      (uint64_t)count);
    if (bar_w == 0U)
    {
        return ST7735_ERR_PARAM;
    }

    st = st7735_fill_rect(dev, rect.x, rect.y, rect.w, rect.h, bg_color);
    if (st != ST7735_OK)
    {
        return st;
    }

    for (size_t i = 0U; i < count; ++i)
    {
        const uint16_t bx = (uint16_t)(rect.x +
                                       (uint32_t)i * ((uint32_t)bar_w + gap));
        const uint16_t v  = (values[i] > max_value) ? max_value : values[i];
        const uint16_t bh = (uint16_t)(((uint64_t)v * (uint64_t)rect.h) /
                                       (uint64_t)max_value);

        if ((track_color != bg_color) && (bh < rect.h))
        {
            st = st7735_fill_rect(dev, bx, rect.y, bar_w,
                                  (uint16_t)(rect.h - bh), track_color);
            if (st != ST7735_OK) { return st; }
        }
        if (bh > 0U)
        {
            st = st7735_fill_rect(dev, bx,
                                  (uint16_t)(rect.y + rect.h - bh),
                                  bar_w, bh, bar_color);
            if (st != ST7735_OK) { return st; }
        }
    }

    return ST7735_OK;
}

/**
 * @brief  Draw a mini oscilloscope-style sparkline plot (pure integer scaling).
 * @details Clears @p rect to @p bg_color. When @p draw_grid is true, draws a
 *          1-px outer border and a dashed horizontal midline, then insets the
 *          plot area by 1 pixel on each side. Connects consecutive scaled
 *          samples using st7735_draw_line().
 * @param[in,out]  dev         Pointer to the ST7735 device instance.
 * @param[in]      rect        Plot bounding rectangle (min 4x4 px).
 * @param[in]      values      Pointer to signed sample array.
 * @param[in]      count       Number of samples (must be >= 2).
 * @param[in]      min_val     Lower vertical scale bound.
 * @param[in]      max_val     Upper vertical scale bound (must be > @p min_val).
 * @param[in]      line_color  Waveform line color in RGB565 format.
 * @param[in]      bg_color    Plot background color in RGB565 format.
 * @param[in]      grid_color  Outer frame and dashed midline color in RGB565 format.
 * @param[in]      draw_grid   If true, draws the outer frame and dashed midline.
 * @return @ref ST7735_OK on success, @ref ST7735_ERR_NULL if @p dev or
 *         @p values is NULL, @ref ST7735_ERR_NOT_INIT if uninitialized,
 *         @ref ST7735_ERR_PARAM if `rect.w < 4`, `rect.h < 4`, `count < 2`,
 *         or `max_val <= min_val`, or a propagated error.
 */
st7735_status_t st7735_ui_draw_sparkline(st7735_t *dev,
                                         st7735_rect_t rect,
                                         const int32_t *values,
                                         size_t count,
                                         int32_t min_val,
                                         int32_t max_val,
                                         uint16_t line_color,
                                         uint16_t bg_color,
                                         uint16_t grid_color,
                                         bool draw_grid)
{
    st7735_status_t st = check_ready(dev);
    if (st != ST7735_OK)
    {
        return st;
    }
    if (values == NULL)
    {
        return ST7735_ERR_NULL;
    }
    if ((rect.w < 4U) || (rect.h < 4U) || (count < 2U) || (max_val <= min_val))
    {
        return ST7735_ERR_PARAM;
    }

    st = st7735_fill_rect(dev, rect.x, rect.y, rect.w, rect.h, bg_color);
    if (st != ST7735_OK) { return st; }

    uint16_t px = rect.x;
    uint16_t py = rect.y;
    uint16_t pw = rect.w;
    uint16_t ph = rect.h;

    if (draw_grid)
    {
        st = st7735_draw_rect(dev, rect.x, rect.y, rect.w, rect.h, grid_color);
        if (st != ST7735_OK) { return st; }

        /* Dashed horizontal midline */
        const uint16_t mid_y = (uint16_t)(rect.y + rect.h / 2U);
        for (uint16_t gx = (uint16_t)(rect.x + 2U);
             gx < (uint16_t)(rect.x + rect.w - 2U);
             gx = (uint16_t)(gx + 4U))
        {
            const uint16_t seg = ((uint32_t)gx + 2U < (uint32_t)rect.x + rect.w - 1U)
                                 ? 2U : 1U;
            st = st7735_draw_hline(dev, gx, mid_y, seg, grid_color);
            if (st != ST7735_OK) { return st; }
        }

        px = (uint16_t)(rect.x + 1U);
        py = (uint16_t)(rect.y + 1U);
        pw = (uint16_t)(rect.w - 2U);
        ph = (uint16_t)(rect.h - 2U);
    }

    int32_t prev_x = (int32_t)px;
    int32_t prev_y = map_sample_y(values[0], min_val, max_val, py, ph);

    for (size_t i = 1U; i < count; ++i)
    {
        const int32_t cur_x = (int32_t)px +
                              (int32_t)(((uint64_t)i * (uint64_t)(pw - 1U)) /
                                        (uint64_t)(count - 1U));
        const int32_t cur_y = map_sample_y(values[i], min_val, max_val, py, ph);

        st = st7735_draw_line(dev, prev_x, prev_y, cur_x, cur_y, line_color);
        if (st != ST7735_OK) { return st; }

        prev_x = cur_x;
        prev_y = cur_y;
    }

    return ST7735_OK;
}