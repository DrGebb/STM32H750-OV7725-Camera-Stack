/**
 * @file    st7735_ui.h
 * @brief   Hardware-independent mini-UI widgets for ST7735 displays.
 * @details Provides aligned text layout, headers, panels, badges, progress
 *          bars, sliders, toggle switches, bar charts, and sparkline plots.
 * @note    Built on top of st7735, st7735_gfx and st7735_draw.
 *          Pure integer math, no malloc, no RTOS/MCU dependencies.
 */

#ifndef ST7735_UI_H
#define ST7735_UI_H

#ifdef __cplusplus
extern "C" {
#endif

#include "st7735.h"
#include "st7735_draw.h"
#include "st7735_gfx.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* -------------------------------------------------------------------------- */
/* Default Dark Theme Palette (RGB565)                                        */
/* -------------------------------------------------------------------------- */
#define ST7735_UI_COLOR_BG       ST7735_RGB565(12,  16,  24)  /**< Default screen background color. */
#define ST7735_UI_COLOR_CARD     ST7735_RGB565(26,  33,  48)  /**< Default card/panel surface color. */
#define ST7735_UI_COLOR_BORDER   ST7735_RGB565(56,  70,  96)  /**< Default border/divider color. */
#define ST7735_UI_COLOR_TRACK    ST7735_RGB565(38,  48,  68)  /**< Default inactive track color. */
#define ST7735_UI_COLOR_TEXT     ST7735_RGB565(235, 242, 250) /**< Default primary text color. */
#define ST7735_UI_COLOR_MUTED    ST7735_RGB565(132, 148, 174) /**< Default secondary/muted text color. */
#define ST7735_UI_COLOR_ACCENT   ST7735_RGB565(56,  189, 248) /**< Default accent highlight color. */
#define ST7735_UI_COLOR_OK       ST7735_RGB565(34,  197, 94)  /**< Default success/OK status color. */
#define ST7735_UI_COLOR_WARN     ST7735_RGB565(250, 204, 21)  /**< Default warning status color. */
#define ST7735_UI_COLOR_ERR      ST7735_RGB565(239, 68,  68)  /**< Default error/critical status color. */

/* -------------------------------------------------------------------------- */
/* Types                                                                      */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Horizontal text alignment options.
 */
typedef enum
{
    ST7735_ALIGN_LEFT   = 0U, /**< Align text to the left edge. */
    ST7735_ALIGN_CENTER = 1U, /**< Center text horizontally. */
    ST7735_ALIGN_RIGHT  = 2U  /**< Align text to the right edge. */
} st7735_align_t;

/* -------------------------------------------------------------------------- */
/* Text Layout & Chrome                                                       */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Draw single-line text horizontally aligned and vertically centered
 *         inside @p rect.
 * @details If @p fill_bg is true, clears @p rect to @p bg before drawing text.
 * @param[in,out]  dev      Pointer to the ST7735 device instance.
 * @param[in]      rect     Bounding rectangle for text layout.
 * @param[in]      str      Null-terminated string to render.
 * @param[in]      font     Pointer to the bitmap font descriptor.
 * @param[in]      fg       Text foreground color in RGB565 format.
 * @param[in]      bg       Background color in RGB565 format.
 * @param[in]      align    Horizontal alignment mode.
 * @param[in]      fill_bg  If true, fills @p rect with @p bg before rendering.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_ui_draw_text_aligned(st7735_t *dev,
                                            st7735_rect_t rect,
                                            const char *str,
                                            const st7735_font_t *font,
                                            uint16_t fg, uint16_t bg,
                                            st7735_align_t align,
                                            bool fill_bg);

/**
 * @brief  Draw full-width top header bar with left title, optional right text,
 *         and 1-px bottom accent divider.
 * @param[in,out]  dev         Pointer to the ST7735 device instance.
 * @param[in]      height      Header bar height in pixels.
 * @param[in]      title       Null-terminated left-aligned title string.
 * @param[in]      right_text  Optional null-terminated right-aligned text string.
 * @param[in]      font        Pointer to the bitmap font descriptor.
 * @param[in]      fg          Text foreground color in RGB565 format.
 * @param[in]      bg          Header background color in RGB565 format.
 * @param[in]      accent      Bottom 1-px divider color in RGB565 format.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_ui_draw_header(st7735_t *dev,
                                      uint16_t height,
                                      const char *title,
                                      const char *right_text,
                                      const st7735_font_t *font,
                                      uint16_t fg, uint16_t bg,
                                      uint16_t accent);

/**
 * @brief  Draw rounded filled card/panel with optional 1-px rounded border.
 * @note   Border drawing is skipped when @p border equals @p bg.
 * @param[in,out]  dev     Pointer to the ST7735 device instance.
 * @param[in]      rect    Panel bounding rectangle.
 * @param[in]      radius  Corner radius in pixels.
 * @param[in]      bg      Panel fill color in RGB565 format.
 * @param[in]      border  Border outline color in RGB565 format.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_ui_draw_panel(st7735_t *dev,
                                     st7735_rect_t rect,
                                     uint16_t radius,
                                     uint16_t bg,
                                     uint16_t border);

/**
 * @brief  Draw compact rounded pill badge sized around @p text.
 * @param[in,out]  dev    Pointer to the ST7735 device instance.
 * @param[in]      x      X coordinate of the top-left corner in pixels.
 * @param[in]      y      Y coordinate of the top-left corner in pixels.
 * @param[in]      pad_x  Horizontal padding inside the badge on each side (px).
 * @param[in]      pad_y  Vertical padding inside the badge on each side (px).
 * @param[in]      text   Null-terminated badge label string.
 * @param[in]      font   Pointer to the bitmap font descriptor.
 * @param[in]      fg     Text color in RGB565 format.
 * @param[in]      bg     Badge fill color in RGB565 format.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_ui_draw_badge(st7735_t *dev,
                                     uint16_t x, uint16_t y,
                                     uint16_t pad_x, uint16_t pad_y,
                                     const char *text,
                                     const st7735_font_t *font,
                                     uint16_t fg, uint16_t bg);

/* -------------------------------------------------------------------------- */
/* Controls & Indicators                                                      */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Draw horizontal progress bar.
 * @details Set @p draw_border to false on live updates to redraw only the
 *          inner bar with zero border flicker.
 * @param[in,out]  dev           Pointer to the ST7735 device instance.
 * @param[in]      rect          Progress bar bounding rectangle.
 * @param[in]      value         Current progress value.
 * @param[in]      max_value     Maximum progress value corresponding to 100%.
 * @param[in]      fill_color    Filled bar color in RGB565 format.
 * @param[in]      track_color   Unfilled track color in RGB565 format.
 * @param[in]      border_color  Outer border color in RGB565 format.
 * @param[in]      draw_border   If true, draws the outer border; if false, updates inner area only.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_ui_draw_progress_bar(st7735_t *dev,
                                            st7735_rect_t rect,
                                            uint32_t value,
                                            uint32_t max_value,
                                            uint16_t fill_color,
                                            uint16_t track_color,
                                            uint16_t border_color,
                                            bool draw_border);

/**
 * @brief  Draw horizontal slider with active track segment and round knob.
 * @param[in,out]  dev           Pointer to the ST7735 device instance.
 * @param[in]      rect          Slider bounding rectangle.
 * @param[in]      value         Current slider value.
 * @param[in]      max_value     Maximum slider value.
 * @param[in]      active_color  Active (left) track segment color in RGB565 format.
 * @param[in]      track_color   Inactive (right) track segment color in RGB565 format.
 * @param[in]      knob_color    Round knob color in RGB565 format.
 * @param[in]      bg_color      Background clear color in RGB565 format.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_ui_draw_slider_h(st7735_t *dev,
                                        st7735_rect_t rect,
                                        uint32_t value,
                                        uint32_t max_value,
                                        uint16_t active_color,
                                        uint16_t track_color,
                                        uint16_t knob_color,
                                        uint16_t bg_color);

/**
 * @brief  Draw rounded pill toggle switch (OFF = knob left, ON = knob right).
 * @param[in,out]  dev         Pointer to the ST7735 device instance.
 * @param[in]      x           X coordinate of the top-left corner in pixels.
 * @param[in]      y           Y coordinate of the top-left corner in pixels.
 * @param[in]      w           Toggle switch width in pixels.
 * @param[in]      h           Toggle switch height in pixels.
 * @param[in]      on          Switch state (true = ON, false = OFF).
 * @param[in]      on_color    Pill fill color when ON in RGB565 format.
 * @param[in]      off_color   Pill fill color when OFF in RGB565 format.
 * @param[in]      knob_color  Knob fill color in RGB565 format.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_ui_draw_toggle(st7735_t *dev,
                                      uint16_t x, uint16_t y,
                                      uint16_t w, uint16_t h,
                                      bool on,
                                      uint16_t on_color,
                                      uint16_t off_color,
                                      uint16_t knob_color);

/* -------------------------------------------------------------------------- */
/* Data Visualization                                                         */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Draw vertical bar chart (e.g. ADC channels, equalizer, load meters).
 * @param[in,out]  dev          Pointer to the ST7735 device instance.
 * @param[in]      rect         Chart bounding rectangle.
 * @param[in]      values       Pointer to array of bar sample values.
 * @param[in]      count        Number of bars in @p values.
 * @param[in]      max_value    Full-scale value corresponding to full bar height.
 * @param[in]      gap          Horizontal gap between adjacent bars in pixels.
 * @param[in]      bar_color    Filled bar color in RGB565 format.
 * @param[in]      track_color  Empty bar track color in RGB565 format.
 * @param[in]      bg_color     Chart background color in RGB565 format.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_ui_draw_bar_chart(st7735_t *dev,
                                         st7735_rect_t rect,
                                         const uint16_t *values,
                                         size_t count,
                                         uint16_t max_value,
                                         uint16_t gap,
                                         uint16_t bar_color,
                                         uint16_t track_color,
                                         uint16_t bg_color);

/**
 * @brief  Draw mini oscilloscope-style sparkline plot (pure integer scaling).
 * @param[in,out]  dev         Pointer to the ST7735 device instance.
 * @param[in]      rect        Plot bounding rectangle.
 * @param[in]      values      Pointer to array of signed sample values.
 * @param[in]      count       Number of samples in @p values.
 * @param[in]      min_val     Lower vertical scale bound.
 * @param[in]      max_val     Upper vertical scale bound.
 * @param[in]      line_color  Waveform line color in RGB565 format.
 * @param[in]      bg_color    Plot background color in RGB565 format.
 * @param[in]      grid_color  Grid line and frame color in RGB565 format.
 * @param[in]      draw_grid   If true, draws horizontal mid-line and outer frame.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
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
                                         bool draw_grid);

#ifdef __cplusplus
}
#endif

#endif /* ST7735_UI_H */