/**
 * @file    st7735.h
 * @brief   Hardware-independent ST7735/ST7735S TFT display driver API.
 * @details Defines platform abstraction callbacks, panel configuration types,
 *          lifecycle/control routines, and low-level RGB565 drawing primitives
 *          without any global driver state.
 * @note    Depends only on standard C headers (<stdbool.h>, <stddef.h>, <stdint.h>).
 */

#ifndef ST7735_H
#define ST7735_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* -------------------------------------------------------------------------- */
/* Common RGB565 Colors                                                       */
/* -------------------------------------------------------------------------- */
#define ST7735_COLOR_BLACK      0x0000U /**< Black (RGB565). */
#define ST7735_COLOR_WHITE      0xFFFFU /**< White (RGB565). */
#define ST7735_COLOR_RED        0xF800U /**< Pure red (RGB565). */
#define ST7735_COLOR_GREEN      0x07E0U /**< Pure green (RGB565). */
#define ST7735_COLOR_BLUE       0x001FU /**< Pure blue (RGB565). */
#define ST7735_COLOR_YELLOW     0xFFE0U /**< Yellow (RGB565). */
#define ST7735_COLOR_CYAN       0x07FFU /**< Cyan (RGB565). */
#define ST7735_COLOR_MAGENTA    0xF81FU /**< Magenta (RGB565). */
#define ST7735_COLOR_GRAY       0x8430U /**< Mid gray (RGB565). */
#define ST7735_COLOR_ORANGE     0xFD20U /**< Orange (RGB565). */
#define ST7735_COLOR_DARKBLUE   0x01CFU /**< Dark blue (RGB565). */

/**
 * @brief  Convert 8-bit R, G, B channel values (0..255) to RGB565 format.
 * @param  r  Red component (0..255, top 5 bits kept).
 * @param  g  Green component (0..255, top 6 bits kept).
 * @param  b  Blue component (0..255, top 5 bits kept).
 * @return Packed 16-bit RGB565 color value (host endianness).
 */
#define ST7735_RGB565(r, g, b) \
    ((uint16_t)((((uint16_t)(r) & 0xF8U) << 8U) | \
                (((uint16_t)(g) & 0xFCU) << 3U) | \
                (((uint16_t)(b) & 0xF8U) >> 3U)))

/* -------------------------------------------------------------------------- */
/* Status Codes                                                               */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Return status codes for ST7735 driver API calls.
 */
typedef enum
{
    ST7735_OK               =  0, /**< Operation completed successfully. */
    ST7735_ERR_NULL         = -1, /**< Required pointer argument or callback was NULL. */
    ST7735_ERR_PARAM        = -2, /**< Invalid parameter value. */
    ST7735_ERR_NOT_INIT     = -3, /**< Driver instance has not been initialized. */
    ST7735_ERR_OUT_OF_RANGE = -4, /**< Coordinates or region exceed display bounds. */
    ST7735_ERR_IO           = -5  /**< Underlying platform I/O callback failed. */
} st7735_status_t;

/* -------------------------------------------------------------------------- */
/* Screen Orientation (matches WeAct reference order)                         */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Logical display orientation modes (matches WeAct reference order).
 */
typedef enum
{
    ST7735_ROT_PORTRAIT      = 0U,  /**< Portrait: MY=1, MX=1, MV=0 (native W x H). */
    ST7735_ROT_PORTRAIT_180  = 1U,  /**< Portrait 180 deg: MY=0, MX=0, MV=0 (native W x H). */
    ST7735_ROT_LANDSCAPE     = 2U,  /**< Landscape: MY=0, MX=1, MV=1 (native H x W). */
    ST7735_ROT_LANDSCAPE_180 = 3U   /**< Landscape 180 deg: MY=1, MX=0, MV=1 (native H x W). */
} st7735_rotation_t;

/* -------------------------------------------------------------------------- */
/* Platform Abstraction (Transaction-level I/O Interface)                     */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Transaction-level platform abstraction callbacks for the display bus.
 * @note   Callbacks @ref write_cmd, @ref write_data, and @ref delay_ms are
 *         mandatory. Optional callbacks may be set to NULL.
 */
typedef struct
{
    void *ctx;  /**< Opaque platform/mock context passed to every callback. */

    /**
     * @brief  Required: send 1 command byte (DC=0).
     * @param  ctx  Platform context pointer.
     * @param  cmd  Command byte to transmit.
     * @return 0 on success, negative value on error.
     */
    int (*write_cmd)(void *ctx, uint8_t cmd);

    /**
     * @brief  Required: send data bytes (DC=1).
     * @param  ctx   Platform context pointer.
     * @param  data  Pointer to data buffer to transmit.
     * @param  len   Number of bytes to send.
     * @return 0 on success, negative value on error.
     */
    int (*write_data)(void *ctx, const uint8_t *data, size_t len);

    /**
     * @brief  Optional: fast solid-color stream (DC=1, RGB565 big-endian on wire).
     * @note   If NULL, the core falls back to chunked @ref write_data calls.
     * @param  ctx           Platform context pointer.
     * @param  color_rgb565  Solid fill color in RGB565 format.
     * @param  pixel_count   Number of pixels to stream.
     * @return 0 on success, negative value on error.
     */
    int (*fill_color)(void *ctx, uint16_t color_rgb565, size_t pixel_count);

    /**
     * @brief  Optional: hardware reset pin control.
     * @note   May be NULL if the display RST pin is tied to MCU reset.
     * @param  ctx     Platform context pointer.
     * @param  active  true asserts reset, false releases reset.
     * @return 0 on success, negative value on error.
     */
    int (*set_reset)(void *ctx, bool active);

    /**
     * @brief  Optional: backlight brightness control.
     * @note   May be NULL if backlight control is unavailable.
     * @param  ctx      Platform context pointer.
     * @param  percent  Backlight duty/brightness in percent (0..100).
     * @return 0 on success, negative value on error.
     */
    int (*set_backlight)(void *ctx, uint8_t percent);

    /**
     * @brief  Required: blocking millisecond delay.
     * @param  ctx  Platform context pointer.
     * @param  ms   Delay duration in milliseconds.
     */
    void (*delay_ms)(void *ctx, uint32_t ms);
} st7735_io_t;

/* -------------------------------------------------------------------------- */
/* Panel Configuration                                                        */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Static panel geometry, GRAM offset, and color configuration.
 */
typedef struct
{
    uint16_t          native_width;        /**< Native panel width in pixels (e.g. 80 for 0.96" panel). */
    uint16_t          native_height;       /**< Native panel height in pixels (e.g. 160 for 0.96" panel). */
    uint16_t          x_offset_portrait;   /**< GRAM X offset applied in portrait modes. */
    uint16_t          y_offset_portrait;   /**< GRAM Y offset applied in portrait modes. */
    uint16_t          x_offset_landscape;  /**< GRAM X offset applied in landscape modes. */
    uint16_t          y_offset_landscape;  /**< GRAM Y offset applied in landscape modes. */
    st7735_rotation_t rotation;            /**< Initial logical orientation. */
    bool              bgr;                 /**< true = BGR pixel order, false = RGB pixel order. */
    bool              invert_colors;       /**< true = INVON (0x21), false = INVOFF. */
} st7735_cfg_t;

/* -------------------------------------------------------------------------- */
/* Driver Instance Handle (no global state)                                   */
/* -------------------------------------------------------------------------- */

/**
 * @brief  ST7735 driver instance handle (contains no global state).
 */
typedef struct
{
    st7735_io_t  io;              /**< Copied platform I/O callback table. */
    st7735_cfg_t cfg;             /**< Copied panel configuration. */
    uint16_t     width;           /**< Active logical width in pixels after rotation. */
    uint16_t     height;          /**< Active logical height in pixels after rotation. */
    uint16_t     x_offset;        /**< Active GRAM X offset for current rotation. */
    uint16_t     y_offset;        /**< Active GRAM Y offset for current rotation. */
    bool         is_initialized;  /**< true after successful st7735_init(). */
} st7735_t;

/* -------------------------------------------------------------------------- */
/* Built-in Panel Presets (WeAct 0.96" 80x160)                                */
/* -------------------------------------------------------------------------- */

/** @brief Built-in configuration preset for WeAct 0.96" 80x160 (HannStar panel). */
extern const st7735_cfg_t st7735_cfg_weact_096_hannstar;

/** @brief Built-in configuration preset for WeAct 0.96" 80x160 (BOE panel). */
extern const st7735_cfg_t st7735_cfg_weact_096_boe;

/* -------------------------------------------------------------------------- */
/* Lifecycle & Configuration API                                              */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Initialize an ST7735 driver instance and configure the panel.
 * @param[out]  dev  Pointer to the driver instance handle to initialize.
 * @param[in]   io   Pointer to the platform I/O interface descriptor.
 * @param[in]   cfg  Pointer to the panel configuration descriptor.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_init(st7735_t *dev,
                            const st7735_io_t *io,
                            const st7735_cfg_t *cfg);

/**
 * @brief  Change the active logical screen orientation and update offsets/bounds.
 * @param[in,out]  dev       Pointer to the initialized ST7735 device instance.
 * @param[in]      rotation  Desired orientation mode.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_set_rotation(st7735_t *dev, st7735_rotation_t rotation);

/**
 * @brief  Enable or disable display color inversion.
 * @param[in,out]  dev     Pointer to the initialized ST7735 device instance.
 * @param[in]      invert  true to enable inversion (INVON), false to disable (INVOFF).
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_set_invert(st7735_t *dev, bool invert);

/**
 * @brief  Turn display panel output on or off.
 * @param[in,out]  dev  Pointer to the initialized ST7735 device instance.
 * @param[in]      on   true to enable display output, false to turn it off.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_set_display_on(st7735_t *dev, bool on);

/**
 * @brief  Enter or exit panel sleep mode.
 * @param[in,out]  dev    Pointer to the initialized ST7735 device instance.
 * @param[in]      sleep  true to enter sleep mode, false to wake up.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_set_sleep(st7735_t *dev, bool sleep);

/**
 * @brief  Set display backlight brightness via the optional platform callback.
 * @param[in,out]  dev      Pointer to the initialized ST7735 device instance.
 * @param[in]      percent  Target brightness level (0..100%).
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_set_backlight(st7735_t *dev, uint8_t percent);

/**
 * @brief  Get the active logical display width after rotation.
 * @param[in]  dev  Pointer to the ST7735 device instance.
 * @return Active width in pixels.
 */
uint16_t st7735_get_width(const st7735_t *dev);

/**
 * @brief  Get the active logical display height after rotation.
 * @param[in]  dev  Pointer to the ST7735 device instance.
 * @return Active height in pixels.
 */
uint16_t st7735_get_height(const st7735_t *dev);

/* -------------------------------------------------------------------------- */
/* Drawing API (RGB565 host-endian color values)                              */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Set the active GRAM address window for subsequent pixel streaming.
 * @param[in,out]  dev  Pointer to the initialized ST7735 device instance.
 * @param[in]      x    X coordinate of the top-left corner in pixels.
 * @param[in]      y    Y coordinate of the top-left corner in pixels.
 * @param[in]      w    Window width in pixels.
 * @param[in]      h    Window height in pixels.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_set_window(st7735_t *dev,
                                  uint16_t x, uint16_t y,
                                  uint16_t w, uint16_t h);

/**
 * @brief  Stream host-endian RGB565 pixels into the already opened window.
 * @note   Caller must call st7735_set_window() before calling this function.
 * @param[in,out]  dev     Pointer to the initialized ST7735 device instance.
 * @param[in]      pixels  Pointer to host-endian RGB565 pixel buffer.
 * @param[in]      count   Number of pixels to write.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_push_rgb565(st7735_t *dev,
                                   const uint16_t *pixels,
                                   size_t count);

/**
 * @brief  Draw a single pixel at (x, y).
 * @param[in,out]  dev    Pointer to the initialized ST7735 device instance.
 * @param[in]      x      X coordinate in pixels.
 * @param[in]      y      Y coordinate in pixels.
 * @param[in]      color  Pixel color in host-endian RGB565 format.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_draw_pixel(st7735_t *dev,
                                  uint16_t x, uint16_t y,
                                  uint16_t color);

/**
 * @brief  Fill a rectangular region with a solid RGB565 color.
 * @param[in,out]  dev    Pointer to the initialized ST7735 device instance.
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
                                 uint16_t color);

/**
 * @brief  Fill the entire active display area with a solid RGB565 color.
 * @param[in,out]  dev    Pointer to the initialized ST7735 device instance.
 * @param[in]      color  Fill color in host-endian RGB565 format.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_fill_screen(st7735_t *dev, uint16_t color);

/**
 * @brief  Draw a horizontal line starting at (x, y) with length @p len.
 * @param[in,out]  dev    Pointer to the initialized ST7735 device instance.
 * @param[in]      x      Start X coordinate in pixels.
 * @param[in]      y      Y coordinate in pixels.
 * @param[in]      len    Line length in pixels.
 * @param[in]      color  Line color in host-endian RGB565 format.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_draw_hline(st7735_t *dev,
                                  uint16_t x, uint16_t y,
                                  uint16_t len, uint16_t color);

/**
 * @brief  Draw a vertical line starting at (x, y) with length @p len.
 * @param[in,out]  dev    Pointer to the initialized ST7735 device instance.
 * @param[in]      x      X coordinate in pixels.
 * @param[in]      y      Start Y coordinate in pixels.
 * @param[in]      len    Line length in pixels.
 * @param[in]      color  Line color in host-endian RGB565 format.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_draw_vline(st7735_t *dev,
                                  uint16_t x, uint16_t y,
                                  uint16_t len, uint16_t color);

/**
 * @brief  Draw a 1-pixel rectangular outline.
 * @param[in,out]  dev    Pointer to the initialized ST7735 device instance.
 * @param[in]      x      X coordinate of the top-left corner in pixels.
 * @param[in]      y      Y coordinate of the top-left corner in pixels.
 * @param[in]      w      Rectangle width in pixels.
 * @param[in]      h      Rectangle height in pixels.
 * @param[in]      color  Outline color in host-endian RGB565 format.
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_draw_rect(st7735_t *dev,
                                 uint16_t x, uint16_t y,
                                 uint16_t w, uint16_t h,
                                 uint16_t color);

/**
 * @brief  Blit host-endian RGB565 pixel array of size (w * h) into rectangle (x,y,w,h).
 * @param[in,out]  dev     Pointer to the initialized ST7735 device instance.
 * @param[in]      x       X coordinate of the top-left corner in pixels.
 * @param[in]      y       Y coordinate of the top-left corner in pixels.
 * @param[in]      w       Destination width in pixels.
 * @param[in]      h       Destination height in pixels.
 * @param[in]      pixels  Pointer to host-endian RGB565 pixel array (@p w * @p h elements).
 * @return @ref ST7735_OK on success, or a negative @ref st7735_status_t error code.
 */
st7735_status_t st7735_blit_rgb565(st7735_t *dev,
                                   uint16_t x, uint16_t y,
                                   uint16_t w, uint16_t h,
                                   const uint16_t *pixels);



/* Stream pre-packed big-endian RGB565 bytes straight into the opened window
 * (zero-copy, no byte-swap, no intermediate chunk buffer). */
st7735_status_t st7735_push_rgb565_be(st7735_t *dev,
                                      const uint8_t *data_be,
                                      size_t pixel_count);

#ifdef __cplusplus
}
#endif

#endif /* ST7735_H */