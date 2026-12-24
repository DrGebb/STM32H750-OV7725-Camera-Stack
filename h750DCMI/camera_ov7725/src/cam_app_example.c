/**
 * @file    cam_app_example.c
 * @brief   Integration of OV7725 + DCMI + DMA1 + RTX5 + ST7735 on STM32H750VBT6.
 *
 * Preconditions:
 *  1. Section .axi_sram_dma is mapped to AXI SRAM (0x24000000..0x2404FFFF, non-cacheable MPU Region 1).
 *  2. No duplicate definitions of DCMI_IRQHandler or DMA1_Stream0_IRQHandler exist in the project.
 *  3. cam_app_start_thread() is invoked after osKernelInitialize() and clock setup (150 MHz HCLK / 75 MHz PCLK1).
 */

#include "RTE_Components.h"
#include CMSIS_device_header

#include <stdbool.h>
#include <stdint.h>

#include "cam_service.h"
#include "ov7725.h"
#include "ov7725_regs.h"
#include "port_osal_rtx5.h"
#include "port_stm32h750_dcmi_dma.h"
#include "port_stm32h750_sccb.h"
#include "port_stm32h750_xclk.h"
#include "cmsis_os2.h"

#include "st7735.h"
#include "st7735_port_h7.h"
#include "st7735_gfx.h"
#include "st7735_ui.h"

/* -------------------------------------------------------------------------- */
/* Application configuration                                                  */
/* -------------------------------------------------------------------------- */

/** @brief Capture frame width in pixels. */
#define CAM_APP_WIDTH               (320u)
/** @brief Capture frame height in lines. */
#define CAM_APP_HEIGHT              (240u)
/** @brief Bytes per pixel for the active capture format. */
#define CAM_APP_BPP                 (2u)    /* RGB565_BE */
/** @brief Single frame buffer size in bytes. */
#define CAM_APP_BUF_SIZE            (CAM_APP_WIDTH * CAM_APP_HEIGHT * CAM_APP_BPP) /* 153600 B */
/** @brief Number of frame buffers allocated in AXI SRAM. */
#define CAM_APP_BUF_COUNT           (2u)    /* 2 * 153600 = 307200 B in AXI SRAM */

/* 0 = live video, 1 = built-in sensor color bar test pattern. */
#define CAM_APP_ENABLE_COLOR_BAR    (0)

/* Preview window dimensions for 0.96" ST7735 (160x80). */
#define CAM_APP_PREVIEW_W           (160u)
#define CAM_APP_PREVIEW_H           (80u)

/* 0 = zero-copy center crop (160xH from center of 320x240)
 * 1 = full-width 2x subsample (320x(2*H) -> 160xH, 1:1 aspect ratio). */
#define CAM_APP_PREVIEW_MODE        (1)

/* 1 = reserve top 12 px bar for FPS readout (flicker-free), 0 = full-screen image. */
#define CAM_APP_SHOW_FPS_OVERLAY    (1)
#define CAM_APP_FPS_BAR_H           (12u)

/* 1 = measure raw maximum camera FPS (without LCD output) at startup and display for 10 s
 * 0 = skip benchmark and start normal streaming immediately. */
#define CAM_APP_RUN_FPS_BENCH       (1)
#define CAM_APP_FPS_BENCH_MS        (2000u)
#define CAM_APP_FPS_BENCH_HOLD_MS   (10000u)

/* -------------------------------------------------------------------------- */
/* Frame buffers in AXI SRAM (32-byte aligned)                                */
/* -------------------------------------------------------------------------- */

#if defined(__ARMCC_VERSION) || defined(__GNUC__)
#define CAM_DMA_BUF_ATTR __attribute__((section(".axi_sram_dma"), aligned(CAM_CACHE_LINE_BYTES)))
#else
#define CAM_DMA_BUF_ATTR
#endif

static uint8_t g_frame_buf0[CAM_APP_BUF_SIZE] CAM_DMA_BUF_ATTR;
static uint8_t g_frame_buf1[CAM_APP_BUF_SIZE] CAM_DMA_BUF_ATTR;

static uint8_t *const g_frame_bufs[CAM_APP_BUF_COUNT] = {
    g_frame_buf0,
    g_frame_buf1
};

/* -------------------------------------------------------------------------- */
/* Static contexts                                                            */
/* -------------------------------------------------------------------------- */

static st7735_port_h7_t     s_lcd_port;
static st7735_t             s_lcd;
static bool                 s_lcd_ready = false;

#if (CAM_APP_PREVIEW_MODE != 0)
static uint8_t              s_preview_row_be[CAM_APP_PREVIEW_W * 2u];
#endif

static uint32_t             s_fps_frames = 0u;
static uint32_t             s_fps_t0     = 0u;

static port_osal_rtx5_ctx_t g_osal_ctx;
static port_sccb_h750_ctx_t g_sccb_ctx;
static port_dcmi_h750_ctx_t g_dcmi_ctx;
static ov7725_dev_t         g_ov7725_dev;
static cam_service_t        g_cam_svc;

static cam_osal_ops_t       g_osal_ops;
static cam_bus_ops_t        g_bus_ops;
static cam_capture_ops_t    g_capture_ops;
static cam_sensor_ops_t     g_sensor_ops;

static osThreadId_t         g_cam_thread_id = NULL;

/* Diagnostic variables exposed for debugger Watch inspection. */
volatile uint32_t           g_cam_actual_xclk_hz    = 0u;
volatile uint16_t           g_cam_manuf_id          = 0u;
volatile uint16_t           g_cam_dev_id            = 0u;
volatile cam_status_t       g_cam_last_status       = CAM_OK;
volatile uint32_t           g_cam_fps               = 0u;
volatile cam_stats_t        g_cam_stats_snapshot;

#if (CAM_APP_RUN_FPS_BENCH != 0)
volatile uint32_t           g_cam_bench_cur_fps_x10 = 0u;
volatile uint32_t           g_cam_bench_max_fps_x10 = 0u;
#endif

/* -------------------------------------------------------------------------- */
/* Interrupt vectors                                                          */
/* -------------------------------------------------------------------------- */

/** @brief DCMI peripheral interrupt handler forwarding to the capture port. */
void DCMI_IRQHandler(void)
{
    port_dcmi_h750_dcmi_irq_handler(&g_dcmi_ctx);
}

/** @brief DMA1 Stream 0 interrupt handler forwarding to the capture port. */
void DMA1_Stream0_IRQHandler(void)
{
    port_dcmi_h750_dma_irq_handler(&g_dcmi_ctx);
}

/* -------------------------------------------------------------------------- */
/* LCD utilities                                                              */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Return the current monotonic system tick in milliseconds.
 * @return Tick count in milliseconds.
 */
static uint32_t app_get_tick_ms(void)
{
    if (g_osal_ops.get_tick_ms != NULL)
    {
        return g_osal_ops.get_tick_ms(g_osal_ops.ctx);
    }
    return osKernelGetTickCount();
}

/**
 * @brief Display camera initialization failure details and sensor IDs on the LCD.
 * @param[in] err  Failure status code returned by initialization.
 */
static void cam_app_lcd_show_error(cam_status_t err)
{
    if (!s_lcd_ready)
    {
        return;
    }

    (void)st7735_fill_screen(&s_lcd, ST7735_COLOR_BLACK);
    (void)st7735_gfx_draw_string(&s_lcd, 4u, 8u, "CAM INIT FAIL",
                                 &st7735_font_7x10,
                                 ST7735_UI_COLOR_ERR, ST7735_COLOR_BLACK, false);
    (void)st7735_gfx_draw_string(&s_lcd, 4u, 26u, "ERR:",
                                 &st7735_font_7x10,
                                 ST7735_UI_COLOR_MUTED, ST7735_COLOR_BLACK, false);
    (void)st7735_gfx_draw_int(&s_lcd, 36u, 26u, (int32_t)err,
                              &st7735_font_7x10,
                              ST7735_COLOR_WHITE, ST7735_COLOR_BLACK);
    (void)st7735_gfx_draw_string(&s_lcd, 4u, 42u, "MID:",
                                 &st7735_font_7x10,
                                 ST7735_UI_COLOR_MUTED, ST7735_COLOR_BLACK, false);
    (void)st7735_gfx_draw_hex(&s_lcd, 36u, 42u, g_cam_manuf_id, 4u, true,
                              &st7735_font_7x10,
                              ST7735_COLOR_YELLOW, ST7735_COLOR_BLACK);
    (void)st7735_gfx_draw_string(&s_lcd, 4u, 58u, "DID:",
                                 &st7735_font_7x10,
                                 ST7735_UI_COLOR_MUTED, ST7735_COLOR_BLACK, false);
    (void)st7735_gfx_draw_hex(&s_lcd, 36u, 58u, g_cam_dev_id, 4u, true,
                              &st7735_font_7x10,
                              ST7735_COLOR_YELLOW, ST7735_COLOR_BLACK);
}

#if (CAM_APP_RUN_FPS_BENCH != 0)
/* -------------------------------------------------------------------------- */
/* Startup raw camera FPS benchmark (without LCD output)                      */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Measure raw frame capture rate in tenths of FPS over a fixed time window.
 * @param[in]  duration_ms  Target measurement duration in milliseconds.
 * @param[out] out_ovr      Optional destination pointer for overrun delta count.
 * @param[out] out_err      Optional destination pointer for combined sync/DMA error delta count.
 * @return Measured frame rate multiplied by 10 (e.g., 305 = 30.5 FPS), or 0 on failure.
 */
static uint32_t cam_bench_measure_x10(uint32_t duration_ms,
                                      uint32_t *out_ovr,
                                      uint32_t *out_err)
{
    cam_stats_t before = { 0 };
    cam_stats_t after  = { 0 };
    cam_frame_t frame;

    /* Discard one warm-up frame so the measurement window aligns with a frame boundary. */
    if (cam_service_acquire_frame(&g_cam_svc, &frame, 1000u) == CAM_OK)
    {
        (void)cam_service_release_frame(&g_cam_svc, &frame);
    }

    (void)cam_service_get_stats(&g_cam_svc, &before);

    uint32_t frames  = 0u;
    uint32_t t_start = app_get_tick_ms();
    uint32_t t_end   = t_start;

    for (;;)
    {
        cam_status_t st = cam_service_acquire_frame(&g_cam_svc, &frame, 500u);
        uint32_t now = app_get_tick_ms();

        if (st == CAM_OK)
        {
            (void)cam_service_release_frame(&g_cam_svc, &frame);
            ++frames;
            t_end = now;
        }

        if (((t_end - t_start) >= duration_ms) ||
            ((now - t_start) >= (duration_ms + 1000u)))
        {
            break;
        }
    }

    (void)cam_service_get_stats(&g_cam_svc, &after);

    if (out_ovr != NULL)
    {
        *out_ovr = after.overruns - before.overruns;
    }
    if (out_err != NULL)
    {
        *out_err = (after.sync_errors - before.sync_errors) +
                   (after.dma_errors  - before.dma_errors);
    }

    uint32_t elapsed = t_end - t_start;
    if ((frames == 0u) || (elapsed == 0u))
    {
        return 0u;
    }
    return (uint32_t)(((uint64_t)frames * 10000ULL) / (uint64_t)elapsed);
}

/**
 * @brief Render a single formatted FPS result line on the LCD.
 * @param[in] y        Vertical pixel coordinate.
 * @param[in] label    Prefix label string.
 * @param[in] fps_x10  Frame rate multiplied by 10.
 * @param[in] color    RGB565 text color for the numeric readout.
 */
static void cam_bench_draw_fps_line(uint16_t y,
                                    const char *label,
                                    uint32_t fps_x10,
                                    uint16_t color)
{
    (void)st7735_gfx_draw_string(&s_lcd, 4u, y, label,
                                 &st7735_font_7x10,
                                 ST7735_UI_COLOR_MUTED, ST7735_COLOR_BLACK, false);
    (void)st7735_gfx_draw_uint(&s_lcd, 36u, y, fps_x10 / 10u, 3u,
                               &st7735_font_7x10, color, ST7735_COLOR_BLACK);
    (void)st7735_gfx_draw_string(&s_lcd, 57u, y, ".",
                                 &st7735_font_7x10, color, ST7735_COLOR_BLACK, false);
    (void)st7735_gfx_draw_uint(&s_lcd, 64u, y, fps_x10 % 10u, 1u,
                               &st7735_font_7x10, color, ST7735_COLOR_BLACK);
    (void)st7735_gfx_draw_string(&s_lcd, 76u, y, "FPS",
                                 &st7735_font_7x10,
                                 ST7735_UI_COLOR_MUTED, ST7735_COLOR_BLACK, false);
}

/** @brief Run current-mode and peak-rate FPS benchmarks, restore settings, and display results. */
static void cam_app_run_fps_benchmark(void)
{
    if (s_lcd_ready)
    {
        (void)st7735_fill_screen(&s_lcd, ST7735_COLOR_BLACK);
        (void)st7735_gfx_draw_string(&s_lcd, 4u, 32u, "MEASURING FPS...",
                                     &st7735_font_7x10,
                                     ST7735_UI_COLOR_ACCENT, ST7735_COLOR_BLACK, false);
    }

    uint32_t ovr_cur = 0u, err_cur = 0u;
    uint32_t ovr_max = 0u, err_max = 0u;

    /* 1. Current configuration (ambient lighting and active COM5 setting). */
    uint32_t cur_x10 = cam_bench_measure_x10(CAM_APP_FPS_BENCH_MS, &ovr_cur, &err_cur);

    /* 2. Sensor hardware ceiling: disable night mode (COM5 = 0x05),
     *    lock AEC (COM8[0] = 0), clear dummy rows, and enable color bar. */
    uint8_t com5_orig = 0u;
    uint8_t com8_orig = 0u;
    bool    com5_ok   = (ov7725_read_reg(&g_ov7725_dev, OV7725_REG_COM5, &com5_orig) == CAM_OK);
    bool    com8_ok   = (ov7725_read_reg(&g_ov7725_dev, OV7725_REG_COM8, &com8_orig) == CAM_OK);

    if (com5_ok)
    {
        (void)ov7725_write_reg(&g_ov7725_dev, OV7725_REG_COM5, 0x05u);
    }
    if (com8_ok)
    {
        (void)ov7725_write_reg(&g_ov7725_dev, OV7725_REG_COM8,
                               (uint8_t)(com8_orig & (uint8_t)(~OV7725_COM8_AEC_EN)));
    }
    (void)ov7725_write_reg(&g_ov7725_dev, OV7725_REG_ADVFL,  0x00u);
    (void)ov7725_write_reg(&g_ov7725_dev, OV7725_REG_ADVFH,  0x00u);
    (void)ov7725_write_reg(&g_ov7725_dev, OV7725_REG_DM_LNL, 0x00u);
    (void)ov7725_write_reg(&g_ov7725_dev, OV7725_REG_DM_LNH, 0x00u);

    (void)cam_service_set_test_pattern(&g_cam_svc, true);
    (void)osDelay(200u);

    uint32_t max_x10 = cam_bench_measure_x10(CAM_APP_FPS_BENCH_MS, &ovr_max, &err_max);

    /* Restore original sensor settings. */
    if (com5_ok)
    {
        (void)ov7725_write_reg(&g_ov7725_dev, OV7725_REG_COM5, com5_orig);
    }
    if (com8_ok)
    {
        (void)ov7725_write_reg(&g_ov7725_dev, OV7725_REG_COM8, com8_orig);
    }
    (void)cam_service_set_test_pattern(&g_cam_svc, (CAM_APP_ENABLE_COLOR_BAR != 0));
    (void)osDelay(200u);

    g_cam_bench_cur_fps_x10 = cur_x10;
    g_cam_bench_max_fps_x10 = max_x10;

    if (!s_lcd_ready)
    {
        (void)osDelay(CAM_APP_FPS_BENCH_HOLD_MS);
        return;
    }

    (void)st7735_fill_screen(&s_lcd, ST7735_COLOR_BLACK);
    (void)st7735_gfx_draw_string(&s_lcd, 4u, 2u, "RAW FPS BENCH",
                                 &st7735_font_7x10,
                                 ST7735_COLOR_CYAN, ST7735_COLOR_BLACK, false);
    cam_bench_draw_fps_line(18u, "CUR:", cur_x10, ST7735_COLOR_YELLOW);
    cam_bench_draw_fps_line(34u, "MAX:", max_x10, ST7735_COLOR_GREEN);

    (void)st7735_gfx_draw_string(&s_lcd, 4u, 50u, "OVR:",
                                 &st7735_font_7x10,
                                 ST7735_UI_COLOR_MUTED, ST7735_COLOR_BLACK, false);
    (void)st7735_gfx_draw_uint(&s_lcd, 36u, 50u, ovr_cur + ovr_max, 3u,
                               &st7735_font_7x10, ST7735_COLOR_WHITE, ST7735_COLOR_BLACK);
    (void)st7735_gfx_draw_string(&s_lcd, 70u, 50u, "ERR:",
                                 &st7735_font_7x10,
                                 ST7735_UI_COLOR_MUTED, ST7735_COLOR_BLACK, false);
    (void)st7735_gfx_draw_uint(&s_lcd, 102u, 50u, err_cur + err_max, 3u,
                               &st7735_font_7x10, ST7735_COLOR_WHITE, ST7735_COLOR_BLACK);

    /* Retain benchmark result on screen for CAM_APP_FPS_BENCH_HOLD_MS with countdown. */
    uint32_t hold_secs = (CAM_APP_FPS_BENCH_HOLD_MS + 999u) / 1000u;
    for (uint32_t left = hold_secs; left > 0u; --left)
    {
        (void)st7735_gfx_draw_string(&s_lcd, 4u, 66u, "START IN ",
                                     &st7735_font_7x10,
                                     ST7735_UI_COLOR_MUTED, ST7735_COLOR_BLACK, false);
        (void)st7735_gfx_draw_uint(&s_lcd, 67u, 66u, left, 2u,
                                   &st7735_font_7x10,
                                   ST7735_COLOR_WHITE, ST7735_COLOR_BLACK);
        (void)st7735_gfx_draw_string(&s_lcd, 82u, 66u, "s",
                                     &st7735_font_7x10,
                                     ST7735_UI_COLOR_MUTED, ST7735_COLOR_BLACK, false);
        (void)osDelay(1000u);
    }
}
#endif /* CAM_APP_RUN_FPS_BENCH */

/* -------------------------------------------------------------------------- */
/* Frame consumer: render to ST7735                                           */
/* -------------------------------------------------------------------------- */

/**
 * @brief Render an acquired RGB565_BE frame onto the ST7735 LCD and update FPS statistics.
 * @param[in] frame  Pointer to acquired frame descriptor.
 */
static void cam_app_consume_frame(const cam_frame_t *frame)
{
    if (!s_lcd_ready || (frame == NULL) || (frame->data == NULL))
    {
        return;
    }

#if (CAM_APP_SHOW_FPS_OVERLAY != 0)
    const uint16_t win_y = CAM_APP_FPS_BAR_H;
    const uint16_t win_h = (uint16_t)(CAM_APP_PREVIEW_H - CAM_APP_FPS_BAR_H);
#else
    const uint16_t win_y = 0u;
    const uint16_t win_h = CAM_APP_PREVIEW_H;
#endif

    if ((frame->format != CAM_PIXFMT_RGB565_BE) ||
        (frame->width < CAM_APP_PREVIEW_W) ||
        (frame->height < win_h))
    {
        return;
    }

    const uint32_t min_stride = (uint32_t)frame->width * 2u;
    if ((frame->stride_bytes < min_stride) ||
        (frame->bytes_valid < ((uint32_t)frame->stride_bytes * (uint32_t)frame->height)))
    {
        return;
    }

    if (st7735_set_window(&s_lcd, 0u, win_y, CAM_APP_PREVIEW_W, win_h) != ST7735_OK)
    {
        return;
    }

#if (CAM_APP_PREVIEW_MODE == 0)
    /* Zero-copy center crop. */
    const uint16_t x0 = (uint16_t)((frame->width  - CAM_APP_PREVIEW_W) / 2u);
    const uint16_t y0 = (uint16_t)((frame->height - win_h) / 2u);

    for (uint16_t y = 0u; y < win_h; ++y)
    {
        const uint8_t *row_ptr = frame->data +
                                 ((uint32_t)(y0 + y) * frame->stride_bytes) +
                                 ((uint32_t)x0 * 2u);
        if (st7735_push_rgb565_be(&s_lcd, row_ptr, CAM_APP_PREVIEW_W) != ST7735_OK)
        {
            return;
        }
    }
#else
    /* Full-width 2x subsample (320 -> 160 horizontal, 1:1 aspect ratio). */
    const uint16_t band_h = (uint16_t)(win_h * 2u);
    const uint16_t y0     = (frame->height >= band_h)
                            ? (uint16_t)((frame->height - band_h) / 2u)
                            : 0u;

    for (uint16_t y = 0u; y < win_h; ++y)
    {
        const uint16_t y_src = (uint16_t)(y0 + (y * 2u));
        const uint8_t *src   = frame->data + ((uint32_t)y_src * frame->stride_bytes);

        for (uint16_t x = 0u; x < CAM_APP_PREVIEW_W; ++x)
        {
            const uint32_t si = (uint32_t)x * 4u;
            const uint32_t di = (uint32_t)x * 2u;
            s_preview_row_be[di]      = src[si];
            s_preview_row_be[di + 1u] = src[si + 1u];
        }

        if (st7735_push_rgb565_be(&s_lcd, s_preview_row_be, CAM_APP_PREVIEW_W) != ST7735_OK)
        {
            return;
        }
    }
#endif

    ++s_fps_frames;
    const uint32_t now = app_get_tick_ms();
    if ((now - s_fps_t0) >= 1000u)
    {
        uint32_t fps = (s_fps_frames * 1000u) / (now - s_fps_t0);
        g_cam_fps    = fps;
        s_fps_frames = 0u;
        s_fps_t0     = now;

#if (CAM_APP_SHOW_FPS_OVERLAY != 0)
        (void)st7735_gfx_draw_uint(&s_lcd, 2u, 1u, fps, 2u,
                                   &st7735_font_7x10,
                                   ST7735_COLOR_YELLOW, ST7735_COLOR_BLACK);
        (void)st7735_gfx_draw_string(&s_lcd, 17u, 1u, "FPS",
                                     &st7735_font_7x10,
                                     ST7735_COLOR_YELLOW, ST7735_COLOR_BLACK, false);
#endif
    }
}

/* -------------------------------------------------------------------------- */
/* Camera hardware initialization and RTX5 worker thread                      */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Initialize XCLK, OSAL, SCCB, OV7725, DCMI/DMA, and start continuous QVGA capture.
 * @return CAM_OK on success, or an error status code from the failing subsystem.
 */
static cam_status_t cam_app_hw_init(void)
{
    /* 1. XCLK 12 MHz on PA8 (MCO1 sourced from HSI48); TIM1 remains available for LCD backlight. */
    port_xclk_h750_cfg_t xclk_cfg = {
        .source     = PORT_XCLK_SRC_MCO1_HSI48,
        .target_hz  = 12000000u,
        .src_clk_hz = 0u
    };
    uint32_t actual_hz = 0u;
    cam_status_t st = port_xclk_h750_start(&xclk_cfg, &actual_hz);
    if (st != CAM_OK)
    {
        return st;
    }
    g_cam_actual_xclk_hz = actual_hz;
    (void)osDelay(10u);

    /* 2. OSAL adapter over RTX5. */
    st = port_osal_rtx5_init(&g_osal_ctx, NULL, &g_osal_ops);
    if (st != CAM_OK)
    {
        return st;
    }

    /* 3. SCCB on I2C1 (PB8/PB9, PCLK1 = 75 MHz). Set use_pa7_pwdn = true only when SB1 is closed. */
    port_sccb_h750_cfg_t sccb_cfg = {
        .i2c_clk_hz             = 75000000u,
        .timeout_ms             = 20u,
        .use_pa7_pwdn           = false,
        .pwdn_active_high       = true,
        .enable_internal_pullup = true
    };
    st = port_sccb_h750_init(&g_sccb_ctx, &sccb_cfg, &g_osal_ops, &g_bus_ops);
    if (st != CAM_OK)
    {
        return st;
    }

    /* 4. OV7725 sensor device context. */
    st = ov7725_init_ctx(&g_ov7725_dev, &g_bus_ops, &g_osal_ops, OV7725_SCCB_ADDR_7BIT);
    if (st != CAM_OK)
    {
        return st;
    }
    st = ov7725_bind_sensor_ops(&g_ov7725_dev, &g_sensor_ops);
    if (st != CAM_OK)
    {
        return st;
    }

    /* 5. DCMI + DMAMUX1 + DMA1_Stream0 capture port (.axi_sram_dma in non-cacheable MPU region). */
    port_dcmi_h750_cfg_t dcmi_cfg = {
        .dcmi_irq_prio   = 5u,
        .dma_irq_prio    = 5u,
        .manage_dcache   = false,
        .enable_dma_fifo = true
    };
    st = port_dcmi_h750_bind(&g_dcmi_ctx, &dcmi_cfg, &g_capture_ops);
    if (st != CAM_OK)
    {
        return st;
    }

    /* 6. Camera service (capture->init, ID probe, and OV7725 reset). */
    cam_service_params_t svc_params = {
        .sensor              = &g_sensor_ops,
        .capture             = &g_capture_ops,
        .osal                = &g_osal_ops,
        .buffers             = g_frame_bufs,
        .buffer_count        = CAM_APP_BUF_COUNT,
        .buffer_capacity     = CAM_APP_BUF_SIZE,
        .buffer_align        = CAM_CACHE_LINE_BYTES,
        .drop_oldest_on_full = true
    };
    st = cam_service_init(&g_cam_svc, &svc_params);
    if (st != CAM_OK)
    {
        return st;
    }

    uint16_t mid = 0u;
    uint16_t did = 0u;
    (void)cam_service_get_ids(&g_cam_svc, &mid, &did);
    g_cam_manuf_id = mid;
    g_cam_dev_id   = did;

    /* 7. QVGA 320x240 RGB565_BE configuration. */
    cam_config_t cam_cfg = {
        .width        = CAM_APP_WIDTH,
        .height       = CAM_APP_HEIGHT,
        .pixfmt       = CAM_PIXFMT_RGB565_BE,
        .mode         = CAM_MODE_CONTINUOUS,
        .fps_div      = CAM_FPS_DIV_1,
        .crop         = {
            .enabled        = false,
            .x_offset_px    = 0u,
            .y_offset_lines = 0u,
            .width_px       = 0u,
            .height_lines   = 0u
        },
        .hmirror      = true,
        .vflip        = true,
        .test_pattern = (CAM_APP_ENABLE_COLOR_BAR != 0)
    };
    st = cam_service_configure(&g_cam_svc, &cam_cfg);
    if (st != CAM_OK)
    {
        return st;
    }

    return cam_service_start(&g_cam_svc);
}

/**
 * @brief RTX5 worker thread executing LCD init, camera bring-up, optional benchmark, and frame loop.
 * @param[in] arg  Thread argument (unused).
 */
static void cam_app_thread(void *arg)
{
    (void)arg;

    st7735_io_t lcd_io = { 0 };
    if ((st7735_port_h7_init(&s_lcd_port, &lcd_io) == 0) &&
        (st7735_init(&s_lcd, &lcd_io, &st7735_cfg_weact_096_hannstar) == ST7735_OK))
    {
        s_lcd_ready = true;
        (void)st7735_fill_screen(&s_lcd, ST7735_COLOR_BLACK);
        (void)st7735_set_backlight(&s_lcd, 100u);
        (void)st7735_gfx_draw_string(&s_lcd, 6u, 34u, "OV7725 INIT...",
                                     &st7735_font_7x10,
                                     ST7735_UI_COLOR_ACCENT,
                                     ST7735_COLOR_BLACK, false);
    }

    cam_status_t st = cam_app_hw_init();
    g_cam_last_status = st;
    if (st != CAM_OK)
    {
        cam_app_lcd_show_error(st);
        (void)osThreadTerminate(osThreadGetId());
        return;
    }

#if (CAM_APP_RUN_FPS_BENCH != 0)
    cam_app_run_fps_benchmark();
#endif

    if (s_lcd_ready)
    {
        (void)st7735_fill_screen(&s_lcd, ST7735_COLOR_BLACK);
    }

    s_fps_t0     = app_get_tick_ms();
    s_fps_frames = 0u;
    g_cam_fps    = 0u;

    for (;;)
    {
        cam_frame_t frame;
        st = cam_service_acquire_frame(&g_cam_svc, &frame, 1000u);
        g_cam_last_status = st;

        if (st == CAM_OK)
        {
            cam_app_consume_frame(&frame);
            (void)cam_service_release_frame(&g_cam_svc, &frame);
        }

        cam_stats_t snap;
        if (cam_service_get_stats(&g_cam_svc, &snap) == CAM_OK)
        {
            g_cam_stats_snapshot = snap;
        }
    }
}

/**
 * @brief  Create and start the camera application RTX5 thread.
 * @return CAM_OK on success, or CAM_ERR_NO_MEM if thread creation fails.
 */
cam_status_t cam_app_start_thread(void)
{
    static const osThreadAttr_t k_attr = {
        .name       = "cam_task",
        .stack_size = 3072u,
        .priority   = osPriorityNormal
    };

    g_cam_thread_id = osThreadNew(cam_app_thread, NULL, &k_attr);
    return (g_cam_thread_id != NULL) ? CAM_OK : CAM_ERR_NO_MEM;
}