/**
 * @file    display_task.c
 * @brief   RTX5 mini-UI demo dashboard for WeAct 0.96" ST7735 (160x80).
 */

#include "cmsis_os2.h"
#include "st7735.h"
#include "st7735_draw.h"
#include "st7735_gfx.h"
#include "st7735_port_h7.h"
#include "st7735_ui.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

static st7735_port_h7_t s_port;
static st7735_t         s_lcd;

static const osThreadAttr_t s_display_task_attr =
{
    .name       = "display",
    .stack_size = 2048U,
    .priority   = osPriorityNormal
};

/* Integer sine wave 0..100 (16 samples, no math.h / float) */
static const uint8_t s_wave_lut[16] =
{
    50U, 69U, 85U, 96U, 100U, 96U, 85U, 69U,
    50U, 31U, 15U, 4U,   0U,  4U, 15U, 31U
};

/* 8x8 1-bpp MSB-first heart icon */
static const uint8_t s_icon_heart_8x8[8] =
{
    0x00U, /* ........ */
    0x66U, /* .##..##. */
    0xFFU, /* ######## */
    0xFFU, /* ######## */
    0x7EU, /* .######. */
    0x3CU, /* ..####.. */
    0x18U, /* ...##... */
    0x00U  /* ........ */
};

static const st7735_rect_t s_card_left  = { 3U,  19U, 75U, 39U };
static const st7735_rect_t s_card_right = { 82U, 19U, 75U, 39U };
static const st7735_rect_t s_pbar_rect  = { 8U,  43U, 65U, 10U };
static const st7735_rect_t s_spark_rect = { 86U, 23U, 67U, 31U };
static const st7735_rect_t s_chart_rect = { 6U,  21U, 148U, 34U };
static const st7735_rect_t s_slider_rect = { 6U, 61U, 112U, 13U };

static uint16_t load_color(uint32_t pct)
{
    if (pct >= 80U) { return ST7735_UI_COLOR_ERR;  }
    if (pct >= 55U) { return ST7735_UI_COLOR_WARN; }
    return ST7735_UI_COLOR_OK;
}

/* -------------------------------------------------------------------------- */
/* Page 0: Telemetry Dashboard                                                */
/* -------------------------------------------------------------------------- */
static void page0_setup(void)
{
    (void)st7735_fill_screen(&s_lcd, ST7735_UI_COLOR_BG);
    (void)st7735_ui_draw_header(&s_lcd, 16U, "H750 MON", "12M5",
                                &st7735_font_7x10,
                                ST7735_UI_COLOR_TEXT,
                                ST7735_UI_COLOR_CARD,
                                ST7735_UI_COLOR_ACCENT);

    (void)st7735_ui_draw_panel(&s_lcd, s_card_left, 4U,
                               ST7735_UI_COLOR_CARD, ST7735_UI_COLOR_BORDER);
    (void)st7735_ui_draw_panel(&s_lcd, s_card_right, 4U,
                               ST7735_UI_COLOR_CARD, ST7735_UI_COLOR_BORDER);

    (void)st7735_gfx_draw_string(&s_lcd, 8U, 26U, "CPU",
                                 &st7735_font_7x10,
                                 ST7735_UI_COLOR_MUTED,
                                 ST7735_UI_COLOR_CARD, false);
    (void)st7735_gfx_draw_char(&s_lcd, 68U, 26U, '%',
                               &st7735_font_7x10,
                               ST7735_UI_COLOR_MUTED,
                               ST7735_UI_COLOR_CARD);

    /* Draw progress bar border once; subsequent updates set draw_border=false */
    (void)st7735_ui_draw_progress_bar(&s_lcd, s_pbar_rect, 0U, 100U,
                                      ST7735_UI_COLOR_OK,
                                      ST7735_UI_COLOR_TRACK,
                                      ST7735_UI_COLOR_BORDER, true);

    (void)st7735_ui_draw_badge(&s_lcd, 4U, 62U, 5U, 2U, "RUN",
                               &st7735_font_7x10,
                               ST7735_UI_COLOR_BG, ST7735_UI_COLOR_OK);
    (void)st7735_gfx_draw_string(&s_lcd, 58U, 64U, "PWM",
                                 &st7735_font_7x10,
                                 ST7735_UI_COLOR_MUTED,
                                 ST7735_UI_COLOR_BG, false);
    (void)st7735_gfx_draw_string(&s_lcd, 121U, 64U, "P:1/3",
                                 &st7735_font_7x10,
                                 ST7735_UI_COLOR_MUTED,
                                 ST7735_UI_COLOR_BG, false);
}

static void page0_update(uint32_t frame)
{
    const uint32_t load = s_wave_lut[frame & 0x0FU];
    const uint16_t col  = load_color(load);

    (void)st7735_gfx_draw_uint(&s_lcd, 35U, 22U, load, 3U,
                               &st7735_font_11x18,
                               col, ST7735_UI_COLOR_CARD);

    (void)st7735_ui_draw_progress_bar(&s_lcd, s_pbar_rect, load, 100U,
                                      col,
                                      ST7735_UI_COLOR_TRACK,
                                      ST7735_UI_COLOR_BORDER, false);

    int32_t samples[16];
    for (size_t i = 0U; i < 16U; ++i)
    {
        samples[i] = (int32_t)s_wave_lut[(frame + i) & 0x0FU];
    }
    (void)st7735_ui_draw_sparkline(&s_lcd, s_spark_rect, samples, 16U,
                                   0, 100,
                                   ST7735_UI_COLOR_ACCENT,
                                   ST7735_UI_COLOR_BG,
                                   ST7735_UI_COLOR_BORDER, true);

    /* Pulsing heart icon & toggle switch */
    const uint16_t heart_c = (frame & 1U) ? ST7735_UI_COLOR_ERR
                                          : ST7735_UI_COLOR_BORDER;
    (void)st7735_draw_bitmap_1bpp(&s_lcd, 42U, 65U, 8U, 8U, s_icon_heart_8x8,
                                  heart_c, ST7735_UI_COLOR_BG, false);

    (void)st7735_ui_draw_toggle(&s_lcd, 84U, 62U, 28U, 14U,
                                ((frame / 8U) & 1U) != 0U,
                                ST7735_UI_COLOR_ACCENT,
                                ST7735_UI_COLOR_TRACK,
                                ST7735_UI_COLOR_TEXT);
}

/* -------------------------------------------------------------------------- */
/* Page 1: Bar Chart & Slider                                                 */
/* -------------------------------------------------------------------------- */
static void page1_setup(void)
{
    (void)st7735_fill_screen(&s_lcd, ST7735_UI_COLOR_BG);
    (void)st7735_ui_draw_header(&s_lcd, 16U, "LEVELS", "P:2/3",
                                &st7735_font_7x10,
                                ST7735_UI_COLOR_TEXT,
                                ST7735_UI_COLOR_CARD,
                                ST7735_UI_COLOR_OK);
}

static void page1_update(uint32_t frame)
{
    uint16_t bars[10];
    for (size_t i = 0U; i < 10U; ++i)
    {
        bars[i] = (uint16_t)s_wave_lut[(frame + i * 2U) & 0x0FU];
    }

    (void)st7735_ui_draw_bar_chart(&s_lcd, s_chart_rect, bars, 10U, 100U, 3U,
                                   ST7735_UI_COLOR_OK,
                                   ST7735_UI_COLOR_TRACK,
                                   ST7735_UI_COLOR_BG);

    const uint32_t sval = s_wave_lut[frame & 0x0FU];
    (void)st7735_ui_draw_slider_h(&s_lcd, s_slider_rect, sval, 100U,
                                  ST7735_UI_COLOR_ACCENT,
                                  ST7735_UI_COLOR_TRACK,
                                  ST7735_UI_COLOR_TEXT,
                                  ST7735_UI_COLOR_BG);

    (void)st7735_gfx_draw_uint(&s_lcd, 124U, 63U, sval, 3U,
                               &st7735_font_7x10,
                               ST7735_UI_COLOR_TEXT,
                               ST7735_UI_COLOR_BG);
    (void)st7735_gfx_draw_char(&s_lcd, 146U, 63U, '%',
                               &st7735_font_7x10,
                               ST7735_UI_COLOR_MUTED,
                               ST7735_UI_COLOR_BG);
}

/* -------------------------------------------------------------------------- */
/* Page 2: Dynamic Sport Speedometer & Turbo Cluster (160x80)                 */
/* -------------------------------------------------------------------------- */
#define SPD_BG      ST7735_RGB565(8,   10,  16)
#define SPD_PANEL   ST7735_RGB565(18,  22,  34)
#define SPD_RIM     ST7735_RGB565(72,  84,  110)
#define SPD_DIM     ST7735_RGB565(30,  36,  52)
#define SPD_TICK    ST7735_RGB565(220, 232, 245)
#define SPD_MUTED   ST7735_RGB565(110, 125, 150)
#define SPD_CYAN    ST7735_RGB565(30,  210, 255)
#define SPD_GREEN   ST7735_RGB565(34,  220, 100)
#define SPD_AMBER   ST7735_RGB565(255, 190, 20)
#define SPD_RED     ST7735_RGB565(255, 48,  48)

#define SPD_CX      40
#define SPD_CY      42
#define TRB_CX      138
#define TRB_CY      21

/* Quarter-wave sin(0..90 deg) in 5-deg steps, Q7 scaled (0..127) */
static const int16_t s_sin_q7[19] =
{
    0,  11, 22, 33, 43, 54, 64, 73, 82, 90,
    97, 104, 110, 115, 119, 123, 125, 127, 127
};

static bool     s_spd_has_prev  = false;
static int32_t  s_spd_prev_deg  = 150;
static int32_t  s_trb_prev_deg  = 0;
static int32_t  s_trb_deg       = 0;
static uint32_t s_odo_tenth_km  = 12340U;
static char     s_prev_gear     = '\0';

static int32_t sin_q7(int32_t deg)
{
    int32_t d = deg % 360;
    if (d < 0)
    {
        d += 360;
    }

    bool neg = false;
    if (d >= 180)
    {
        d -= 180;
        neg = true;
    }
    if (d > 90)
    {
        d = 180 - d;
    }

    const int32_t idx = (d + 2) / 5;
    return neg ? -s_sin_q7[idx] : s_sin_q7[idx];
}

static int32_t cos_q7(int32_t deg)
{
    return sin_q7(deg + 90);
}

static uint16_t spd_zone_color(uint32_t step_0_to_24)
{
    if (step_0_to_24 >= 20U) { return SPD_RED;   }
    if (step_0_to_24 >= 15U) { return SPD_AMBER; }
    if (step_0_to_24 >= 8U)  { return SPD_GREEN; }
    return SPD_CYAN;
}

static void spd_draw_radial(int32_t cx, int32_t cy,
                            int32_t r0, int32_t r1,
                            int32_t deg, uint16_t color)
{
    const int32_t c = cos_q7(deg);
    const int32_t s = sin_q7(deg);
    const int32_t x0 = cx + (c * r0) / 127;
    const int32_t y0 = cy + (s * r0) / 127;
    const int32_t x1 = cx + (c * r1) / 127;
    const int32_t y1 = cy + (s * r1) / 127;
    (void)st7735_draw_line(&s_lcd, x0, y0, x1, y1, color);
}

static void spd_draw_needle(int32_t deg, uint16_t color)
{
    const int32_t tx  = SPD_CX + (cos_q7(deg) * 24) / 127;
    const int32_t ty  = SPD_CY + (sin_q7(deg) * 24) / 127;
    const int32_t bx1 = SPD_CX + (cos_q7(deg + 90) * 2) / 127;
    const int32_t by1 = SPD_CY + (sin_q7(deg + 90) * 2) / 127;
    const int32_t bx2 = SPD_CX + (cos_q7(deg - 90) * 2) / 127;
    const int32_t by2 = SPD_CY + (sin_q7(deg - 90) * 2) / 127;

    (void)st7735_draw_line(&s_lcd, bx1, by1, tx, ty, color);
    (void)st7735_draw_line(&s_lcd, bx2, by2, tx, ty, color);
    (void)st7735_draw_line(&s_lcd, SPD_CX, SPD_CY, tx, ty, color);
}

static void spd_draw_hub(void)
{
    (void)st7735_fill_circle(&s_lcd, SPD_CX, SPD_CY, 4U, SPD_RED);
    (void)st7735_draw_circle(&s_lcd, SPD_CX, SPD_CY, 4U, SPD_TICK);
    (void)st7735_fill_circle(&s_lcd, SPD_CX, SPD_CY, 1U, SPD_TICK);
}

static void trb_draw_blades(int32_t deg, uint16_t color)
{
    for (int32_t k = 0; k < 3; ++k)
    {
        const int32_t a = deg + k * 60;
        const int32_t c = cos_q7(a);
        const int32_t s = sin_q7(a);
        const int32_t dx = (c * 11) / 127;
        const int32_t dy = (s * 11) / 127;
        (void)st7735_draw_line(&s_lcd,
                               TRB_CX - dx, TRB_CY - dy,
                               TRB_CX + dx, TRB_CY + dy, color);
    }
}

/* Smooth sporty pull: accelerate 0->240, hold near redline, brake back to 0 */
static uint32_t spd_profile_kmh(uint32_t phase_0_to_79)
{
    if (phase_0_to_79 < 44U)
    {
        return (phase_0_to_79 * 240U) / 43U;
    }
    if (phase_0_to_79 < 54U)
    {
        return 232U + ((phase_0_to_79 & 1U) ? 8U : 0U);
    }
    const uint32_t dec = phase_0_to_79 - 54U;
    return (dec >= 25U) ? 0U : (240U - (dec * 240U) / 25U);
}

static void page2_speedo_setup(void)
{
    s_spd_has_prev = false;
    s_prev_gear    = '\0';

    (void)st7735_fill_screen(&s_lcd, SPD_BG);

    /* Main speedometer face & bezel */
    (void)st7735_fill_circle(&s_lcd, SPD_CX, SPD_CY, 35U, SPD_PANEL);
    (void)st7735_draw_circle(&s_lcd, SPD_CX, SPD_CY, 36U, SPD_RIM);
    (void)st7735_draw_circle(&s_lcd, SPD_CX, SPD_CY, 35U, SPD_DIM);

    /* 25 dim arc slots + 9 major ticks (every 30 km/h) */
    for (uint32_t i = 0U; i <= 24U; ++i)
    {
        const int32_t deg = 150 + (int32_t)(i * 10U);
        spd_draw_radial(SPD_CX, SPD_CY, 31, 34, deg, SPD_DIM);
        if ((i % 3U) == 0U)
        {
            spd_draw_radial(SPD_CX, SPD_CY, 26, 30, deg, SPD_TICK);
        }
    }

    spd_draw_hub();

    /* Subtle divider between dial and right telemetry stack */
    (void)st7735_draw_vline(&s_lcd, 79U, 6U, 68U, SPD_DIM);

    /* Gear indicator label + frame */
    (void)st7735_gfx_draw_string(&s_lcd, 84U, 4U, "GEAR",
                                 &st7735_font_7x10, SPD_MUTED, SPD_BG, false);
    (void)st7735_fill_round_rect(&s_lcd, 84U, 15U, 30U, 23U, 4U, SPD_PANEL);
    (void)st7735_draw_round_rect(&s_lcd, 84U, 15U, 30U, 23U, 4U, SPD_RIM);

    /* Spinning turbo rotor housing */
    (void)st7735_fill_circle(&s_lcd, TRB_CX, TRB_CY, 13U, SPD_PANEL);
    (void)st7735_draw_circle(&s_lcd, TRB_CX, TRB_CY, 14U, SPD_RIM);

    /* Static labels */
    (void)st7735_gfx_draw_string(&s_lcd, 84U, 54U, "KM/H",
                                 &st7735_font_7x10, SPD_MUTED, SPD_BG, false);
    (void)st7735_gfx_draw_string(&s_lcd, 84U, 66U, "ODO",
                                 &st7735_font_7x10, SPD_MUTED, SPD_BG, false);
}

static void page2_speedo_update(uint32_t frame)
{
    const uint32_t speed   = spd_profile_kmh(frame % 80U);
    const uint32_t lit_idx = (speed * 24U) / 240U;
    const int32_t  deg     = 150 + (int32_t)speed;  /* 1 km/h == 1 degree! */
    const uint16_t zone_c  = spd_zone_color(lit_idx);

    /* Gear and simulated sawtooth RPM across 40 km/h bands */
    char     gear;
    uint32_t rpm_pct;
    if (speed == 0U)
    {
        gear    = 'N';
        rpm_pct = 15U;
    }
    else
    {
        uint32_t g = 1U + (speed / 40U);
        if (g > 6U) { g = 6U; }
        gear    = (char)('0' + (uint8_t)g);
        rpm_pct = (speed >= 225U) ? 100U : (28U + ((speed % 40U) * 72U) / 40U);
    }

    /* Update glowing arc segments */
    for (uint32_t i = 0U; i <= 24U; ++i)
    {
        const int32_t a   = 150 + (int32_t)(i * 10U);
        const uint16_t ac = (i <= lit_idx) ? spd_zone_color(i) : SPD_DIM;
        spd_draw_radial(SPD_CX, SPD_CY, 31, 34, a, ac);
    }

    /* Update needle cleanly (erase old position first, then redraw hub) */
    if (!s_spd_has_prev || (deg != s_spd_prev_deg))
    {
        if (s_spd_has_prev)
        {
            spd_draw_needle(s_spd_prev_deg, SPD_PANEL);
        }
        spd_draw_needle(deg, (lit_idx >= 20U) ? SPD_RED : SPD_AMBER);
        spd_draw_hub();
        s_spd_prev_deg = deg;
        s_spd_has_prev = true;
    }

    /* Big digital speed inside bottom cutout of dial */
    (void)st7735_gfx_draw_uint(&s_lcd, 24U, 55U, speed, 3U,
                               &st7735_font_11x18, SPD_TICK, SPD_PANEL);

    /* Gear badge (only redraw border/char when gear changes) */
    if (gear != s_prev_gear)
    {
        (void)st7735_draw_round_rect(&s_lcd, 84U, 15U, 30U, 23U, 4U, zone_c);
        (void)st7735_gfx_draw_char(&s_lcd, 94U, 18U, gear,
                                   &st7735_font_11x18,
                                   (gear == 'N') ? SPD_CYAN : zone_c,
                                   SPD_PANEL);
        s_prev_gear = gear;
    }

    /* Spinning turbo rotor (rotates faster at higher speed) */
    if (s_spd_has_prev)
    {
        trb_draw_blades(s_trb_prev_deg, SPD_PANEL);
    }
    s_trb_deg = (s_trb_deg + 10 + (int32_t)(speed / 12U)) % 360;
    trb_draw_blades(s_trb_deg, zone_c);
    (void)st7735_fill_circle(&s_lcd, TRB_CX, TRB_CY, 3U, SPD_TICK);
    s_trb_prev_deg = s_trb_deg;

    /* 10-segment RPM shift bar (x=84..152, y=42..50) */
    const uint32_t rpm_lit = (rpm_pct * 10U) / 100U;
    for (uint32_t b = 0U; b < 10U; ++b)
    {
        const uint16_t bx = (uint16_t)(84U + b * 7U);
        uint16_t bc = SPD_DIM;
        if (b < rpm_lit)
        {
            bc = (b >= 8U) ? SPD_RED : ((b >= 6U) ? SPD_AMBER : SPD_GREEN);
        }
        (void)st7735_fill_rect(&s_lcd, bx, 42U, 6U, 9U, bc);
    }

    /* Blinking turn arrows + redline shift LED */
    const bool blink = ((frame / 3U) & 1U) != 0U;
    const uint16_t l_col = ((speed > 170U) && blink) ? SPD_AMBER : SPD_DIM;
    const uint16_t r_col = ((speed < 60U) && (speed > 0U) && blink) ? SPD_AMBER : SPD_DIM;
    const uint16_t led_c = ((rpm_pct >= 90U) && (frame & 1U)) ? SPD_RED : SPD_DIM;

    (void)st7735_fill_triangle(&s_lcd, 124, 58, 131, 54, 131, 62, l_col);
    (void)st7735_fill_circle(&s_lcd, 137, 58, 3U, led_c);
    (void)st7735_fill_triangle(&s_lcd, 150, 58, 143, 54, 143, 62, r_col);

    /* Rolling odometer */
    s_odo_tenth_km += (speed / 45U);
    (void)st7735_gfx_draw_uint(&s_lcd, 110U, 66U, s_odo_tenth_km % 100000U, 5U,
                               &st7735_font_7x10, SPD_TICK, SPD_BG);
}


/* -------------------------------------------------------------------------- */
/* Page 3: Fallout / Pip-Boy 3000 Terminal (160x80)                           */
/* -------------------------------------------------------------------------- */
#define PB_BG       ST7735_RGB565(2,   10,  4)    /* Deep CRT glass           */
#define PB_GRID     ST7735_RGB565(6,   38,  16)   /* Subtle phosphor grid     */
#define PB_DIM      ST7735_RGB565(12,  82,  30)   /* Inactive bar track       */
#define PB_MID      ST7735_RGB565(20,  175, 62)   /* Standard Pip-Boy green   */
#define PB_BRIGHT   ST7735_RGB565(100, 255, 130)  /* Active bright phosphor   */
#define PB_WARN     ST7735_RGB565(255, 185, 25)   /* Geiger amber alert       */

static const st7735_rect_t s_pb_hp_bar = { 23U, 29U, 44U, 8U };
static const st7735_rect_t s_pb_ap_bar = { 23U, 41U, 44U, 8U };

/* 24-sample heartbeat (ECG) waveform, range 0..100, baseline = 40 */
static const int32_t s_pb_ecg_lut[24] =
{
    40, 40, 44, 49, 44, 40, 40, 26,
    98, 10, 40, 40, 46, 58, 60, 49,
    40, 40, 40, 40, 40, 40, 40, 40
};

static void pb_draw_crt_grid(uint16_t x, uint16_t y, uint16_t w, uint16_t h)
{
    for (uint16_t gx = (uint16_t)(x + 15U); gx < (uint16_t)(x + w); gx = (uint16_t)(gx + 16U))
    {
        (void)st7735_draw_vline(&s_lcd, gx, y, h, PB_GRID);
    }
    for (uint16_t gy = (uint16_t)(y + 13U); gy < (uint16_t)(y + h); gy = (uint16_t)(gy + 13U))
    {
        (void)st7735_draw_hline(&s_lcd, x, gy, w, PB_GRID);
    }
}

static void pb_draw_battery(uint16_t x, uint16_t y, uint8_t level_pct)
{
    /* Outer body 12x7 + right terminal nub 2x3 */
    (void)st7735_draw_rect(&s_lcd, x, y, 12U, 7U, PB_BRIGHT);
    (void)st7735_fill_rect(&s_lcd, (uint16_t)(x + 12U), (uint16_t)(y + 2U),
                           2U, 3U, PB_BRIGHT);

    const uint16_t fill_w = (uint16_t)(((uint32_t)level_pct * 8U) / 100U);
    if (fill_w > 0U)
    {
        (void)st7735_fill_rect(&s_lcd, (uint16_t)(x + 2U), (uint16_t)(y + 2U),
                               fill_w, 3U, PB_BRIGHT);
    }
}

static void page3_pipboy_setup(void)
{
    (void)st7735_fill_screen(&s_lcd, PB_BG);

    /* Top tab bar: inverted active STAT tab + inactive INV / DATA / MAP */
    (void)st7735_fill_rect(&s_lcd, 4U, 0U, 32U, 12U, PB_BRIGHT);
    (void)st7735_gfx_draw_string_transp(&s_lcd, 6U, 1U, "STAT",
                                        &st7735_font_7x10, PB_BG, false);
    (void)st7735_gfx_draw_string_transp(&s_lcd, 42U, 1U, "INV",
                                        &st7735_font_7x10, PB_MID, false);
    (void)st7735_gfx_draw_string_transp(&s_lcd, 72U, 1U, "DATA",
                                        &st7735_font_7x10, PB_MID, false);
    (void)st7735_gfx_draw_string_transp(&s_lcd, 109U, 1U, "MAP",
                                        &st7735_font_7x10, PB_MID, false);
    pb_draw_battery(142U, 3U, 80U);

    /* Outer CRT frame */
    (void)st7735_draw_hline(&s_lcd, 2U, 12U, 156U, PB_BRIGHT);
    (void)st7735_draw_hline(&s_lcd, 2U, 78U, 156U, PB_MID);
    (void)st7735_draw_vline(&s_lcd, 2U, 12U, 67U, PB_MID);
    (void)st7735_draw_vline(&s_lcd, 157U, 12U, 67U, PB_MID);

    /* Subtle CRT grid inside main viewport */
    pb_draw_crt_grid(3U, 13U, 154U, 53U);

    /* Identity line */
    (void)st7735_gfx_draw_string_transp(&s_lcd, 6U, 15U, "LVL:15 DrGEBB",
                                        &st7735_font_7x10, PB_BRIGHT, false);

    /* HP / AP labels, "/100" suffixes and bar borders (drawn once) */
    (void)st7735_gfx_draw_string_transp(&s_lcd, 6U, 28U, "HP",
                                        &st7735_font_7x10, PB_BRIGHT, false);
    (void)st7735_gfx_draw_string_transp(&s_lcd, 91U, 28U, "/100",
                                        &st7735_font_7x10, PB_MID, false);
    (void)st7735_ui_draw_progress_bar(&s_lcd, s_pb_hp_bar, 76U, 100U,
                                      PB_BRIGHT, PB_DIM, PB_MID, true);

    (void)st7735_gfx_draw_string_transp(&s_lcd, 6U, 40U, "AP",
                                        &st7735_font_7x10, PB_BRIGHT, false);
    (void)st7735_gfx_draw_string_transp(&s_lcd, 91U, 40U, "/100",
                                        &st7735_font_7x10, PB_MID, false);
    (void)st7735_ui_draw_progress_bar(&s_lcd, s_pb_ap_bar, 64U, 100U,
                                      PB_BRIGHT, PB_DIM, PB_MID, true);

    /* Radiation warning triangle frame + label + amber underline */
    (void)st7735_draw_triangle(&s_lcd, 126, 16, 150, 16, 138, 36, PB_BRIGHT);
    (void)st7735_gfx_draw_string_transp(&s_lcd, 124U, 39U, "RADS",
                                        &st7735_font_7x10, PB_BRIGHT, false);
    (void)st7735_draw_hline(&s_lcd, 126U, 61U, 24U, PB_WARN);

    /* Footer bar */
    (void)st7735_draw_hline(&s_lcd, 2U, 66U, 156U, PB_MID);
    (void)st7735_fill_rect(&s_lcd, 3U, 67U, 154U, 11U, PB_BG);
    (void)st7735_gfx_draw_string(&s_lcd, 13U, 68U, "VAULT-TEC :: SECURE",
                                 &st7735_font_7x10, PB_MID, PB_BG, false);
}

static void page3_pipboy_update(uint32_t frame)
{
    /* Animated HP / AP / RADS values (pure integer) */
    const uint32_t hp   = 56U + (s_wave_lut[frame & 0x0FU] * 40U) / 100U;
    const uint32_t ap   = 35U + (s_wave_lut[(frame + 5U) & 0x0FU] * 60U) / 100U;
    const uint32_t rads = 18U + (frame % 16U);

    (void)st7735_ui_draw_progress_bar(&s_lcd, s_pb_hp_bar, hp, 100U,
                                      PB_BRIGHT, PB_DIM, PB_MID, false);
    (void)st7735_gfx_draw_uint(&s_lcd, 70U, 28U, hp, 3U,
                               &st7735_font_7x10, PB_BRIGHT, PB_BG);

    (void)st7735_ui_draw_progress_bar(&s_lcd, s_pb_ap_bar, ap, 100U,
                                      PB_BRIGHT, PB_DIM, PB_MID, false);
    (void)st7735_gfx_draw_uint(&s_lcd, 70U, 40U, ap, 3U,
                               &st7735_font_7x10, PB_BRIGHT, PB_BG);

    /* Pulsing "!" inside the radiation triangle + RADS counter */
    const uint16_t bang_col = ((frame & 3U) < 2U) ? PB_WARN : PB_BRIGHT;
    (void)st7735_fill_rect(&s_lcd, 137U, 20U, 3U, 8U, bang_col);
    (void)st7735_fill_rect(&s_lcd, 137U, 30U, 3U, 2U, bang_col);

    (void)st7735_gfx_draw_char(&s_lcd, 127U, 50U, '+',
                               &st7735_font_7x10, PB_BRIGHT, PB_BG);
    (void)st7735_gfx_draw_uint(&s_lcd, 134U, 50U, rads, 2U,
                               &st7735_font_7x10, PB_BRIGHT, PB_BG);

    /* Scrolling ECG scope inside (6, 51, 112, 14) with CRT grid preserved */
    (void)st7735_fill_rect(&s_lcd, 6U, 51U, 112U, 14U, PB_BG);
    (void)st7735_draw_hline(&s_lcd, 6U, 59U, 112U, PB_GRID);
    for (uint16_t gx = 18U; gx < 118U; gx = (uint16_t)(gx + 16U))
    {
        (void)st7735_draw_vline(&s_lcd, gx, 51U, 14U, PB_GRID);
    }

    int32_t prev_x = 6;
    int32_t prev_y = 64 - (s_pb_ecg_lut[frame % 24U] * 13) / 100;
    for (size_t i = 1U; i < 24U; ++i)
    {
        const int32_t cur_x = 6 + (int32_t)((i * 111U) / 23U);
        const int32_t cur_y = 64 - (s_pb_ecg_lut[(frame + i) % 24U] * 13) / 100;
        (void)st7735_draw_line(&s_lcd, prev_x, prev_y, cur_x, cur_y, PB_BRIGHT);
        prev_x = cur_x;
        prev_y = cur_y;
    }
}



/* -------------------------------------------------------------------------- */
/* RTX5 Display Thread                                                        */
/* -------------------------------------------------------------------------- */
static void display_task(void *arg)
{
    (void)arg;
    st7735_io_t io = { 0 };

    if (st7735_port_h7_init(&s_port, &io) != 0)
    {
        osThreadExit();
        return;
    }

    if (st7735_init(&s_lcd, &io, &st7735_cfg_weact_096_hannstar) != ST7735_OK)
    {
        (void)st7735_port_h7_deinit(&s_port);
        osThreadExit();
        return;
    }

    page0_setup();
    page0_update(0U);
    (void)st7735_set_backlight(&s_lcd, 100U);

    uint32_t frame     = 0U;
    uint32_t page      = 0U;
    uint32_t last_page = 0U;

    for (;;)
    {
        page = (frame / 40U) % 4U;  /* Switch page every ~4 s @ 100 ms */
        if (page != last_page)
        {
            if (page == 0U)      { page0_setup();        }
            else if (page == 1U) { page1_setup();        }
            else if (page == 2U) { page2_speedo_setup(); }
            else                 { page3_pipboy_setup(); }
            last_page = page;
        }

        if (page == 0U)      { page0_update(frame);        }
        else if (page == 1U) { page1_update(frame);        }
        else if (page == 2U) { page2_speedo_update(frame); }
        else if (page == 3U) { page3_pipboy_update(frame); }

        ++frame;
        (void)osDelay(100U);
    }
}

osThreadId_t display_task_start(void)
{
    return osThreadNew(display_task, NULL, &s_display_task_attr);
}