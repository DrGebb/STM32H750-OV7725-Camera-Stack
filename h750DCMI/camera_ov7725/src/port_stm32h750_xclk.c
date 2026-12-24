/**
 * @file    port_stm32h750_xclk.c
 * @brief   Bare-metal XCLK generator implementation on PA8 (MCO1 from HSI48/HSE or TIM1_CH1) using CMSIS registers.
 */

#include "port_stm32h750_xclk.h"
#include "stm32h750xx.h"

/** @brief GPIOA pin index used for XCLK output. */
#define XCLK_PIN                    (8u)    /* PA8 */
/** @brief Alternate function number for MCO1 on PA8. */
#define XCLK_AF_MCO1                (0u)
/** @brief Alternate function number for TIM1_CH1 on PA8. */
#define XCLK_AF_TIM1                (1u)

/** @brief RCC_CFGR.MCO1 selector value for HSE. */
#define XCLK_MCO1_SRC_HSE           (2u)    /* RCC_CFGR.MCO1[2:0] = 010 */
/** @brief RCC_CFGR.MCO1 selector value for HSI48. */
#define XCLK_MCO1_SRC_HSI48         (4u)    /* RCC_CFGR.MCO1[2:0] = 100 */

/** @brief Nominal HSI48 oscillator frequency in Hz. */
#define XCLK_HSI48_DEFAULT_HZ       (48000000u)
/** @brief Maximum polling iterations when waiting for oscillator ready flags. */
#define XCLK_OSC_READY_TIMEOUT      (1000000u)

/**
 * @brief Write a 2-bit configuration field for a GPIOA pin.
 * @param[in,out] reg  Target GPIOA register (MODER, OSPEEDR, or PUPDR).
 * @param[in]     pin  Pin index (0..15).
 * @param[in]     val  2-bit field value.
 */
static void gpioa_set_pin_field2(volatile uint32_t *reg, uint32_t pin, uint32_t val)
{
    uint32_t shift = pin * 2u;
    *reg = (*reg & ~(0x3u << shift)) | ((val & 0x3u) << shift);
}

/**
 * @brief Assign an alternate function number to a GPIOA pin.
 * @param[in] pin  Pin index (0..15).
 * @param[in] af   Alternate function selector (0..15).
 */
static void gpioa_set_af(uint32_t pin, uint32_t af)
{
    uint32_t reg_idx = pin >> 3u;
    uint32_t shift   = (pin & 0x7u) * 4u;
    GPIOA->AFR[reg_idx] = (GPIOA->AFR[reg_idx] & ~(0xFu << shift)) | ((af & 0xFu) << shift);
}

/**
 * @brief Enable GPIOA clock and configure PA8 as a high-speed alternate-function clock output.
 * @param[in] af  Alternate function selector (XCLK_AF_MCO1 or XCLK_AF_TIM1).
 */
static void config_pa8_clk_out(uint32_t af)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN;
    (void)RCC->AHB4ENR;

    GPIOA->OTYPER &= ~(1u << XCLK_PIN);                      /* Push-Pull */
    gpioa_set_pin_field2(&GPIOA->OSPEEDR, XCLK_PIN, 3u);     /* Very High speed */
    gpioa_set_pin_field2(&GPIOA->PUPDR,   XCLK_PIN, 0u);     /* No pull */
    gpioa_set_af(XCLK_PIN, af);
    gpioa_set_pin_field2(&GPIOA->MODER,   XCLK_PIN, 2u);     /* Alternate Function */
}

/**
 * @brief  Poll RCC->CR until the specified oscillator ready bit asserts or times out.
 * @param[in] rdy_mask  Ready flag bitmask in RCC->CR.
 * @return CAM_OK when ready, or CAM_ERR_TIMEOUT on timeout.
 */
static cam_status_t wait_osc_ready(uint32_t rdy_mask)
{
    for (uint32_t i = 0u; i < XCLK_OSC_READY_TIMEOUT; i++) {
        if ((RCC->CR & rdy_mask) != 0u) {
            return CAM_OK;
        }
    }
    return CAM_ERR_TIMEOUT;
}

/**
 * @brief  Compute a rounded integer clock divider clamped to [min_div, max_div].
 * @param[in] src_hz     Source clock frequency in Hz.
 * @param[in] target_hz  Target output frequency in Hz.
 * @param[in] min_div    Minimum allowable divider.
 * @param[in] max_div    Maximum allowable divider.
 * @return Clamped integer divider value.
 */
static uint32_t calc_div_rounded(uint32_t src_hz, uint32_t target_hz, uint32_t min_div, uint32_t max_div)
{
    uint32_t div = (src_hz + (target_hz / 2u)) / target_hz;
    if (div < min_div) {
        div = min_div;
    }
    if (div > max_div) {
        div = max_div;
    }
    return div;
}

/**
 * @brief  Configure MCO1 on PA8 with the specified source oscillator and target frequency.
 * @param[in]  src_sel        RCC_CFGR.MCO1 source selector value.
 * @param[in]  src_hz         Source clock frequency in Hz.
 * @param[in]  target_hz      Desired output frequency in Hz.
 * @param[out] out_actual_hz  Optional destination pointer for the resulting frequency in Hz.
 * @return CAM_OK on success, or CAM_ERR_INVALID_ARG if either frequency is zero.
 */
static cam_status_t start_mco1(uint32_t src_sel,
                               uint32_t src_hz,
                               uint32_t target_hz,
                               uint32_t *out_actual_hz)
{
    if ((src_hz == 0u) || (target_hz == 0u)) {
        return CAM_ERR_INVALID_ARG;
    }

    /* On STM32H7, MCO1PRE[3:0] encodes a direct divider 1..15 (0 disables MCO1 output). */
    uint32_t div = calc_div_rounded(src_hz, target_hz, 1u, 15u);

    RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_MCO1_Msk | RCC_CFGR_MCO1PRE_Msk)) |
                ((src_sel & 0x7u) << RCC_CFGR_MCO1_Pos) |
                ((div & 0xFu) << RCC_CFGR_MCO1PRE_Pos);

    config_pa8_clk_out(XCLK_AF_MCO1);

    if (out_actual_hz != NULL) {
        *out_actual_hz = src_hz / div;
    }
    return CAM_OK;
}

/**
 * @brief  Configure TIM1_CH1 on PA8 to emit a ~50% duty-cycle PWM clock signal.
 * @param[in]  tim_clk_hz     TIM1 kernel clock frequency in Hz.
 * @param[in]  target_hz      Desired output frequency in Hz.
 * @param[out] out_actual_hz  Optional destination pointer for the resulting frequency in Hz.
 * @return CAM_OK on success, or CAM_ERR_INVALID_ARG if either frequency is zero.
 */
static cam_status_t start_tim1_ch1(uint32_t tim_clk_hz,
                                   uint32_t target_hz,
                                   uint32_t *out_actual_hz)
{
    if ((tim_clk_hz == 0u) || (target_hz == 0u)) {
        return CAM_ERR_INVALID_ARG;
    }

    uint32_t div = calc_div_rounded(tim_clk_hz, target_hz, 2u, 65536u);
    uint32_t arr = div - 1u;
    uint32_t ccr = div / 2u;

    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    (void)RCC->APB2ENR;

    TIM1->CR1   &= ~TIM_CR1_CEN;
    TIM1->PSC    = 0u;
    TIM1->ARR    = arr;
    TIM1->CCR1   = ccr;
    TIM1->RCR    = 0u;

    /* CH1: PWM Mode 1 (OC1M = 0b0110) + Preload enable (OC1PE). */
    TIM1->CCMR1  = (TIM1->CCMR1 & ~(TIM_CCMR1_CC1S_Msk | TIM_CCMR1_OC1M_Msk | TIM_CCMR1_OC1PE_Msk)) |
                   (6u << TIM_CCMR1_OC1M_Pos) |
                   TIM_CCMR1_OC1PE;

    TIM1->CCER   = (TIM1->CCER & ~(TIM_CCER_CC1P_Msk | TIM_CCER_CC1NP_Msk)) |
                   TIM_CCER_CC1E;

    TIM1->EGR    = TIM_EGR_UG;
    TIM1->BDTR  |= TIM_BDTR_MOE;
    TIM1->CR1   |= TIM_CR1_ARPE | TIM_CR1_CEN;

    config_pa8_clk_out(XCLK_AF_TIM1);

    if (out_actual_hz != NULL) {
        *out_actual_hz = tim_clk_hz / div;
    }
    return CAM_OK;
}

/**
 * @brief  Start XCLK generation on PA8 using the requested clock source.
 * @param[in]  cfg            Pointer to XCLK configuration descriptor.
 * @param[out] out_actual_hz  Optional destination pointer for the achieved frequency in Hz.
 * @return CAM_OK on success, or an error status code on invalid arguments or oscillator timeout.
 */
cam_status_t port_xclk_h750_start(const port_xclk_h750_cfg_t *cfg,
                                  uint32_t *out_actual_hz)
{
    if ((cfg == NULL) || (cfg->target_hz == 0u)) {
        return CAM_ERR_INVALID_ARG;
    }

    switch (cfg->source) {
    case PORT_XCLK_SRC_MCO1_HSI48: {
        RCC->CR |= RCC_CR_HSI48ON;
        cam_status_t st = wait_osc_ready(RCC_CR_HSI48RDY);
        if (st != CAM_OK) {
            return st;
        }
        uint32_t src_hz = (cfg->src_clk_hz != 0u) ? cfg->src_clk_hz : XCLK_HSI48_DEFAULT_HZ;
        return start_mco1(XCLK_MCO1_SRC_HSI48, src_hz, cfg->target_hz, out_actual_hz);
    }

    case PORT_XCLK_SRC_MCO1_HSE: {
        if ((RCC->CR & RCC_CR_HSERDY) == 0u) {
            RCC->CR |= RCC_CR_HSEON;
            cam_status_t st = wait_osc_ready(RCC_CR_HSERDY);
            if (st != CAM_OK) {
                return st;
            }
        }
        return start_mco1(XCLK_MCO1_SRC_HSE, cfg->src_clk_hz, cfg->target_hz, out_actual_hz);
    }

    case PORT_XCLK_SRC_TIM1_CH1:
        return start_tim1_ch1(cfg->src_clk_hz, cfg->target_hz, out_actual_hz);

    default:
        return CAM_ERR_INVALID_ARG;
    }
}

/**
 * @brief Stop XCLK output on PA8 and reconfigure the pin as analog input (no pull).
 * @param[in] source  Active XCLK clock source to disable.
 */
void port_xclk_h750_stop(port_xclk_src_t source)
{
    if (source == PORT_XCLK_SRC_TIM1_CH1) {
        TIM1->CCER &= ~TIM_CCER_CC1E;
        TIM1->CR1  &= ~TIM_CR1_CEN;
    } else {
        /* MCO1PRE = 0 disables the MCO1 output; HSI48/HSE oscillators remain enabled for other peripherals (e.g., USB/PLL). */
        RCC->CFGR &= ~RCC_CFGR_MCO1PRE_Msk;
    }

    gpioa_set_pin_field2(&GPIOA->PUPDR, XCLK_PIN, 0u);
    gpioa_set_pin_field2(&GPIOA->MODER, XCLK_PIN, 3u); /* Analog */
}