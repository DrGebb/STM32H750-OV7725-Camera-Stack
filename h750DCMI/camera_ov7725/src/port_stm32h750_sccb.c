/**
 * @file    port_stm32h750_sccb.c
 * @brief   Bare-metal SCCB (I2C1 PB8/PB9, AF4) port implementation using STM32H750 CMSIS registers.
 */

#include "port_stm32h750_sccb.h"
#include "stm32h750xx.h"

/** @brief GPIOB pin index for I2C1_SCL. */
#define SCCB_SCL_PIN                (8u)    /* PB8 -> I2C1_SCL (AF4) */
/** @brief GPIOB pin index for I2C1_SDA. */
#define SCCB_SDA_PIN                (9u)    /* PB9 -> I2C1_SDA (AF4) */
/** @brief Alternate function number assigned to I2C1 pins. */
#define SCCB_I2C_AF                 (4u)
/** @brief GPIOA pin index for optional DVP_PWDN control. */
#define SCCB_PWDN_PIN               (7u)    /* PA7 -> DVP_PWDN (when SB1 is closed) */

/** @brief Default per-transaction polling timeout in milliseconds. */
#define SCCB_DEFAULT_TIMEOUT_MS     (20u)
/** @brief Fallback polling loop limit when no OSAL tick callback is available. */
#define SCCB_FALLBACK_SPIN_MAX      (1000000u)
/** @brief Combined I2C interrupt/status clear mask. */
#define SCCB_CLEAR_ALL_FLAGS        (I2C_ICR_STOPCF | I2C_ICR_NACKCF | \
                                     I2C_ICR_BERRCF | I2C_ICR_ARLOCF | I2C_ICR_OVRCF)
/** @brief Combined I2C bus error status mask. */
#define SCCB_ERR_FLAGS              (I2C_ISR_NACKF | I2C_ISR_BERR | \
                                     I2C_ISR_ARLO  | I2C_ISR_OVR)

/* -------------------------------------------------------------------------- */
/* Internal GPIO and clock helpers                                            */
/* -------------------------------------------------------------------------- */

/**
 * @brief Configure the MODER field for a GPIO pin.
 * @param[in,out] port  GPIO port peripheral pointer.
 * @param[in]     pin   Pin index (0..15).
 * @param[in]     mode  2-bit mode selector.
 */
static void gpio_set_mode(GPIO_TypeDef *port, uint32_t pin, uint32_t mode)
{
    uint32_t shift = pin * 2u;
    port->MODER = (port->MODER & ~(0x3u << shift)) | ((mode & 0x3u) << shift);
}

/**
 * @brief Configure the OSPEEDR field for a GPIO pin.
 * @param[in,out] port   GPIO port peripheral pointer.
 * @param[in]     pin    Pin index (0..15).
 * @param[in]     speed  2-bit output speed selector.
 */
static void gpio_set_speed(GPIO_TypeDef *port, uint32_t pin, uint32_t speed)
{
    uint32_t shift = pin * 2u;
    port->OSPEEDR = (port->OSPEEDR & ~(0x3u << shift)) | ((speed & 0x3u) << shift);
}

/**
 * @brief Configure the PUPDR field for a GPIO pin.
 * @param[in,out] port  GPIO port peripheral pointer.
 * @param[in]     pin   Pin index (0..15).
 * @param[in]     pull  2-bit pull resistor selector.
 */
static void gpio_set_pull(GPIO_TypeDef *port, uint32_t pin, uint32_t pull)
{
    uint32_t shift = pin * 2u;
    port->PUPDR = (port->PUPDR & ~(0x3u << shift)) | ((pull & 0x3u) << shift);
}

/**
 * @brief Assign an alternate function number to a GPIO pin.
 * @param[in,out] port  GPIO port peripheral pointer.
 * @param[in]     pin   Pin index (0..15).
 * @param[in]     af    Alternate function selector (0..15).
 */
static void gpio_set_af(GPIO_TypeDef *port, uint32_t pin, uint32_t af)
{
    uint32_t reg_idx = pin >> 3u;
    uint32_t shift   = (pin & 0x7u) * 4u;
    port->AFR[reg_idx] = (port->AFR[reg_idx] & ~(0xFu << shift)) | ((af & 0xFu) << shift);
}

/** @brief Busy-wait delay targeting ~100 kHz timing during bit-banged bus recovery. */
static void short_bus_delay(void)
{
    /* Short delay targeting ~100 kHz bit-banged bus recovery timing. */
    for (volatile uint32_t i = 0u; i < 400u; i++) {
        __NOP();
    }
}

/**
 * @brief Configure PB8 and PB9 as open-drain AF4 I2C1 signals.
 * @param[in] enable_pullup  True to enable internal pull-up resistors.
 */
static void config_i2c_pins_af(bool enable_pullup)
{
    uint32_t pull = enable_pullup ? 1u : 0u; /* 1 = pull-up, 0 = no-pull */

    /* PB8 (SCL), PB9 (SDA): alternate function, open-drain, high speed, AF4. */
    GPIOB->OTYPER |= (1u << SCCB_SCL_PIN) | (1u << SCCB_SDA_PIN);

    gpio_set_speed(GPIOB, SCCB_SCL_PIN, 2u);
    gpio_set_speed(GPIOB, SCCB_SDA_PIN, 2u);
    gpio_set_pull(GPIOB, SCCB_SCL_PIN, pull);
    gpio_set_pull(GPIOB, SCCB_SDA_PIN, pull);
    gpio_set_af(GPIOB, SCCB_SCL_PIN, SCCB_I2C_AF);
    gpio_set_af(GPIOB, SCCB_SDA_PIN, SCCB_I2C_AF);
    gpio_set_mode(GPIOB, SCCB_SCL_PIN, 2u);
    gpio_set_mode(GPIOB, SCCB_SDA_PIN, 2u);
}

/**
 * @brief Configure PA7 as a push-pull output initialized to the inactive PWDN level.
 * @param[in] cfg  Pointer to SCCB port configuration.
 */
static void config_pwdn_pin(const port_sccb_h750_cfg_t *cfg)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN;
    (void)RCC->AHB4ENR;

    /* Drive inactive level (active operating mode) before enabling output mode. */
    if (cfg->pwdn_active_high) {
        GPIOA->BSRR = (1u << (SCCB_PWDN_PIN + 16u)); /* LOW */
    } else {
        GPIOA->BSRR = (1u << SCCB_PWDN_PIN);         /* HIGH */
    }

    GPIOA->OTYPER &= ~(1u << SCCB_PWDN_PIN);         /* Push-Pull */
    gpio_set_speed(GPIOA, SCCB_PWDN_PIN, 0u);        /* Low speed */
    gpio_set_pull(GPIOA, SCCB_PWDN_PIN, 0u);         /* No pull */
    gpio_set_mode(GPIOA, SCCB_PWDN_PIN, 1u);         /* Output */
}

/**
 * @brief  Compute I2C_TIMINGR for Standard Mode (~100 kHz) over I2CCLK in [1, 128] MHz.
 *
 * Timing constraints:
 *   t_SCLL   >= 5.0 us
 *   t_SCLH   >= 4.5 us
 *   t_SDADEL >= 0.4..0.5 us
 *   t_SCLDEL >= 1.25 us
 *
 * @param[in]  i2c_clk_hz   I2C1 kernel clock frequency in Hz.
 * @param[out] out_timingr  Destination pointer for the encoded I2C_TIMINGR value.
 * @return CAM_OK on success, or CAM_ERR_INVALID_ARG if clock or timing fields are out of range.
 */
static cam_status_t compute_timingr_100k(uint32_t i2c_clk_hz, uint32_t *out_timingr)
{
    if ((i2c_clk_hz < 1000000u) || (i2c_clk_hz > 128000000u) || (out_timingr == NULL)) {
        return CAM_ERR_INVALID_ARG;
    }

    /* Target prescaled clock <= 8 MHz; prescaler divisor range is 1..16. */
    uint32_t div = (i2c_clk_hz + 7999999u) / 8000000u;
    if (div == 0u) {
        div = 1u;
    }
    if (div > 16u) {
        div = 16u;
    }

    uint32_t presc   = div - 1u;
    uint32_t f_presc = i2c_clk_hz / div;

    uint32_t scll_cnt   = (uint32_t)(((uint64_t)f_presc * 5000u + 999999999u) / 1000000000u);
    uint32_t sclh_cnt   = (uint32_t)(((uint64_t)f_presc * 4500u + 999999999u) / 1000000000u);
    uint32_t scldel_cnt = (uint32_t)(((uint64_t)f_presc * 1250u + 999999999u) / 1000000000u);
    uint32_t sdadel     = (uint32_t)(((uint64_t)f_presc * 500u) / 1000000000u);

    if ((scll_cnt == 0u) || (sclh_cnt == 0u) || (scldel_cnt == 0u)) {
        return CAM_ERR_INVALID_ARG;
    }

    uint32_t scll   = scll_cnt - 1u;
    uint32_t sclh   = sclh_cnt - 1u;
    uint32_t scldel = scldel_cnt - 1u;

    if ((scll > 0xFFu) || (sclh > 0xFFu) || (scldel > 0x0Fu) || (sdadel > 0x0Fu)) {
        return CAM_ERR_INVALID_ARG;
    }

    *out_timingr = (presc  << I2C_TIMINGR_PRESC_Pos)  |
                   (scldel << I2C_TIMINGR_SCLDEL_Pos) |
                   (sdadel << I2C_TIMINGR_SDADEL_Pos) |
                   (sclh   << I2C_TIMINGR_SCLH_Pos)   |
                   (scll   << I2C_TIMINGR_SCLL_Pos);

    return CAM_OK;
}

/**
 * @brief Reset I2C1, program TIMINGR, clear pending flags, and enable the peripheral.
 * @param[in] timingr  Precomputed I2C_TIMINGR register value.
 */
static void i2c1_hw_reset_and_enable(uint32_t timingr)
{
    I2C1->CR1 &= ~I2C_CR1_PE;

    RCC->APB1LRSTR |= RCC_APB1LRSTR_I2C1RST;
    (void)RCC->APB1LRSTR;
    RCC->APB1LRSTR &= ~RCC_APB1LRSTR_I2C1RST;
    (void)RCC->APB1LRSTR;

    I2C1->TIMINGR = timingr;
    I2C1->ICR     = SCCB_CLEAR_ALL_FLAGS;
    I2C1->CR1     = I2C_CR1_PE; /* Analog filter enabled (ANFOFF = 0), digital filter disabled (DNF = 0). */
}

/* -------------------------------------------------------------------------- */
/* Flag polling helpers with timeout                                          */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Return the current OSAL millisecond tick counter.
 * @param[in] ctx  Pointer to SCCB port context.
 * @return Tick count in milliseconds, or 0 if unavailable.
 */
static uint32_t get_tick_ms(const port_sccb_h750_ctx_t *ctx)
{
    if ((ctx->osal != NULL) && (ctx->osal->get_tick_ms != NULL)) {
        return ctx->osal->get_tick_ms(ctx->osal->ctx);
    }
    return 0u;
}

/**
 * @brief  Check whether an OSAL millisecond tick source is configured.
 * @param[in] ctx  Pointer to SCCB port context.
 * @return true if get_tick_ms is available, false otherwise.
 */
static bool has_tick(const port_sccb_h750_ctx_t *ctx)
{
    return (ctx->osal != NULL) && (ctx->osal->get_tick_ms != NULL);
}

/**
 * @brief  Wait until the I2C1 BUSY flag clears or the timeout expires.
 * @param[in] ctx  Pointer to SCCB port context.
 * @return CAM_OK when idle, or CAM_ERR_TIMEOUT on timeout.
 */
static cam_status_t wait_not_busy(const port_sccb_h750_ctx_t *ctx)
{
    uint32_t start = get_tick_ms(ctx);
    uint32_t spin  = 0u;

    while ((I2C1->ISR & I2C_ISR_BUSY) != 0u) {
        if (has_tick(ctx)) {
            if ((get_tick_ms(ctx) - start) >= ctx->cfg.timeout_ms) {
                return CAM_ERR_TIMEOUT;
            }
        } else if (++spin >= SCCB_FALLBACK_SPIN_MAX) {
            return CAM_ERR_TIMEOUT;
        }
    }
    return CAM_OK;
}

/**
 * @brief  Wait for a target I2C1 ISR flag while monitoring bus error flags and timeout.
 * @param[in] ctx   Pointer to SCCB port context.
 * @param[in] flag  ISR status bitmask to wait for.
 * @return CAM_OK if flag asserts, CAM_ERR_BUS_IO on bus error, or CAM_ERR_TIMEOUT on timeout.
 */
static cam_status_t wait_flag_or_err(const port_sccb_h750_ctx_t *ctx, uint32_t flag)
{
    uint32_t start = get_tick_ms(ctx);
    uint32_t spin  = 0u;

    for (;;) {
        uint32_t isr = I2C1->ISR;
        if ((isr & flag) != 0u) {
            return CAM_OK;
        }
        if ((isr & SCCB_ERR_FLAGS) != 0u) {
            return CAM_ERR_BUS_IO;
        }

        if (has_tick(ctx)) {
            if ((get_tick_ms(ctx) - start) >= ctx->cfg.timeout_ms) {
                return CAM_ERR_TIMEOUT;
            }
        } else if (++spin >= SCCB_FALLBACK_SPIN_MAX) {
            return CAM_ERR_TIMEOUT;
        }
    }
}

/**
 * @brief  Wait for STOPF, clear all status flags, and report any latched bus errors.
 * @param[in] ctx  Pointer to SCCB port context.
 * @return CAM_OK on clean STOP, CAM_ERR_BUS_IO on error flags, or CAM_ERR_TIMEOUT on timeout.
 */
static cam_status_t finish_stop_check(const port_sccb_h750_ctx_t *ctx)
{
    uint32_t start = get_tick_ms(ctx);
    uint32_t spin  = 0u;

    while ((I2C1->ISR & I2C_ISR_STOPF) == 0u) {
        if (has_tick(ctx)) {
            if ((get_tick_ms(ctx) - start) >= ctx->cfg.timeout_ms) {
                I2C1->ICR = SCCB_CLEAR_ALL_FLAGS;
                return CAM_ERR_TIMEOUT;
            }
        } else if (++spin >= SCCB_FALLBACK_SPIN_MAX) {
            I2C1->ICR = SCCB_CLEAR_ALL_FLAGS;
            return CAM_ERR_TIMEOUT;
        }
    }

    uint32_t isr = I2C1->ISR;
    I2C1->ICR = SCCB_CLEAR_ALL_FLAGS;

    if ((isr & SCCB_ERR_FLAGS) != 0u) {
        return CAM_ERR_BUS_IO;
    }
    return CAM_OK;
}

/* -------------------------------------------------------------------------- */
/* cam_bus_ops_t operations                                                   */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Execute an 8-bit SCCB register write transaction.
 * @param[in] vctx   Pointer to port_sccb_h750_ctx_t context.
 * @param[in] addr7  7-bit slave address.
 * @param[in] reg    Register address.
 * @param[in] val    Value to write.
 * @return CAM_OK on success, or an error status code on bus failure or timeout.
 */
static cam_status_t sccb_reg_write8(void *vctx, uint8_t addr7, uint8_t reg, uint8_t val)
{
    port_sccb_h750_ctx_t *ctx = (port_sccb_h750_ctx_t *)vctx;
    if ((ctx == NULL) || !ctx->initialized) {
        return CAM_ERR_INVALID_STATE;
    }

    cam_status_t st = wait_not_busy(ctx);
    if (st != CAM_OK) {
        return st;
    }

    I2C1->ICR = SCCB_CLEAR_ALL_FLAGS;
    I2C1->CR2 = (((uint32_t)addr7 & 0x7Fu) << 1) |
                (2u << I2C_CR2_NBYTES_Pos)       |
                I2C_CR2_AUTOEND                  |
                I2C_CR2_START;

    st = wait_flag_or_err(ctx, I2C_ISR_TXIS);
    if (st != CAM_OK) {
        (void)finish_stop_check(ctx);
        return st;
    }
    I2C1->TXDR = reg;

    st = wait_flag_or_err(ctx, I2C_ISR_TXIS);
    if (st != CAM_OK) {
        (void)finish_stop_check(ctx);
        return st;
    }
    I2C1->TXDR = val;

    return finish_stop_check(ctx);
}

/**
 * @brief  Execute a two-phase 8-bit SCCB register read transaction (STOP between phases).
 * @param[in]  vctx   Pointer to port_sccb_h750_ctx_t context.
 * @param[in]  addr7  7-bit slave address.
 * @param[in]  reg    Register address.
 * @param[out] val    Destination pointer for read value.
 * @return CAM_OK on success, or an error status code on invalid arguments, bus error, or timeout.
 */
static cam_status_t sccb_reg_read8(void *vctx, uint8_t addr7, uint8_t reg, uint8_t *val)
{
    port_sccb_h750_ctx_t *ctx = (port_sccb_h750_ctx_t *)vctx;
    if ((ctx == NULL) || !ctx->initialized) {
        return CAM_ERR_INVALID_STATE;
    }
    if (val == NULL) {
        return CAM_ERR_INVALID_ARG;
    }

    /* SCCB Phase 1: write register address followed by STOP (no Repeated Start). */
    cam_status_t st = wait_not_busy(ctx);
    if (st != CAM_OK) {
        return st;
    }

    I2C1->ICR = SCCB_CLEAR_ALL_FLAGS;
    I2C1->CR2 = (((uint32_t)addr7 & 0x7Fu) << 1) |
                (1u << I2C_CR2_NBYTES_Pos)       |
                I2C_CR2_AUTOEND                  |
                I2C_CR2_START;

    st = wait_flag_or_err(ctx, I2C_ISR_TXIS);
    if (st != CAM_OK) {
        (void)finish_stop_check(ctx);
        return st;
    }
    I2C1->TXDR = reg;

    st = finish_stop_check(ctx);
    if (st != CAM_OK) {
        return st;
    }

    /* SCCB Phase 2: read 1 byte followed by NACK and STOP. */
    st = wait_not_busy(ctx);
    if (st != CAM_OK) {
        return st;
    }

    I2C1->ICR = SCCB_CLEAR_ALL_FLAGS;
    I2C1->CR2 = (((uint32_t)addr7 & 0x7Fu) << 1) |
                I2C_CR2_RD_WRN                   |
                (1u << I2C_CR2_NBYTES_Pos)       |
                I2C_CR2_AUTOEND                  |
                I2C_CR2_START;

    st = wait_flag_or_err(ctx, I2C_ISR_RXNE);
    if (st != CAM_OK) {
        (void)finish_stop_check(ctx);
        return st;
    }
    *val = (uint8_t)(I2C1->RXDR & 0xFFu);

    return finish_stop_check(ctx);
}

/**
 * @brief Drive the optional PA7 PWDN signal according to configured polarity.
 * @param[in] vctx         Pointer to port_sccb_h750_ctx_t context.
 * @param[in] assert_pwdn  True to assert power-down mode, false to deassert.
 */
static void sccb_set_pwdn(void *vctx, bool assert_pwdn)
{
    port_sccb_h750_ctx_t *ctx = (port_sccb_h750_ctx_t *)vctx;
    if ((ctx == NULL) || !ctx->cfg.use_pa7_pwdn) {
        return;
    }

    bool drive_high = ctx->cfg.pwdn_active_high ? assert_pwdn : !assert_pwdn;
    if (drive_high) {
        GPIOA->BSRR = (1u << SCCB_PWDN_PIN);
    } else {
        GPIOA->BSRR = (1u << (SCCB_PWDN_PIN + 16u));
    }
}

/**
 * @brief  vtable adapter forwarding bus recovery requests to port_sccb_h750_recover().
 * @param[in] vctx  Pointer to port_sccb_h750_ctx_t context.
 * @return Status code returned by port_sccb_h750_recover().
 */
static cam_status_t sccb_bus_recover_cb(void *vctx)
{
    return port_sccb_h750_recover((port_sccb_h750_ctx_t *)vctx);
}

/* -------------------------------------------------------------------------- */
/* Public API                                                                 */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Initialize I2C1 (PB8/PB9, AF4, open-drain), optional PA7 PWDN, and populate cam_bus_ops_t.
 * @param[out] ctx      Pointer to SCCB port context.
 * @param[in]  cfg      Pointer to port configuration parameters.
 * @param[in]  osal     Pointer to OSAL interface for timeouts and delays.
 * @param[out] out_bus  Destination cam_bus_ops_t operations table.
 * @return CAM_OK on success, or an error status code on invalid arguments or timing configuration.
 */
cam_status_t port_sccb_h750_init(port_sccb_h750_ctx_t *ctx,
                                 const port_sccb_h750_cfg_t *cfg,
                                 const cam_osal_ops_t *osal,
                                 cam_bus_ops_t *out_bus)
{
    if ((ctx == NULL) || (cfg == NULL) || (out_bus == NULL)) {
        return CAM_ERR_INVALID_ARG;
    }

    uint32_t timingr = 0u;
    cam_status_t st = compute_timingr_100k(cfg->i2c_clk_hz, &timingr);
    if (st != CAM_OK) {
        return st;
    }

    ctx->cfg = *cfg;
    if (ctx->cfg.timeout_ms == 0u) {
        ctx->cfg.timeout_ms = SCCB_DEFAULT_TIMEOUT_MS;
    }
    ctx->osal = osal;

    /* Enable GPIOB and I2C1 peripheral clocks. */
    RCC->AHB4ENR  |= RCC_AHB4ENR_GPIOBEN;
    (void)RCC->AHB4ENR;

    RCC->APB1LENR |= RCC_APB1LENR_I2C1EN;
    (void)RCC->APB1LENR;

#if defined(RCC_D2CCIP2R_I2C123SEL_Msk)
    /* 00 = PCLK1 (r_clk). */
    RCC->D2CCIP2R &= ~RCC_D2CCIP2R_I2C123SEL_Msk;
#endif

    config_i2c_pins_af(ctx->cfg.enable_internal_pullup);

    if (ctx->cfg.use_pa7_pwdn) {
        config_pwdn_pin(&ctx->cfg);
    }

    i2c1_hw_reset_and_enable(timingr);
    ctx->initialized = true;

    out_bus->ctx         = ctx;
    out_bus->reg_write8  = sccb_reg_write8;
    out_bus->reg_read8   = sccb_reg_read8;
    out_bus->set_pwdn    = ctx->cfg.use_pa7_pwdn ? sccb_set_pwdn : NULL;
    out_bus->set_reset   = NULL; /* DVP_RST is tied to SYS_RESET on the WeAct board schematic. */
    out_bus->bus_recover = sccb_bus_recover_cb;

    return CAM_OK;
}

/**
 * @brief  Disable I2C1 and return PB8/PB9 to analog mode (no pull).
 * @param[in,out] ctx  Pointer to SCCB port context.
 * @return CAM_OK on success, or CAM_ERR_INVALID_STATE if uninitialized.
 */
cam_status_t port_sccb_h750_deinit(port_sccb_h750_ctx_t *ctx)
{
    if ((ctx == NULL) || !ctx->initialized) {
        return CAM_ERR_INVALID_STATE;
    }

    I2C1->CR1 &= ~I2C_CR1_PE;
    RCC->APB1LENR &= ~RCC_APB1LENR_I2C1EN;

    /* Reconfigure only PB8/PB9 to analog (no pull); keep GPIOB clock enabled for VSYNC. */
    gpio_set_pull(GPIOB, SCCB_SCL_PIN, 0u);
    gpio_set_pull(GPIOB, SCCB_SDA_PIN, 0u);
    gpio_set_mode(GPIOB, SCCB_SCL_PIN, 3u);
    gpio_set_mode(GPIOB, SCCB_SDA_PIN, 3u);

    ctx->initialized = false;
    return CAM_OK;
}

/**
 * @brief  Recover a stalled SCCB/I2C bus using up to 9 SCL pulses, a STOP condition, and I2C1 reset.
 * @param[in,out] ctx  Pointer to SCCB port context.
 * @return CAM_OK if SDA is released high, CAM_ERR_BUS_IO if still low, or an error status code.
 */
cam_status_t port_sccb_h750_recover(port_sccb_h750_ctx_t *ctx)
{
    if ((ctx == NULL) || !ctx->initialized) {
        return CAM_ERR_INVALID_STATE;
    }

    uint32_t timingr = 0u;
    cam_status_t st = compute_timingr_100k(ctx->cfg.i2c_clk_hz, &timingr);
    if (st != CAM_OK) {
        return st;
    }

    I2C1->CR1 &= ~I2C_CR1_PE;

    uint32_t pull = ctx->cfg.enable_internal_pullup ? 1u : 0u;
    GPIOB->OTYPER |= (1u << SCCB_SCL_PIN) | (1u << SCCB_SDA_PIN);
    GPIOB->BSRR    = (1u << SCCB_SCL_PIN) | (1u << SCCB_SDA_PIN);
    gpio_set_pull(GPIOB, SCCB_SCL_PIN, pull);
    gpio_set_pull(GPIOB, SCCB_SDA_PIN, pull);
    gpio_set_mode(GPIOB, SCCB_SCL_PIN, 1u);
    gpio_set_mode(GPIOB, SCCB_SDA_PIN, 1u);
    short_bus_delay();

    /* Generate up to 9 SCL pulses so a stalled slave releases SDA. */
    for (uint32_t i = 0u; i < 9u; i++) {
        GPIOB->BSRR = (1u << (SCCB_SCL_PIN + 16u)); /* SCL LOW */
        short_bus_delay();
        GPIOB->BSRR = (1u << SCCB_SCL_PIN);         /* SCL HIGH */
        short_bus_delay();
        if ((GPIOB->IDR & (1u << SCCB_SDA_PIN)) != 0u) {
            break;
        }
    }

    /* Generate STOP condition: SDA LOW -> SCL HIGH -> SDA HIGH. */
    GPIOB->BSRR = (1u << (SCCB_SDA_PIN + 16u));
    short_bus_delay();
    GPIOB->BSRR = (1u << SCCB_SCL_PIN);
    short_bus_delay();
    GPIOB->BSRR = (1u << SCCB_SDA_PIN);
    short_bus_delay();

    bool sda_high = ((GPIOB->IDR & (1u << SCCB_SDA_PIN)) != 0u);

    config_i2c_pins_af(ctx->cfg.enable_internal_pullup);
    i2c1_hw_reset_and_enable(timingr);

    return sda_high ? CAM_OK : CAM_ERR_BUS_IO;
}