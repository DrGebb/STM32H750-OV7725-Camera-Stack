/**
 * @file    port_stm32h750_dcmi_dma.c
 * @brief   Bare-metal DCMI + DMAMUX1 + DMA1_Stream0 capture port implementation using STM32H750 CMSIS registers.
 */

#include "port_stm32h750_dcmi_dma.h"
#include "stm32h750xx.h"

/** @brief Alternate function number assigned to DCMI signals on STM32H750. */
#define DCMI_AF_NUM                 (13u)
/** @brief DMAMUX1 request line index routed to DCMI. */
#define DMAMUX_REQ_DCMI             (75u)   /* RM0433: DMAMUX1 request 75 = DCMI */

/** @brief Maximum polling iterations when waiting for DMA stream disable. */
#define DMA_STOP_TIMEOUT_LOOPS      (200000u)

/* STM32H750 memory regions accessible to DMA1 (D2 -> D1 AXI SRAM and D2 SRAM1/2/3).
 * DTCM (0x20000000) and ITCM (0x00000000) are not accessible to DMA1. */
#define H750_AXI_SRAM_START         ((uintptr_t)0x24000000u)
#define H750_AXI_SRAM_END           ((uintptr_t)0x24080000u)   /* 512 KB */
#define H750_D2_SRAM_START          ((uintptr_t)0x30000000u)
#define H750_D2_SRAM_END            ((uintptr_t)0x30048000u)   /* 288 KB (SRAM1+2+3) */

/** @brief Combined DCMI interrupt clear mask. */
#define DCMI_ICR_CLEAR_ALL          (DCMI_ICR_FRAME_ISC | DCMI_ICR_OVR_ISC | \
                                     DCMI_ICR_ERR_ISC   | DCMI_ICR_VSYNC_ISC | \
                                     DCMI_ICR_LINE_ISC)

/** @brief Combined DMA1 Stream 0 interrupt flag clear mask. */
#define DMA_LIFCR_CLEAR_S0          (DMA_LIFCR_CFEIF0 | DMA_LIFCR_CDMEIF0 | \
                                     DMA_LIFCR_CTEIF0 | DMA_LIFCR_CHTIF0  | \
                                     DMA_LIFCR_CTCIF0)

/** @brief GPIO port and pin index descriptor for a DCMI signal line. */
typedef struct {
    GPIO_TypeDef *port;
    uint8_t       pin;
} dcmi_pin_desc_t;

/* Pin mapping for WeAct STM32H750VBT6 (AF13). */
static const dcmi_pin_desc_t k_dcmi_pins[] = {
    { GPIOA, 4u },  /* DCMI_HSYNC  */
    { GPIOA, 6u },  /* DCMI_PIXCLK */
    { GPIOB, 7u },  /* DCMI_VSYNC  */
    { GPIOC, 6u },  /* DCMI_D0     */
    { GPIOC, 7u },  /* DCMI_D1     */
    { GPIOE, 0u },  /* DCMI_D2     */
    { GPIOE, 1u },  /* DCMI_D3     */
    { GPIOE, 4u },  /* DCMI_D4     */
    { GPIOD, 3u },  /* DCMI_D5     */
    { GPIOE, 5u },  /* DCMI_D6     */
    { GPIOE, 6u }   /* DCMI_D7     */
};

/* -------------------------------------------------------------------------- */
/* Internal GPIO, memory, and DMA helpers                                     */
/* -------------------------------------------------------------------------- */

/**
 * @brief Write a 2-bit configuration field for a specific GPIO pin.
 * @param[in,out] reg  Target GPIO register (MODER, OSPEEDR, or PUPDR).
 * @param[in]     pin  Pin index (0..15).
 * @param[in]     val  2-bit field value.
 */
static void gpio_set_field2(volatile uint32_t *reg, uint32_t pin, uint32_t val)
{
    uint32_t shift = pin * 2u;
    *reg = (*reg & ~(0x3u << shift)) | ((val & 0x3u) << shift);
}

/**
 * @brief Assign an alternate function number to a GPIO pin.
 * @param[in,out] port  GPIO port peripheral pointer.
 * @param[in]     pin   Pin index (0..15).
 * @param[in]     af    Alternate function selector (0..15).
 */
static void gpio_set_af(GPIO_TypeDef *port, uint32_t pin, uint32_t af)
{
    uint32_t idx   = pin >> 3u;
    uint32_t shift = (pin & 0x7u) * 4u;
    port->AFR[idx] = (port->AFR[idx] & ~(0xFu << shift)) | ((af & 0xFu) << shift);
}

/** @brief Enable GPIO clocks and configure all DCMI interface pins to AF13. */
static void config_dcmi_pins(void)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN |
                    RCC_AHB4ENR_GPIOBEN |
                    RCC_AHB4ENR_GPIOCEN |
                    RCC_AHB4ENR_GPIODEN |
                    RCC_AHB4ENR_GPIOEEN;
    (void)RCC->AHB4ENR;

    for (size_t i = 0u; i < (sizeof(k_dcmi_pins) / sizeof(k_dcmi_pins[0])); i++) {
        GPIO_TypeDef *port = k_dcmi_pins[i].port;
        uint32_t pin       = k_dcmi_pins[i].pin;

        port->OTYPER &= ~(1u << pin);
        gpio_set_field2(&port->OSPEEDR, pin, 2u);
        gpio_set_field2(&port->PUPDR,   pin, 0u); /* No pull */
        gpio_set_af(port, pin, DCMI_AF_NUM);
        gpio_set_field2(&port->MODER,   pin, 2u); /* Alternate Function */
    }
}

/** @brief Reconfigure all DCMI interface pins to high-impedance analog mode (no pull). */
static void release_dcmi_pins(void)
{
    for (size_t i = 0u; i < (sizeof(k_dcmi_pins) / sizeof(k_dcmi_pins[0])); i++) {
        GPIO_TypeDef *port = k_dcmi_pins[i].port;
        uint32_t pin       = k_dcmi_pins[i].pin;

        gpio_set_field2(&port->PUPDR, pin, 0u);
        gpio_set_field2(&port->MODER, pin, 3u); /* Analog */
    }
}

/**
 * @brief  Validate that a frame buffer is aligned, sized within limits, and accessible to DMA1.
 * @param[in] addr  Buffer base address.
 * @param[in] size  Transfer length in bytes.
 * @return true if valid for DMA1 reception, false otherwise.
 */
static bool is_valid_dma_buffer(const void *addr, uint32_t size)
{
    if ((addr == NULL) || (size == 0u) || ((size & 3u) != 0u) || (size > CAM_DMA_MAX_BYTES)) {
        return false;
    }

    uintptr_t start = (uintptr_t)addr;
    if (!cam_is_aligned(start, 4u) || (size > (UINTPTR_MAX - start))) {
        return false;
    }
    uintptr_t end = start + (uintptr_t)size;

    bool in_axi = (start >= H750_AXI_SRAM_START) && (end <= H750_AXI_SRAM_END);
    bool in_d2  = (start >= H750_D2_SRAM_START)  && (end <= H750_D2_SRAM_END);

    return in_axi || in_d2;
}

/**
 * @brief  Disable DMA1 Stream 0, wait for EN bit clearance, and clear pending flags.
 * @return CAM_OK once disabled, or CAM_ERR_TIMEOUT if the stream fails to stop.
 */
static cam_status_t dma1_s0_disable(void)
{
    DMA1_Stream0->CR &= ~DMA_SxCR_EN;
    for (uint32_t i = 0u; i < DMA_STOP_TIMEOUT_LOOPS; i++) {
        if ((DMA1_Stream0->CR & DMA_SxCR_EN) == 0u) {
            DMA1->LIFCR = DMA_LIFCR_CLEAR_S0;
            return CAM_OK;
        }
    }
    return CAM_ERR_TIMEOUT;
}

/**
 * @brief  Construct the base DCMI_CR register value from capture configuration parameters.
 * @param[in] cfg  Capture configuration structure.
 * @return Encoded DCMI_CR value (without ENABLE or CAPTURE bits set).
 */
static uint32_t build_dcmi_cr_base(const cam_capture_cfg_t *cfg)
{
    uint32_t cr = 0u;

    /* EDM[1:0]: 00 = 8b, 01 = 10b, 10 = 12b, 11 = 14b */
    switch (cfg->sync.bus_width_bits) {
    case 10u: cr |= DCMI_CR_EDM_0; break;
    case 12u: cr |= DCMI_CR_EDM_1; break;
    case 14u: cr |= DCMI_CR_EDM_1 | DCMI_CR_EDM_0; break;
    default:  break; /* 8-bit: 00 */
    }

    /* Frame rate divider (effective only when CM = 0): 00 = all, 01 = 1/2, 10 = 1/4. */
    switch (cfg->fps_div) {
    case CAM_FPS_DIV_2: cr |= DCMI_CR_FCRC_0; break;
    case CAM_FPS_DIV_4: cr |= DCMI_CR_FCRC_1; break;
    default:            break; /* CAM_FPS_DIV_1: 00 */
    }

    if (cfg->sync.vsync_pol == CAM_POL_INACTIVE_HIGH) {
        cr |= DCMI_CR_VSPOL;
    }
    if (cfg->sync.hsync_pol == CAM_POL_INACTIVE_HIGH) {
        cr |= DCMI_CR_HSPOL;
    }
    if (cfg->sync.pclk_edge == CAM_PCLK_RISING) {
        cr |= DCMI_CR_PCKPOL;
    }
    if (cfg->jpeg_mode) {
        cr |= DCMI_CR_JPEG;
    }
    if (cfg->crop_enable) {
        cr |= DCMI_CR_CROP;
    }
    /* BSM[1:0] = 01: capture every 2nd byte (Y from YUV422); effective only when EDM = 00. */
    if (cfg->sync.byte_skip_enable && ((cr & (DCMI_CR_EDM_1 | DCMI_CR_EDM_0)) == 0u)) {
        cr |= (1u << DCMI_CR_BSM_Pos);
        if (cfg->sync.byte_skip_start != 0u) {
            cr |= DCMI_CR_OEBS;
        }
    }

    return cr;
}

/**
 * @brief  Construct the base DMA1_Stream0 CR register value for DCMI reception.
 * @param[in] ctx         Pointer to capture port context.
 * @param[in] words       Transfer size in 32-bit words.
 * @param[in] aligned16   True if target buffer address(es) are 16-byte aligned.
 * @param[in] double_buf  True to enable hardware double-buffer circular mode (DBM + CIRC).
 * @return Encoded DMA_SxCR register value (without EN bit set).
 */
static uint32_t build_dma_cr_base(const port_dcmi_h750_ctx_t *ctx,
                                  uint32_t words,
                                  bool aligned16,
                                  bool double_buf)
{
    uint32_t cr = 0u;

    /* Direction: Peripheral to Memory (00), PINC=0, MINC=1, PSIZE=32b, MSIZE=32b. */
    cr |= DMA_SxCR_MINC;
    cr |= DMA_SxCR_PSIZE_1;                 /* 10 = 32-bit word */
    cr |= DMA_SxCR_MSIZE_1;                 /* 10 = 32-bit word */
    cr |= DMA_SxCR_PL_1;                    /* 10 = High priority */
    cr |= DMA_SxCR_TCIE | DMA_SxCR_TEIE | DMA_SxCR_DMEIE;

    if (double_buf) {
        cr |= DMA_SxCR_DBM | DMA_SxCR_CIRC;
    }

    /* When full FIFO (4 words) is enabled and transfer size/address are 16-byte aligned,
     * enable INCR4 memory bursts (PBURST remains Single for DCMI). */
    if (ctx->cfg.enable_dma_fifo && ((words & 3u) == 0u) && aligned16) {
        cr |= DMA_SxCR_MBURST_0;            /* 01 = INCR4 */
    }

    return cr;
}

/** @brief Pulse the DCMI peripheral reset bit in RCC_AHB2RSTR. */
static void dcmi_reset_hw(void)
{
    RCC->AHB2RSTR |= RCC_AHB2RSTR_DCMIRST;
    (void)RCC->AHB2RSTR;
    RCC->AHB2RSTR &= ~RCC_AHB2RSTR_DCMIRST;
    (void)RCC->AHB2RSTR;
}

/**
 * @brief Program DCMI hardware crop start and size registers.
 * @param[in] cfg  Capture configuration structure containing crop window parameters.
 */
static void dcmi_apply_crop(const cam_capture_cfg_t *cfg)
{
    if (cfg->crop_enable) {
        DCMI->CWSTRTR = ((uint32_t)cfg->crop_vst << DCMI_CWSTRT_VST_Pos) |
                        ((uint32_t)cfg->crop_hoffcnt << DCMI_CWSTRT_HOFFCNT_Pos);
        /* Per RM0433 section 31.5.10: 0x0000 encodes 1 line / 1 PIXCLK cycle. */
        uint32_t vline  = (cfg->crop_vline > 0u)  ? ((uint32_t)cfg->crop_vline  - 1u) : 0u;
        uint32_t capcnt = (cfg->crop_capcnt > 0u) ? ((uint32_t)cfg->crop_capcnt - 1u) : 0u;
        DCMI->CWSIZER = (vline << DCMI_CWSIZE_VLINE_Pos) |
                        (capcnt << DCMI_CWSIZE_CAPCNT_Pos);
    } else {
        DCMI->CWSTRTR = 0u;
        DCMI->CWSIZER = 0u;
    }
}

/* -------------------------------------------------------------------------- */
/* cam_capture_ops_t operations                                               */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Initialize clocks, GPIO, DCMI, DMAMUX1, DMA1_Stream0, and NVIC interrupts.
 * @param[in,out] vctx    Pointer to port_dcmi_h750_ctx_t context.
 * @param[in]     isr_cb  Interrupt callback registered by the service layer.
 * @param[in]     cb_ctx  Opaque context forwarded to isr_cb.
 * @return CAM_OK on success, or CAM_ERR_INVALID_ARG on NULL pointers.
 */
static cam_status_t dcmi_op_init(void *vctx, cam_capture_event_cb_t isr_cb, void *cb_ctx)
{
    port_dcmi_h750_ctx_t *ctx = (port_dcmi_h750_ctx_t *)vctx;
    if ((ctx == NULL) || (isr_cb == NULL)) {
        return CAM_ERR_INVALID_ARG;
    }

    ctx->isr_cb          = isr_cb;
    ctx->cb_ctx          = cb_ctx;
    ctx->double_buf_mode = false;
    ctx->configured      = false;
    ctx->running         = false;

    RCC->AHB2ENR |= RCC_AHB2ENR_DCMIEN;
    (void)RCC->AHB2ENR;

    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    (void)RCC->AHB1ENR;

    config_dcmi_pins();
    dcmi_reset_hw();

    (void)dma1_s0_disable();
    DMAMUX1_Channel0->CCR = DMAMUX_REQ_DCMI;

    /* Enable DCMI and DMA1_Stream0 interrupts with configured RTX5-safe priorities. */
    NVIC_ClearPendingIRQ(DCMI_IRQn);
    NVIC_SetPriority(DCMI_IRQn, ctx->cfg.dcmi_irq_prio & 0xFu);
    NVIC_EnableIRQ(DCMI_IRQn);

    NVIC_ClearPendingIRQ(DMA1_Stream0_IRQn);
    NVIC_SetPriority(DMA1_Stream0_IRQn, ctx->cfg.dma_irq_prio & 0xFu);
    NVIC_EnableIRQ(DMA1_Stream0_IRQn);

    ctx->initialized = true;
    return CAM_OK;
}

/**
 * @brief  Stop DCMI capture, mask interrupts, and disable DMA1 Stream 0.
 * @param[in,out] vctx  Pointer to port_dcmi_h750_ctx_t context.
 * @return CAM_OK on success, or an error status code on invalid state or DMA stop timeout.
 */
static cam_status_t dcmi_op_stop(void *vctx)
{
    port_dcmi_h750_ctx_t *ctx = (port_dcmi_h750_ctx_t *)vctx;
    if ((ctx == NULL) || !ctx->initialized) {
        return CAM_ERR_INVALID_STATE;
    }

    DCMI->IER  = 0u;
    DCMI->CR  &= ~(DCMI_CR_CAPTURE | DCMI_CR_ENABLE);
    DCMI->ICR  = DCMI_ICR_CLEAR_ALL;

    cam_status_t st = dma1_s0_disable();
    ctx->running         = false;
    ctx->double_buf_mode = false;
    return st;
}

/**
 * @brief  Stop capture, disable NVIC IRQs, gate DCMI clock, and release GPIO pins.
 * @param[in,out] vctx  Pointer to port_dcmi_h750_ctx_t context.
 * @return CAM_OK on success, or CAM_ERR_INVALID_STATE if uninitialized.
 */
static cam_status_t dcmi_op_deinit(void *vctx)
{
    port_dcmi_h750_ctx_t *ctx = (port_dcmi_h750_ctx_t *)vctx;
    if ((ctx == NULL) || !ctx->initialized) {
        return CAM_ERR_INVALID_STATE;
    }

    (void)dcmi_op_stop(ctx);

    NVIC_DisableIRQ(DCMI_IRQn);
    NVIC_DisableIRQ(DMA1_Stream0_IRQn);

    DMAMUX1_Channel0->CCR = 0u;
    RCC->AHB2ENR &= ~RCC_AHB2ENR_DCMIEN;
    release_dcmi_pins();

    ctx->initialized = false;
    ctx->configured  = false;
    return CAM_OK;
}

/**
 * @brief  Apply DCMI control and crop parameters while capture is stopped.
 * @param[in,out] vctx  Pointer to port_dcmi_h750_ctx_t context.
 * @param[in]     cfg   Capture pipeline configuration descriptor.
 * @return CAM_OK on success, or an error status code on invalid arguments or state.
 */
static cam_status_t dcmi_op_configure(void *vctx, const cam_capture_cfg_t *cfg)
{
    port_dcmi_h750_ctx_t *ctx = (port_dcmi_h750_ctx_t *)vctx;
    if ((ctx == NULL) || !ctx->initialized || (cfg == NULL)) {
        return CAM_ERR_INVALID_ARG;
    }
    if (ctx->running) {
        return CAM_ERR_INVALID_STATE;
    }
    if ((cfg->frame_bytes == 0u) ||
        ((cfg->frame_bytes & 3u) != 0u) ||
        (cfg->frame_bytes > CAM_DMA_MAX_BYTES)) {
        return CAM_ERR_INVALID_ARG;
    }

    DCMI->CR   = build_dcmi_cr_base(cfg);
    dcmi_apply_crop(cfg);
    DCMI->IER  = 0u;
    DCMI->ICR  = DCMI_ICR_CLEAR_ALL;

    ctx->active_cap_cfg = *cfg;
    ctx->configured     = true;
    return CAM_OK;
}

/**
 * @brief  Arm single-buffer DMA1 transfer and start a single-frame (CM = 1) DCMI capture.
 * @param[in,out] vctx   Pointer to port_dcmi_h750_ctx_t context.
 * @param[in]     buf    Destination buffer pointer in DMA1-accessible memory.
 * @param[in]     bytes  Transfer length in bytes (multiple of 4).
 * @return CAM_OK on success, or an error status code on invalid arguments, state, or DMA stop timeout.
 */
static cam_status_t dcmi_op_start_single(void *vctx, uint8_t *buf, uint32_t bytes)
{
    port_dcmi_h750_ctx_t *ctx = (port_dcmi_h750_ctx_t *)vctx;
    if ((ctx == NULL) || !ctx->initialized || !ctx->configured) {
        return CAM_ERR_INVALID_STATE;
    }
    if (!is_valid_dma_buffer(buf, bytes)) {
        return CAM_ERR_INVALID_ARG;
    }

    DCMI->CR &= ~(DCMI_CR_CAPTURE | DCMI_CR_ENABLE);
    DCMI->ICR = DCMI_ICR_CLEAR_ALL;

    cam_status_t st = dma1_s0_disable();
    if (st != CAM_OK) {
        return st;
    }

    uint32_t words     = bytes >> 2u;
    bool     aligned16 = cam_is_aligned((uintptr_t)buf, 16u);

    DMA1_Stream0->PAR  = (uint32_t)(uintptr_t)&DCMI->DR;
    DMA1_Stream0->M0AR = (uint32_t)(uintptr_t)buf;
    DMA1_Stream0->M1AR = 0u;
    DMA1_Stream0->NDTR = words;
    DMA1_Stream0->FCR  = ctx->cfg.enable_dma_fifo
                             ? (DMA_SxFCR_DMDIS | DMA_SxFCR_FTH_1 | DMA_SxFCR_FTH_0)
                             : 0u;
    DMA1_Stream0->CR   = build_dma_cr_base(ctx, words, aligned16, false);

    ctx->active_bytes    = bytes;
    ctx->double_buf_mode = false;
    ctx->running         = true;

    /* Enable DMA before DCMI.
     * start_single always sets CM = 1 (snapshot per arm) to prevent overwriting
     * the buffer before switching to the next free slot. */
    DMA1_Stream0->CR |= DMA_SxCR_EN;

    uint32_t cr = build_dcmi_cr_base(&ctx->active_cap_cfg) | DCMI_CR_CM;
    DCMI->CR  = cr;
    dcmi_apply_crop(&ctx->active_cap_cfg);
    DCMI->ICR = DCMI_ICR_CLEAR_ALL;
    DCMI->IER = DCMI_IER_OVR_IE | DCMI_IER_ERR_IE;
    DCMI->CR  = cr | DCMI_CR_ENABLE;
    DCMI->CR  = cr | DCMI_CR_ENABLE | DCMI_CR_CAPTURE;

    return CAM_OK;
}

/**
 * @brief  Arm hardware double-buffer (DBM) DMA1 transfer and start continuous (CM = 0) DCMI capture.
 * @param[in,out] vctx   Pointer to port_dcmi_h750_ctx_t context.
 * @param[in]     buf0   Buffer pointer for DMA slot 0.
 * @param[in]     buf1   Buffer pointer for DMA slot 1.
 * @param[in]     bytes  Frame transfer length in bytes (multiple of 4).
 * @return CAM_OK on success, or an error status code on invalid arguments, state, or DMA stop timeout.
 */
static cam_status_t dcmi_op_start_double(void *vctx,
                                         uint8_t *buf0,
                                         uint8_t *buf1,
                                         uint32_t bytes)
{
    port_dcmi_h750_ctx_t *ctx = (port_dcmi_h750_ctx_t *)vctx;
    if ((ctx == NULL) || !ctx->initialized || !ctx->configured) {
        return CAM_ERR_INVALID_STATE;
    }
    if (!is_valid_dma_buffer(buf0, bytes) || !is_valid_dma_buffer(buf1, bytes)) {
        return CAM_ERR_INVALID_ARG;
    }

    DCMI->CR &= ~(DCMI_CR_CAPTURE | DCMI_CR_ENABLE);
    DCMI->ICR = DCMI_ICR_CLEAR_ALL;

    cam_status_t st = dma1_s0_disable();
    if (st != CAM_OK) {
        return st;
    }

    uint32_t words     = bytes >> 2u;
    bool     aligned16 = cam_is_aligned((uintptr_t)buf0, 16u) &&
                         cam_is_aligned((uintptr_t)buf1, 16u);

    DMA1_Stream0->PAR  = (uint32_t)(uintptr_t)&DCMI->DR;
    DMA1_Stream0->M0AR = (uint32_t)(uintptr_t)buf0;
    DMA1_Stream0->M1AR = (uint32_t)(uintptr_t)buf1;
    DMA1_Stream0->NDTR = words;
    DMA1_Stream0->FCR  = ctx->cfg.enable_dma_fifo
                             ? (DMA_SxFCR_DMDIS | DMA_SxFCR_FTH_1 | DMA_SxFCR_FTH_0)
                             : 0u;
    DMA1_Stream0->CR   = build_dma_cr_base(ctx, words, aligned16, true);

    ctx->active_bytes    = bytes;
    ctx->double_buf_mode = true;
    ctx->running         = true;

    DMA1_Stream0->CR |= DMA_SxCR_EN;

    /* CM = 0: continuous capture; M0AR/M1AR switching is handled by DMA DBM. */
    uint32_t cr = build_dcmi_cr_base(&ctx->active_cap_cfg);
    DCMI->CR  = cr;
    dcmi_apply_crop(&ctx->active_cap_cfg);
    DCMI->ICR = DCMI_ICR_CLEAR_ALL;
    DCMI->IER = DCMI_IER_OVR_IE | DCMI_IER_ERR_IE;
    DCMI->CR  = cr | DCMI_CR_ENABLE;
    DCMI->CR  = cr | DCMI_CR_ENABLE | DCMI_CR_CAPTURE;

    return CAM_OK;
}

/**
 * @brief  Update the memory base address of the inactive DMA double-buffer slot.
 * @param[in,out] vctx  Pointer to port_dcmi_h750_ctx_t context.
 * @param[in]     slot  Target DMA memory slot index (0 or 1).
 * @param[in]     buf   Replacement buffer pointer in DMA1-accessible memory.
 * @return CAM_OK on success, or an error status code if slot is active or arguments are invalid.
 */
static cam_status_t dcmi_op_set_next_buf(void *vctx, uint8_t slot, uint8_t *buf)
{
    port_dcmi_h750_ctx_t *ctx = (port_dcmi_h750_ctx_t *)vctx;
    if ((ctx == NULL) || !ctx->running || !ctx->double_buf_mode) {
        return CAM_ERR_INVALID_STATE;
    }
    if ((slot > 1u) || !is_valid_dma_buffer(buf, ctx->active_bytes)) {
        return CAM_ERR_INVALID_ARG;
    }

    uint32_t cur_ct = ((DMA1_Stream0->CR & DMA_SxCR_CT) != 0u) ? 1u : 0u;
    if ((uint32_t)slot == cur_ct) {
        /* Updating the memory address of the slot currently targeted by DMA is prohibited. */
        return CAM_ERR_INVALID_STATE;
    }

    if (slot == 0u) {
        DMA1_Stream0->M0AR = (uint32_t)(uintptr_t)buf;
    } else {
        DMA1_Stream0->M1AR = (uint32_t)(uintptr_t)buf;
    }

    return CAM_OK;
}

/**
 * @brief Invalidate Cortex-M7 L1 D-cache lines covering a received frame buffer.
 * @param[in] vctx  Pointer to port_dcmi_h750_ctx_t context.
 * @param[in] addr  Base address of the memory range to invalidate.
 * @param[in] size  Size of the memory range in bytes.
 */
static void dcmi_op_invalidate_dcache(void *vctx, void *addr, uint32_t size)
{
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    port_dcmi_h750_ctx_t *ctx = (port_dcmi_h750_ctx_t *)vctx;
    if ((ctx == NULL) || !ctx->cfg.manage_dcache || (addr == NULL) || (size == 0u)) {
        return;
    }
    if ((SCB->CCR & SCB_CCR_DC_Msk) == 0u) {
        return;
    }

    uintptr_t mask  = (uintptr_t)CAM_CACHE_LINE_BYTES - 1u;
    uintptr_t start = (uintptr_t)addr & ~mask;
    uintptr_t end   = ((uintptr_t)addr + (uintptr_t)size + mask) & ~mask;

    SCB_InvalidateDCache_by_Addr((void *)start, (int32_t)(end - start));
#else
    (void)vctx;
    (void)addr;
    (void)size;
#endif
}

/* -------------------------------------------------------------------------- */
/* cam_capture_ops_t binding and IRQ handlers                                 */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Initialize the capture port context and populate its cam_capture_ops_t vtable.
 * @param[out] ctx      Pointer to port_dcmi_h750_ctx_t context.
 * @param[in]  cfg      Pointer to port configuration parameters.
 * @param[out] out_ops  Destination capture operations table.
 * @return CAM_OK on success, or CAM_ERR_INVALID_ARG on NULL pointers.
 */
cam_status_t port_dcmi_h750_bind(port_dcmi_h750_ctx_t *ctx,
                                 const port_dcmi_h750_cfg_t *cfg,
                                 cam_capture_ops_t *out_ops)
{
    if ((ctx == NULL) || (cfg == NULL) || (out_ops == NULL)) {
        return CAM_ERR_INVALID_ARG;
    }

    ctx->cfg             = *cfg;
    ctx->isr_cb          = NULL;
    ctx->cb_ctx          = NULL;
    ctx->active_bytes    = 0u;
    ctx->double_buf_mode = false;
    ctx->initialized     = false;
    ctx->configured      = false;
    ctx->running         = false;

    out_ops->ctx               = ctx;
    out_ops->init              = dcmi_op_init;
    out_ops->deinit            = dcmi_op_deinit;
    out_ops->configure         = dcmi_op_configure;
    out_ops->start_single      = dcmi_op_start_single;
    out_ops->start_double      = dcmi_op_start_double;
    out_ops->set_next_buf      = dcmi_op_set_next_buf;
    out_ops->stop              = dcmi_op_stop;
    out_ops->invalidate_dcache = cfg->manage_dcache ? dcmi_op_invalidate_dcache : NULL;

    return CAM_OK;
}

/**
 * @brief Service DCMI overrun and synchronization error interrupts and dispatch to the callback.
 * @param[in,out] ctx  Pointer to port_dcmi_h750_ctx_t context.
 */
void port_dcmi_h750_dcmi_irq_handler(port_dcmi_h750_ctx_t *ctx)
{
    uint32_t mis = DCMI->MISR;
    DCMI->ICR = mis;

    if ((ctx == NULL) || (ctx->isr_cb == NULL)) {
        return;
    }

    uint32_t evt = 0u;
    if ((mis & DCMI_MIS_OVR_MIS) != 0u) {
        evt |= CAM_EVT_OVERRUN;
    }
    if ((mis & DCMI_MIS_ERR_MIS) != 0u) {
        evt |= CAM_EVT_SYNC_ERR;
    }

    if (evt != 0u) {
        ctx->isr_cb(ctx->cb_ctx, evt, CAM_BUF_SLOT_UNKNOWN, 0u);
    }
}

/**
 * @brief Service DMA1 Stream 0 transfer-complete and error interrupts and dispatch to the callback.
 * @param[in,out] ctx  Pointer to port_dcmi_h750_ctx_t context.
 */
void port_dcmi_h750_dma_irq_handler(port_dcmi_h750_ctx_t *ctx)
{
    uint32_t lisr = DMA1->LISR;

    if ((lisr & (DMA_LISR_TEIF0 | DMA_LISR_DMEIF0)) != 0u) {
        DMA1->LIFCR = DMA_LIFCR_CTEIF0 | DMA_LIFCR_CDMEIF0 | DMA_LIFCR_CFEIF0;
        DCMI->CR &= ~DCMI_CR_CAPTURE;
        if (ctx != NULL) {
            ctx->running = false;
            if (ctx->isr_cb != NULL) {
                ctx->isr_cb(ctx->cb_ctx, CAM_EVT_DMA_ERR, CAM_BUF_SLOT_UNKNOWN, 0u);
            }
        }
        return;
    }

    if ((lisr & DMA_LISR_TCIF0) != 0u) {
        DMA1->LIFCR = DMA_LIFCR_CTCIF0 | DMA_LIFCR_CHTIF0 | DMA_LIFCR_CFEIF0;

        if ((ctx == NULL) || (ctx->isr_cb == NULL)) {
            return;
        }

        if (ctx->double_buf_mode) {
            /* In DBM mode, the CT bit indicates the slot into which DMA has started writing the next frame. */
            uint32_t cur_ct        = ((DMA1_Stream0->CR & DMA_SxCR_CT) != 0u) ? 1u : 0u;
            uint32_t finished_slot = (cur_ct == 0u) ? 1u : 0u;
            ctx->isr_cb(ctx->cb_ctx, CAM_EVT_FRAME_DONE, finished_slot, ctx->active_bytes);
        } else {
            DCMI->CR  &= ~DCMI_CR_CAPTURE;
            DCMI->ICR  = DCMI_ICR_CLEAR_ALL;
            ctx->running = false;
            ctx->isr_cb(ctx->cb_ctx, CAM_EVT_FRAME_DONE, 0u, ctx->active_bytes);
        }
    }
}