/**
 * @file    st7735_port_h7.c
 * @brief   STM32H750 LL + RTX5 port implementation for WeAct 0.96" ST7735.
 * @details Implements SPI4 simplex-TX EOT-synchronized transfers, GPIOE control
 *          for CS/DC/backlight, CMSIS-RTOS2-aware delays, and LL peripheral
 *          initialization for the @ref st7735_io_t transport interface.
 */

#include "st7735_port_h7.h"

#include "cmsis_os2.h"
#include "stm32h7xx_ll_bus.h"
#include "stm32h7xx_ll_gpio.h"
#include "stm32h7xx_ll_rcc.h"
#include "stm32h7xx_ll_spi.h"
#include "stm32h7xx_ll_utils.h"

/* -------------------------------------------------------------------------- */
/* Hardware Mapping (WeAct MiniSTM32H750, SPI4 on GPIOE)                      */
/* -------------------------------------------------------------------------- */
#define LCD_SPI                 SPI4             /**< SPI peripheral instance connected to the display. */
#define LCD_GPIO_PORT           GPIOE            /**< GPIO port hosting all display control and SPI4 pins. */

#define LCD_PIN_BL              LL_GPIO_PIN_10   /**< Active-LOW backlight control pin (PE10). */
#define LCD_PIN_CS              LL_GPIO_PIN_11   /**< Software NSS chip-select pin, Active-LOW (PE11). */
#define LCD_PIN_SCK             LL_GPIO_PIN_12   /**< SPI4 clock pin, AF5 (PE12). */
#define LCD_PIN_DC              LL_GPIO_PIN_13   /**< Data/Command select GPIO (PE13; NOTE: AF5 is MISO!). */
#define LCD_PIN_MOSI            LL_GPIO_PIN_14   /**< SPI4 MOSI data output pin, AF5 (PE14). */

#define LCD_TX_MAX_CHUNK        65535U           /**< Maximum 16-bit SPI4 TSIZE byte count per transaction. */
#define LCD_FILL_MAX_PIXELS     32767U           /**< Max RGB565 pixels per fill chunk (65534 bytes, even TSIZE). */
#define LCD_DEFAULT_TIMEOUT     500000UL         /**< Default polling loop guard for TXP/EOT waits @ 150 MHz. */

#ifndef LCD_SPI_PRESCALER
#define LCD_SPI_PRESCALER       LL_SPI_BAUDRATEPRESCALER_DIV2    /**< Default SPI4 prescaler (12.5 MHz @ HSE 25 MHz). */
#endif

/* -------------------------------------------------------------------------- */
/* Inline Pin Helpers                                                         */
/* -------------------------------------------------------------------------- */

/** @brief Assert the active-LOW chip-select pin (CS = 0). */
static inline void cs_low(void)
{
    LL_GPIO_ResetOutputPin(LCD_GPIO_PORT, LCD_PIN_CS);
}

/** @brief Deassert the active-LOW chip-select pin (CS = 1). */
static inline void cs_high(void)
{
    LL_GPIO_SetOutputPin(LCD_GPIO_PORT, LCD_PIN_CS);
}

/** @brief Drive DC LOW to select command mode. */
static inline void dc_cmd(void)
{
    LL_GPIO_ResetOutputPin(LCD_GPIO_PORT, LCD_PIN_DC);
}

/** @brief Drive DC HIGH to select data mode. */
static inline void dc_data(void)
{
    LL_GPIO_SetOutputPin(LCD_GPIO_PORT, LCD_PIN_DC);
}

/**
 * @brief  Clear all relevant SPI4 transfer, error, and suspend status flags.
 */
static inline void spi_clear_all_flags(void)
{
    LL_SPI_ClearFlag_EOT(LCD_SPI);
    LL_SPI_ClearFlag_TXTF(LCD_SPI);
    LL_SPI_ClearFlag_UDR(LCD_SPI);
    LL_SPI_ClearFlag_OVR(LCD_SPI);
    LL_SPI_ClearFlag_MODF(LCD_SPI);
    LL_SPI_ClearFlag_FRE(LCD_SPI);
    LL_SPI_ClearFlag_TSER(LCD_SPI);
    LL_SPI_ClearFlag_SUSP(LCD_SPI);
}

/**
 * @brief  Poll the SPI4 TXP (TX FIFO packet space available) flag with timeout.
 * @param[in]  timeout  Maximum polling loop iterations.
 * @return 0 when TXP becomes active, or -1 on timeout.
 */
static inline int spi_wait_txp(uint32_t timeout)
{
    while (LL_SPI_IsActiveFlag_TXP(LCD_SPI) == 0UL)
    {
        if (timeout-- == 0UL)
        {
            return -1;
        }
    }
    return 0;
}

/**
 * @brief  Poll the SPI4 EOT (End Of Transfer) flag with timeout.
 * @param[in]  timeout  Maximum polling loop iterations.
 * @return 0 when EOT becomes active, or -1 on timeout.
 */
static inline int spi_wait_eot(uint32_t timeout)
{
    while (LL_SPI_IsActiveFlag_EOT(LCD_SPI) == 0UL)
    {
        if (timeout-- == 0UL)
        {
            return -1;
        }
    }
    return 0;
}

/* -------------------------------------------------------------------------- */
/* SPI4 Transaction Helpers (TSIZE > 0, EOT-synchronized, AFCNTR = 1)         */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Disable SPI4 and clear all status flags after an aborted transfer.
 */
static void spi_abort_and_disable(void)
{
    LL_SPI_Disable(LCD_SPI);
    spi_clear_all_flags();
}

/**
 * @brief  Start a sized SPI4 master transmit transaction.
 * @details Clears flags, programs `TSIZE`, enables SPI4, and sets `CSTART`.
 * @param[in]  byte_count  Total number of bytes to transmit (`TSIZE > 0`).
 */
static void spi_begin_tx(uint32_t byte_count)
{
    spi_clear_all_flags();
    LL_SPI_SetTransferSize(LCD_SPI, byte_count);
    LL_SPI_Enable(LCD_SPI);
    LL_SPI_StartMasterTransfer(LCD_SPI);
}

/**
 * @brief  Wait for end-of-transfer (EOT), clear completion flags, and disable SPI4.
 * @details Aborts and disables SPI4 on timeout. Follows RM0433 shutdown order.
 * @param[in]  timeout  Maximum polling loop iterations for EOT wait.
 * @return 0 on clean completion, or -1 on timeout.
 */
static int spi_finish_tx(uint32_t timeout)
{
    if (spi_wait_eot(timeout) != 0)
    {
        spi_abort_and_disable();
        return -1;
    }

    /* Per RM0433: clear EOT/TXTF and disable SPI after EOT is observed */
    LL_SPI_ClearFlag_EOT(LCD_SPI);
    LL_SPI_ClearFlag_TXTF(LCD_SPI);
    LL_SPI_Disable(LCD_SPI);
    return 0;
}

/**
 * @brief  Transmit a single byte chunk (`<= LCD_TX_MAX_CHUNK`) over SPI4.
 * @param[in]  data     Pointer to bytes to send.
 * @param[in]  len      Number of bytes in the chunk.
 * @param[in]  timeout  Polling timeout guard passed to TXP/EOT waits.
 * @return 0 on success, or -1 on timeout.
 */
static int spi_tx_bytes_chunk(const uint8_t *data,
                              uint32_t len,
                              uint32_t timeout)
{
    spi_begin_tx(len);

    for (uint32_t i = 0U; i < len; ++i)
    {
        if (spi_wait_txp(timeout) != 0)
        {
            spi_abort_and_disable();
            return -1;
        }
        LL_SPI_TransmitData8(LCD_SPI, data[i]);
    }

    return spi_finish_tx(timeout);
}

/* -------------------------------------------------------------------------- */
/* st7735_io_t Callbacks                                                      */
/* -------------------------------------------------------------------------- */

/**
 * @brief  @ref st7735_io_t::write_cmd callback: transmit one command byte (DC=0).
 * @param[in]  ctx  Pointer to initialized @ref st7735_port_h7_t context.
 * @param[in]  cmd  Command opcode byte.
 * @return 0 on success, or -1 if uninitialized or transfer timed out.
 */
static int port_write_cmd(void *ctx, uint8_t cmd)
{
    const st7735_port_h7_t *port = (const st7735_port_h7_t *)ctx;
    int ret;

    if ((port == NULL) || !port->is_initialized)
    {
        return -1;
    }

    dc_cmd();
    cs_low();
    ret = spi_tx_bytes_chunk(&cmd, 1U, port->tx_timeout_loops);
    cs_high();
    dc_data();

    return ret;
}

/**
 * @brief  @ref st7735_io_t::write_data callback: transmit a byte buffer (DC=1).
 * @details Splits transfers larger than @ref LCD_TX_MAX_CHUNK into multiple
 *          sized SPI4 transactions while holding CS asserted.
 * @param[in]  ctx   Pointer to initialized @ref st7735_port_h7_t context.
 * @param[in]  data  Pointer to data bytes to send (may be NULL if @p len is 0).
 * @param[in]  len   Number of bytes to send.
 * @return 0 on success, or -1 on invalid arguments, uninitialized port, or timeout.
 */
static int port_write_data(void *ctx, const uint8_t *data, size_t len)
{
    const st7735_port_h7_t *port = (const st7735_port_h7_t *)ctx;

    if ((port == NULL) || !port->is_initialized)
    {
        return -1;
    }
    if (len == 0U)
    {
        return 0;
    }
    if (data == NULL)
    {
        return -1;
    }

    dc_data();
    cs_low();

    size_t remaining = len;
    size_t offset    = 0U;
    while (remaining > 0U)
    {
        const uint32_t chunk = (remaining > LCD_TX_MAX_CHUNK)
                               ? LCD_TX_MAX_CHUNK
                               : (uint32_t)remaining;
        if (spi_tx_bytes_chunk(&data[offset], chunk,
                               port->tx_timeout_loops) != 0)
        {
            cs_high();
            return -1;
        }
        offset    += chunk;
        remaining -= chunk;
    }

    cs_high();
    return 0;
}

/**
 * @brief  @ref st7735_io_t::fill_color callback: stream solid RGB565 pixels (DC=1).
 * @details Sends big-endian RGB565 byte pairs directly to SPI4 in chunks up to
 *          @ref LCD_FILL_MAX_PIXELS pixels without allocating a frame buffer.
 * @param[in]  ctx           Pointer to initialized @ref st7735_port_h7_t context.
 * @param[in]  color_rgb565  Solid fill color in host-endian RGB565 format.
 * @param[in]  pixel_count   Number of pixels to transmit.
 * @return 0 on success, or -1 if uninitialized or transfer timed out.
 */
static int port_fill_color(void *ctx, uint16_t color_rgb565, size_t pixel_count)
{
    const st7735_port_h7_t *port = (const st7735_port_h7_t *)ctx;

    if ((port == NULL) || !port->is_initialized)
    {
        return -1;
    }
    if (pixel_count == 0U)
    {
        return 0;
    }

    const uint8_t hi = (uint8_t)(color_rgb565 >> 8U);
    const uint8_t lo = (uint8_t)(color_rgb565 & 0xFFU);

    dc_data();
    cs_low();

    size_t remaining = pixel_count;
    while (remaining > 0U)
    {
        const uint32_t chunk_px = (remaining > LCD_FILL_MAX_PIXELS)
                                  ? LCD_FILL_MAX_PIXELS
                                  : (uint32_t)remaining;
        spi_begin_tx(chunk_px * 2U);

        for (uint32_t i = 0U; i < chunk_px; ++i)
        {
            if (spi_wait_txp(port->tx_timeout_loops) != 0)
            {
                spi_abort_and_disable();
                cs_high();
                return -1;
            }
            LL_SPI_TransmitData8(LCD_SPI, hi);

            if (spi_wait_txp(port->tx_timeout_loops) != 0)
            {
                spi_abort_and_disable();
                cs_high();
                return -1;
            }
            LL_SPI_TransmitData8(LCD_SPI, lo);
        }

        if (spi_finish_tx(port->tx_timeout_loops) != 0)
        {
            cs_high();
            return -1;
        }
        remaining -= chunk_px;
    }

    cs_high();
    return 0;
}

/**
 * @brief  @ref st7735_io_t::set_backlight callback: binary backlight control.
 * @note   Turns backlight ON for any non-zero @p percent until PWM dimming
 *         (TIM1_CH2N) is implemented.
 * @param[in]  ctx      Pointer to initialized @ref st7735_port_h7_t context.
 * @param[in]  percent  Requested brightness percentage (0 = OFF, >0 = ON).
 * @return 0 on success, or -1 if @p ctx is NULL or uninitialized.
 */
static int port_set_backlight_cb(void *ctx, uint8_t percent)
{
    const st7735_port_h7_t *port = (const st7735_port_h7_t *)ctx;

    if ((port == NULL) || !port->is_initialized)
    {
        return -1;
    }

    /* Simple on/off until TIM1_CH2N PWM dimming is added */
    st7735_port_h7_set_backlight(port, (percent > 0U));
    return 0;
}

/**
 * @brief  @ref st7735_io_t::delay_ms callback: RTOS-aware millisecond delay.
 * @details Uses `osDelay(ms + 1U)` when CMSIS-RTOS2 kernel is running to
 *          guarantee at least @p ms full milliseconds at a 1 kHz tick; falls
 *          back to `LL_mDelay(ms)` before the kernel starts.
 * @param[in]  ctx  Unused context pointer.
 * @param[in]  ms   Delay duration in milliseconds (0 returns immediately).
 */
static void port_delay_ms(void *ctx, uint32_t ms)
{
    (void)ctx;
    if (ms == 0U)
    {
        return;
    }

    if (osKernelGetState() == osKernelRunning)
    {
        /* +1 tick guarantees >= ms full milliseconds at 1 kHz OS tick */
        (void)osDelay(ms + 1U);
    }
    else
    {
        LL_mDelay(ms);
    }
}

/* -------------------------------------------------------------------------- */
/* Low-level Init Helpers                                                     */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Enable GPIOE clock and configure display control and SPI4 pins.
 * @details Pre-loads idle output levels (BL OFF, CS HIGH, DC HIGH) before
 *          switching pins to output mode to prevent startup glitches.
 */
static void gpio_init_lcd(void)
{
    LL_GPIO_InitTypeDef gpio = { 0 };

    LL_AHB4_GRP1_EnableClock(LL_AHB4_GRP1_PERIPH_GPIOE);

    /* Pre-set idle levels BEFORE switching pins to output mode (no glitches) */
    LL_GPIO_SetOutputPin(LCD_GPIO_PORT, LCD_PIN_BL);   /* Backlight OFF (High) */
    LL_GPIO_SetOutputPin(LCD_GPIO_PORT, LCD_PIN_CS);   /* CS deselected (High) */
    LL_GPIO_SetOutputPin(LCD_GPIO_PORT, LCD_PIN_DC);   /* DC idle (High)       */

    /* PE10: Backlight (GPIO Output, Push-Pull, Low speed) */
    LL_GPIO_StructInit(&gpio);
    gpio.Pin        = LCD_PIN_BL;
    gpio.Mode       = LL_GPIO_MODE_OUTPUT;
    gpio.Speed      = LL_GPIO_SPEED_FREQ_LOW;
    gpio.OutputType = LL_GPIO_OUTPUT_PUSHPULL;
    gpio.Pull       = LL_GPIO_PULL_NO;
    (void)LL_GPIO_Init(LCD_GPIO_PORT, &gpio);

    /* PE11 (CS), PE13 (DC): GPIO Output, Push-Pull, High speed */
    gpio.Pin   = LCD_PIN_CS | LCD_PIN_DC;
    gpio.Speed = LL_GPIO_SPEED_FREQ_HIGH;
    (void)LL_GPIO_Init(LCD_GPIO_PORT, &gpio);

    /* PE12: SPI4_SCK (AF5), pull-down matches CPOL=0 idle level */
    gpio.Pin       = LCD_PIN_SCK;
    gpio.Mode      = LL_GPIO_MODE_ALTERNATE;
    gpio.Speed     = LL_GPIO_SPEED_FREQ_HIGH;
    gpio.OutputType = LL_GPIO_OUTPUT_PUSHPULL;
    gpio.Pull      = LL_GPIO_PULL_DOWN;
    gpio.Alternate = LL_GPIO_AF_5;
    (void)LL_GPIO_Init(LCD_GPIO_PORT, &gpio);

    /* PE14: SPI4_MOSI (AF5) — PE13 stays GPIO Output (not MISO!) */
    gpio.Pin  = LCD_PIN_MOSI;
    gpio.Pull = LL_GPIO_PULL_NO;
    (void)LL_GPIO_Init(LCD_GPIO_PORT, &gpio);
}

/**
 * @brief  Configure RCC clock routing and initialize SPI4 using STM32H7 LL.
 * @details Selects HSE (25 MHz) as the SPI45 kernel clock, configures SPI4 as
 *          Simplex TX Master Mode 0 (8-bit, MSB-first, software NSS,
 *          @ref LCD_SPI_PRESCALER), enables `AFCNTR` (`LL_SPI_EnableGPIOControl`)
 *          to prevent pin glitches when `SPE=0`, and clears all status flags.
 * @return 0 on success, or -1 if `LL_SPI_Init()` fails.
 */
static int spi4_init_ll(void)
{
    LL_SPI_InitTypeDef spi = { 0 };

    /* Select HSE (25 MHz) as SPI4/SPI5 kernel clock and enable APB2 clock */
    LL_RCC_SetSPIClockSource(LL_RCC_SPI45_CLKSOURCE_HSE);
    LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_SPI4);

    /* Reset SPI4 registers to clean default values (SPE=0, I2SMOD=0) */
    (void)LL_SPI_DeInit(LCD_SPI);

    LL_SPI_StructInit(&spi);
    spi.TransferDirection = LL_SPI_SIMPLEX_TX;           /* PE13 is DC, not MISO */
    spi.Mode              = LL_SPI_MODE_MASTER;
    spi.DataWidth         = LL_SPI_DATAWIDTH_8BIT;
    spi.ClockPolarity     = LL_SPI_POLARITY_LOW;         /* SPI Mode 0 (CPOL=0)  */
    spi.ClockPhase        = LL_SPI_PHASE_1EDGE;          /* SPI Mode 0 (CPHA=0)  */
    spi.NSS               = LL_SPI_NSS_SOFT;             /* Sets SSI=1 in LL     */
    spi.BaudRate          = LCD_SPI_PRESCALER; /* 25 MHz / 2 = 12.5 MHz */
    spi.BitOrder          = LL_SPI_MSB_FIRST;
    spi.CRCCalculation    = LL_SPI_CRCCALCULATION_DISABLE;
    spi.CRCPoly           = 7UL;

    if (LL_SPI_Init(LCD_SPI, &spi) != SUCCESS)
    {
        return -1;
    }

    LL_SPI_SetStandard(LCD_SPI, LL_SPI_PROTOCOL_MOTOROLA);
    LL_SPI_SetNSSPolarity(LCD_SPI, LL_SPI_NSS_POLARITY_LOW);
    LL_SPI_SetFIFOThreshold(LCD_SPI, LL_SPI_FIFO_TH_01DATA);
    LL_SPI_SetTransferSize(LCD_SPI, 0UL);

    /* Keep SCK/MOSI under SPI control even while SPE=0 (prevents glitches) */
    LL_SPI_EnableGPIOControl(LCD_SPI);
    spi_clear_all_flags();

    return 0;
}

/* -------------------------------------------------------------------------- */
/* Public Port API                                                            */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Initialize RCC, GPIOE, and SPI4 and populate @p io_out.
 * @note   Configures active-LOW backlight polarity for the WeAct board and
 *         leaves the backlight OFF until the driver turns it on. `set_reset`
 *         is set to NULL because RST is not routed to a GPIO on WeAct boards.
 * @param[in,out]  port    Pointer to port context to initialize.
 * @param[out]     io_out  Pointer to @ref st7735_io_t vtable to populate.
 * @return 0 on success, or -1 if either pointer is NULL or SPI4 init fails.
 */
int st7735_port_h7_init(st7735_port_h7_t *port, st7735_io_t *io_out)
{
    if ((port == NULL) || (io_out == NULL))
    {
        return -1;
    }

    port->is_initialized   = false;
    port->bl_active_low    = true;
    port->tx_timeout_loops = LCD_DEFAULT_TIMEOUT;

    gpio_init_lcd();
    if (spi4_init_ll() != 0)
    {
        return -1;
    }

    io_out->ctx           = port;
    io_out->write_cmd     = port_write_cmd;
    io_out->write_data    = port_write_data;
    io_out->fill_color    = port_fill_color;
    io_out->set_reset     = NULL;  /* RST is not routed to a GPIO on WeAct */
    io_out->set_backlight = port_set_backlight_cb;
    io_out->delay_ms      = port_delay_ms;

    port->is_initialized = true;
    return 0;
}

/**
 * @brief  Turn off the backlight, disable/reset SPI4, and mark @p port uninitialized.
 * @param[in,out]  port  Pointer to initialized port context.
 * @return 0 on success, or -1 if @p port is NULL or not initialized.
 */
int st7735_port_h7_deinit(st7735_port_h7_t *port)
{
    if ((port == NULL) || !port->is_initialized)
    {
        return -1;
    }

    st7735_port_h7_set_backlight(port, false);
    spi_abort_and_disable();
    cs_high();
    dc_data();
    (void)LL_SPI_DeInit(LCD_SPI);

    port->is_initialized = false;
    return 0;
}

/**
 * @brief  Drive the backlight control pin (PE10) according to configured polarity.
 * @details Safely returns if @p port is NULL.
 * @param[in]  port  Pointer to port context specifying @ref st7735_port_h7_t::bl_active_low.
 * @param[in]  on    true to enable the backlight, false to turn it off.
 */
void st7735_port_h7_set_backlight(const st7735_port_h7_t *port, bool on)
{
    if (port == NULL)
    {
        return;
    }

    const bool drive_high = port->bl_active_low ? !on : on;
    if (drive_high)
    {
        LL_GPIO_SetOutputPin(LCD_GPIO_PORT, LCD_PIN_BL);
    }
    else
    {
        LL_GPIO_ResetOutputPin(LCD_GPIO_PORT, LCD_PIN_BL);
    }
}