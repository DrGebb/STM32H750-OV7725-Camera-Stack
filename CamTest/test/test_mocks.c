/**
 * @file    test_mocks.c
 * @brief   Mock implementations of hardware and RTOS interfaces for Unity unit tests.
 */

#include "test_mocks.h"
#include "ov7725_regs.h"
#include <string.h>

/* -------------------------------------------------------------------------- */
/* SCCB/I2C bus mock                                                          */
/* -------------------------------------------------------------------------- */

/**
 * @brief Simulated 8-bit register write callback.
 * @param[in,out] ctx    Pointer to mock_bus_t instance.
 * @param[in]     addr7  7-bit slave address.
 * @param[in]     reg    Register address.
 * @param[in]     val    Value to write.
 * @return CAM_OK on success, or configured failure status on injected fault.
 */
static cam_status_t bus_write8_cb(void *ctx, uint8_t addr7, uint8_t reg, uint8_t val)
{
    mock_bus_t *m = (mock_bus_t *)ctx;
    m->last_addr7 = addr7;
    m->write_count++;

    if ((m->fail_write_on_call != 0u) && (m->write_count == m->fail_write_on_call)) {
        return m->fail_status;
    }

    m->regs[reg] = val;
    if (m->log_count < MOCK_BUS_LOG_MAX) {
        m->log[m->log_count].reg = reg;
        m->log[m->log_count].val = val;
        m->log_count++;
    }
    return CAM_OK;
}

/**
 * @brief Simulated 8-bit register read callback.
 * @param[in,out] ctx    Pointer to mock_bus_t instance.
 * @param[in]     addr7  7-bit slave address.
 * @param[in]     reg    Register address.
 * @param[out]    val    Destination pointer for read value.
 * @return CAM_OK on success, or configured failure status on injected fault.
 */
static cam_status_t bus_read8_cb(void *ctx, uint8_t addr7, uint8_t reg, uint8_t *val)
{
    mock_bus_t *m = (mock_bus_t *)ctx;
    m->last_addr7 = addr7;
    m->read_count++;

    if ((m->fail_read_on_call != 0u) && (m->read_count == m->fail_read_on_call)) {
        return m->fail_status;
    }

    *val = m->regs[reg];
    return CAM_OK;
}

/**
 * @brief Simulated PWDN control pin callback.
 * @param[in,out] ctx          Pointer to mock_bus_t instance.
 * @param[in]     assert_pwdn  Requested PWDN signal state.
 */
static void bus_pwdn_cb(void *ctx, bool assert_pwdn)
{
    mock_bus_t *m = (mock_bus_t *)ctx;
    m->pwdn_calls++;
    m->last_pwdn = assert_pwdn;
}

/**
 * @brief Simulated RESET control pin callback.
 * @param[in,out] ctx           Pointer to mock_bus_t instance.
 * @param[in]     assert_reset  Requested RESET signal state.
 */
static void bus_reset_cb(void *ctx, bool assert_reset)
{
    mock_bus_t *m = (mock_bus_t *)ctx;
    m->reset_calls++;
    m->last_reset = assert_reset;
    if (assert_reset) {
        m->reset_high_seen = true;
    } else {
        m->reset_low_seen = true;
    }
}

/**
 * @brief Simulated bus recovery callback.
 * @param[in,out] ctx  Pointer to mock_bus_t instance.
 * @return Always returns CAM_OK.
 */
static cam_status_t bus_recover_cb(void *ctx)
{
    mock_bus_t *m = (mock_bus_t *)ctx;
    m->recover_calls++;
    return CAM_OK;
}

/**
 * @brief Initialize the SCCB/I2C bus mock and populate its cam_bus_ops_t vtable.
 * @param[out] m                      Pointer to mock_bus_t state to initialize.
 * @param[out] ops                    Pointer to bus operations table to populate.
 * @param[in]  provide_optional_pins  True to bind optional PWDN, RESET, and recovery callbacks.
 */
void mock_bus_init(mock_bus_t *m,
                   cam_bus_ops_t *ops,
                   bool provide_optional_pins)
{
    (void)memset(m, 0, sizeof(*m));
    m->fail_status = CAM_ERR_BUS_IO;

    /* Factory default register values per OV7725 Datasheet v1.1 (Table 6). */
    m->regs[OV7725_REG_MIDH]      = 0x7Fu;
    m->regs[OV7725_REG_MIDL]      = 0xA2u;
    m->regs[OV7725_REG_PID]       = 0x77u;
    m->regs[OV7725_REG_VER]       = 0x21u;
    m->regs[OV7725_REG_COM2]      = 0x01u;
    m->regs[OV7725_REG_COM3]      = 0x10u;
    m->regs[OV7725_REG_COM4]      = 0x41u;
    m->regs[OV7725_REG_COM5]      = 0x01u;
    m->regs[OV7725_REG_CLKRC]     = 0x80u;
    m->regs[OV7725_REG_COM8]      = 0x8Fu;
    m->regs[OV7725_REG_DSP_CTRL3] = 0x10u;
    m->regs[OV7725_REG_DSP_CTRL4] = 0x00u;

    ops->ctx         = m;
    ops->reg_write8  = bus_write8_cb;
    ops->reg_read8   = bus_read8_cb;
    ops->set_pwdn    = provide_optional_pins ? bus_pwdn_cb    : NULL;
    ops->set_reset   = provide_optional_pins ? bus_reset_cb   : NULL;
    ops->bus_recover = provide_optional_pins ? bus_recover_cb : NULL;
}

/**
 * @brief  Count logged writes targeting a specific register address.
 * @param[in] m    Pointer to mock_bus_t state.
 * @param[in] reg  Register address to match.
 * @return Number of recorded writes to the specified register.
 */
uint32_t mock_bus_count_writes_to(const mock_bus_t *m, uint8_t reg)
{
    uint32_t cnt = 0u;
    for (uint32_t i = 0u; i < m->log_count; i++) {
        if (m->log[i].reg == reg) {
            cnt++;
        }
    }
    return cnt;
}

/**
 * @brief  Retrieve the last logged value written to a specific register address.
 * @param[in]  m        Pointer to mock_bus_t state.
 * @param[in]  reg      Register address to search.
 * @param[out] out_val  Optional destination pointer for the last written value.
 * @return true if at least one write to the register was logged, false otherwise.
 */
bool mock_bus_last_write_to(const mock_bus_t *m, uint8_t reg, uint8_t *out_val)
{
    bool found = false;
    for (uint32_t i = 0u; i < m->log_count; i++) {
        if (m->log[i].reg == reg) {
            if (out_val != NULL) {
                *out_val = m->log[i].val;
            }
            found = true;
        }
    }
    return found;
}

/**
 * @brief  Check whether any write to the specified register has been logged.
 * @param[in] m    Pointer to mock_bus_t state.
 * @param[in] reg  Register address to check.
 * @return true if at least one write was recorded, false otherwise.
 */
bool mock_bus_any_write_to(const mock_bus_t *m, uint8_t reg)
{
    return mock_bus_count_writes_to(m, reg) > 0u;
}

/* -------------------------------------------------------------------------- */
/* OSAL mock                                                                  */
/* -------------------------------------------------------------------------- */

/**
 * @brief Simulated millisecond delay callback.
 * @param[in,out] ctx  Pointer to mock_osal_t instance.
 * @param[in]     ms   Delay duration in milliseconds.
 */
static void osal_delay_ms_cb(void *ctx, uint32_t ms)
{
    mock_osal_t *m = (mock_osal_t *)ctx;
    m->delay_calls++;
    m->last_delay_ms   = ms;
    m->total_delay_ms += ms;
    if (m->auto_advance_delay) {
        m->tick_ms += ms;
    }
}

/**
 * @brief Simulated monotonic tick counter callback.
 * @param[in] ctx  Pointer to mock_osal_t instance.
 * @return Current simulated tick count in milliseconds.
 */
static uint32_t osal_get_tick_cb(void *ctx)
{
    mock_osal_t *m = (mock_osal_t *)ctx;
    return m->tick_ms;
}

/**
 * @brief Simulated critical section entry callback.
 * @param[in,out] ctx  Pointer to mock_osal_t instance.
 * @return Incremented critical section nesting depth.
 */
static uint32_t osal_crit_enter_cb(void *ctx)
{
    mock_osal_t *m = (mock_osal_t *)ctx;
    m->crit_enter_count++;
    m->crit_depth++;
    return (uint32_t)m->crit_depth;
}

/**
 * @brief Simulated critical section exit callback.
 * @param[in,out] ctx    Pointer to mock_osal_t instance.
 * @param[in]     state  Saved interrupt state token (unused).
 */
static void osal_crit_exit_cb(void *ctx, uint32_t state)
{
    mock_osal_t *m = (mock_osal_t *)ctx;
    (void)state;
    m->crit_exit_count++;
    m->crit_depth--;
}

/**
 * @brief Simulated ISR-safe event flag signaling callback.
 * @param[in,out] ctx    Pointer to mock_osal_t instance.
 * @param[in]     flags  Bitmask of event flags to set.
 * @return Always returns CAM_OK.
 */
static cam_status_t osal_event_set_isr_cb(void *ctx, uint32_t flags)
{
    mock_osal_t *m = (mock_osal_t *)ctx;
    m->event_set_calls++;
    m->pending_events |= flags;
    return CAM_OK;
}

/**
 * @brief Simulated event wait callback with optional hook injection and spurious wakeup support.
 * @param[in,out] ctx         Pointer to mock_osal_t instance.
 * @param[in]     flags       Bitmask of event flags to wait for.
 * @param[in]     timeout_ms  Maximum wait time in milliseconds.
 * @param[out]    out_flags   Optional destination pointer for matched event flags.
 * @return CAM_OK on event match or spurious wakeup, CAM_ERR_TIMEOUT on timeout, or CAM_ERR_EMPTY otherwise.
 */
static cam_status_t osal_event_wait_cb(void *ctx,
                                       uint32_t flags,
                                       uint32_t timeout_ms,
                                       uint32_t *out_flags)
{
    mock_osal_t *m = (mock_osal_t *)ctx;
    m->event_wait_calls++;
    m->last_wait_timeout_ms = timeout_ms;

    if (m->on_wait_hook != NULL) {
        m->on_wait_hook(m, timeout_ms);
    }

    uint32_t matched = m->pending_events & flags;
    if (matched != 0u) {
        m->pending_events &= ~matched;
        if (out_flags != NULL) {
            *out_flags = matched;
        }
        return CAM_OK;
    }

    if (m->spurious_wakeups > 0u) {
        m->spurious_wakeups--;
        if (timeout_ms > 0u) {
            m->tick_ms += 1u;
        }
        if (out_flags != NULL) {
            *out_flags = 0u;
        }
        return CAM_OK;
    }

    if (m->auto_timeout_on_wait) {
        m->tick_ms += timeout_ms;
        return CAM_ERR_TIMEOUT;
    }
    return CAM_ERR_EMPTY;
}

/**
 * @brief Simulated event flag clear callback.
 * @param[in,out] ctx    Pointer to mock_osal_t instance.
 * @param[in]     flags  Bitmask of event flags to clear.
 */
static void osal_event_clear_cb(void *ctx, uint32_t flags)
{
    mock_osal_t *m = (mock_osal_t *)ctx;
    m->event_clear_calls++;
    m->pending_events &= ~flags;
}

/**
 * @brief Initialize the OSAL mock and populate its cam_osal_ops_t vtable.
 * @param[out] m    Pointer to mock_osal_t state to initialize.
 * @param[out] ops  Pointer to OSAL operations table to populate.
 */
void mock_osal_init(mock_osal_t *m, cam_osal_ops_t *ops)
{
    (void)memset(m, 0, sizeof(*m));
    m->auto_advance_delay   = true;
    m->auto_timeout_on_wait = true;

    ops->ctx                = m;
    ops->delay_ms           = osal_delay_ms_cb;
    ops->get_tick_ms        = osal_get_tick_cb;
    ops->crit_enter         = osal_crit_enter_cb;
    ops->crit_exit          = osal_crit_exit_cb;
    ops->event_set_from_isr = osal_event_set_isr_cb;
    ops->event_wait         = osal_event_wait_cb;
    ops->event_clear        = osal_event_clear_cb;
}

/* -------------------------------------------------------------------------- */
/* DCMI/DMA capture pipeline mock                                             */
/* -------------------------------------------------------------------------- */

/**
 * @brief Simulated capture subsystem initialization callback.
 * @param[in,out] ctx     Pointer to mock_capture_t instance.
 * @param[in]     isr_cb  Interrupt callback registered by the service layer.
 * @param[in]     cb_ctx  Opaque context forwarded to isr_cb.
 * @return Configured mock return status.
 */
static cam_status_t cap_init_cb(void *ctx, cam_capture_event_cb_t isr_cb, void *cb_ctx)
{
    mock_capture_t *m = (mock_capture_t *)ctx;
    m->init_calls++;
    m->isr_cb = isr_cb;
    m->cb_ctx = cb_ctx;
    return m->ret_init;
}

/**
 * @brief Simulated capture subsystem deinitialization callback.
 * @param[in,out] ctx  Pointer to mock_capture_t instance.
 * @return Configured mock return status.
 */
static cam_status_t cap_deinit_cb(void *ctx)
{
    mock_capture_t *m = (mock_capture_t *)ctx;
    m->deinit_calls++;
    return m->ret_deinit;
}

/**
 * @brief Simulated capture hardware configuration callback.
 * @param[in,out] ctx  Pointer to mock_capture_t instance.
 * @param[in]     cfg  Capture timing and geometry configuration.
 * @return Configured mock return status.
 */
static cam_status_t cap_configure_cb(void *ctx, const cam_capture_cfg_t *cfg)
{
    mock_capture_t *m = (mock_capture_t *)ctx;
    m->configure_calls++;
    m->last_cfg = *cfg;
    return m->ret_configure;
}

/**
 * @brief Simulated single-buffer DMA capture start callback.
 * @param[in,out] ctx    Pointer to mock_capture_t instance.
 * @param[in]     buf    Destination buffer pointer.
 * @param[in]     bytes  Expected transfer length in bytes.
 * @return Configured mock return status.
 */
static cam_status_t cap_start_single_cb(void *ctx, uint8_t *buf, uint32_t bytes)
{
    mock_capture_t *m = (mock_capture_t *)ctx;
    m->start_single_calls++;
    m->last_single_buf   = buf;
    m->last_single_bytes = bytes;
    if (m->single_hist_count < MOCK_CAP_HIST_MAX) {
        m->single_hist[m->single_hist_count] = buf;
        m->single_hist_count++;
    }
    return m->ret_start_single;
}

/**
 * @brief Simulated hardware double-buffer DMA capture start callback.
 * @param[in,out] ctx    Pointer to mock_capture_t instance.
 * @param[in]     buf0   Buffer pointer for DMA slot 0.
 * @param[in]     buf1   Buffer pointer for DMA slot 1.
 * @param[in]     bytes  Expected transfer length per frame in bytes.
 * @return Configured mock return status.
 */
static cam_status_t cap_start_double_cb(void *ctx, uint8_t *buf0, uint8_t *buf1, uint32_t bytes)
{
    mock_capture_t *m = (mock_capture_t *)ctx;
    m->start_double_calls++;
    m->last_dbuf0      = buf0;
    m->last_dbuf1      = buf1;
    m->last_dbuf_bytes = bytes;
    return m->ret_start_double;
}

/**
 * @brief Simulated next-buffer assignment callback for hardware double-buffer mode.
 * @param[in,out] ctx   Pointer to mock_capture_t instance.
 * @param[in]     slot  Target DMA memory slot index (0 or 1).
 * @param[in]     buf   Replacement buffer pointer.
 * @return Configured mock return status.
 */
static cam_status_t cap_set_next_buf_cb(void *ctx, uint8_t slot, uint8_t *buf)
{
    mock_capture_t *m = (mock_capture_t *)ctx;
    m->set_next_buf_calls++;
    m->last_next_slot = slot;
    m->last_next_buf  = buf;
    if (m->next_hist_count < MOCK_CAP_HIST_MAX) {
        m->next_slot_hist[m->next_hist_count] = slot;
        m->next_buf_hist[m->next_hist_count]  = buf;
        m->next_hist_count++;
    }
    return m->ret_set_next_buf;
}

/**
 * @brief Simulated capture stop callback.
 * @param[in,out] ctx  Pointer to mock_capture_t instance.
 * @return Configured mock return status.
 */
static cam_status_t cap_stop_cb(void *ctx)
{
    mock_capture_t *m = (mock_capture_t *)ctx;
    m->stop_calls++;
    return m->ret_stop;
}

/**
 * @brief Simulated D-cache invalidation callback.
 * @param[in,out] ctx   Pointer to mock_capture_t instance.
 * @param[in]     addr  Base address of the memory range to invalidate.
 * @param[in]     size  Length of the memory range in bytes.
 */
static void cap_invalidate_cb(void *ctx, void *addr, uint32_t size)
{
    mock_capture_t *m = (mock_capture_t *)ctx;
    m->invalidate_calls++;
    m->last_inv_addr = addr;
    m->last_inv_size = size;
}

/**
 * @brief Initialize the capture pipeline mock and populate its cam_capture_ops_t vtable.
 * @param[out] m                   Pointer to mock_capture_t state to initialize.
 * @param[out] ops                 Pointer to capture operations table to populate.
 * @param[in]  enable_double_buf   True to expose start_double and set_next_buf callbacks.
 * @param[in]  enable_dcache_hook  True to expose the invalidate_dcache callback.
 */
void mock_capture_init(mock_capture_t *m,
                       cam_capture_ops_t *ops,
                       bool enable_double_buf,
                       bool enable_dcache_hook)
{
    (void)memset(m, 0, sizeof(*m));

    ops->ctx               = m;
    ops->init              = cap_init_cb;
    ops->deinit            = cap_deinit_cb;
    ops->configure         = cap_configure_cb;
    ops->start_single      = cap_start_single_cb;
    ops->start_double      = enable_double_buf  ? cap_start_double_cb : NULL;
    ops->set_next_buf      = enable_double_buf  ? cap_set_next_buf_cb : NULL;
    ops->stop              = cap_stop_cb;
    ops->invalidate_dcache = enable_dcache_hook ? cap_invalidate_cb   : NULL;
}

/**
 * @brief Invoke the registered capture ISR callback with synthetic event parameters.
 * @param[in] m         Pointer to mock_capture_t state.
 * @param[in] evt_mask  Bitmask of CAM_EVT_* event flags.
 * @param[in] buf_slot  Completed DMA slot index or CAM_BUF_SLOT_UNKNOWN.
 * @param[in] bytes_rx  Received byte count reported for the event.
 */
void mock_capture_fire_isr(mock_capture_t *m,
                           uint32_t evt_mask,
                           uint32_t buf_slot,
                           uint32_t bytes_rx)
{
    if (m->isr_cb != NULL) {
        m->isr_cb(m->cb_ctx, evt_mask, buf_slot, bytes_rx);
    }
}

/* -------------------------------------------------------------------------- */
/* Image sensor mock                                                          */
/* -------------------------------------------------------------------------- */

/**
 * @brief Simulated sensor identification probe callback.
 * @param[in,out] ctx      Pointer to mock_sensor_t instance.
 * @param[out]    out_mid  Optional destination pointer for manufacturer ID.
 * @param[out]    out_did  Optional destination pointer for device ID.
 * @return Configured mock return status.
 */
static cam_status_t sensor_probe_cb(void *ctx, uint16_t *out_mid, uint16_t *out_did)
{
    mock_sensor_t *m = (mock_sensor_t *)ctx;
    m->probe_calls++;
    if (out_mid != NULL) {
        *out_mid = m->manuf_id;
    }
    if (out_did != NULL) {
        *out_did = m->dev_id;
    }
    return m->ret_probe;
}

/**
 * @brief Simulated sensor reset callback.
 * @param[in,out] ctx  Pointer to mock_sensor_t instance.
 * @return Configured mock return status.
 */
static cam_status_t sensor_reset_cb(void *ctx)
{
    mock_sensor_t *m = (mock_sensor_t *)ctx;
    m->reset_calls++;
    return m->ret_reset;
}

/**
 * @brief Simulated sensor configuration callback.
 * @param[in,out] ctx       Pointer to mock_sensor_t instance.
 * @param[in]     cfg       Requested camera configuration.
 * @param[out]    out_sync  Optional destination pointer for sensor output sync parameters.
 * @return Configured mock return status.
 */
static cam_status_t sensor_apply_cfg_cb(void *ctx,
                                        const cam_config_t *cfg,
                                        cam_sync_cfg_t *out_sync)
{
    mock_sensor_t *m = (mock_sensor_t *)ctx;
    m->apply_config_calls++;
    m->last_cfg = *cfg;
    if (out_sync != NULL) {
        *out_sync = m->out_sync;
    }
    return m->ret_apply_config;
}

/**
 * @brief Simulated sensor mirror/flip control callback.
 * @param[in,out] ctx      Pointer to mock_sensor_t instance.
 * @param[in]     hmirror  Horizontal mirror enable state.
 * @param[in]     vflip    Vertical flip enable state.
 * @return Configured mock return status.
 */
static cam_status_t sensor_mirror_flip_cb(void *ctx, bool hmirror, bool vflip)
{
    mock_sensor_t *m = (mock_sensor_t *)ctx;
    m->mirror_flip_calls++;
    m->last_hmirror = hmirror;
    m->last_vflip   = vflip;
    return m->ret_mirror_flip;
}

/**
 * @brief Simulated sensor test-pattern control callback.
 * @param[in,out] ctx     Pointer to mock_sensor_t instance.
 * @param[in]     enable  Test pattern enable state.
 * @return Configured mock return status.
 */
static cam_status_t sensor_test_pattern_cb(void *ctx, bool enable)
{
    mock_sensor_t *m = (mock_sensor_t *)ctx;
    m->test_pattern_calls++;
    m->last_test_pattern = enable;
    return m->ret_test_pattern;
}

/**
 * @brief Simulated sensor standby control callback.
 * @param[in,out] ctx     Pointer to mock_sensor_t instance.
 * @param[in]     enable  Standby enable state.
 * @return Configured mock return status.
 */
static cam_status_t sensor_standby_cb(void *ctx, bool enable)
{
    mock_sensor_t *m = (mock_sensor_t *)ctx;
    m->standby_calls++;
    m->last_standby = enable;
    return m->ret_standby;
}

/**
 * @brief Initialize the image sensor mock and populate its cam_sensor_ops_t vtable.
 * @param[out] m    Pointer to mock_sensor_t state to initialize.
 * @param[out] ops  Pointer to sensor operations table to populate.
 */
void mock_sensor_init(mock_sensor_t *m, cam_sensor_ops_t *ops)
{
    (void)memset(m, 0, sizeof(*m));
    m->manuf_id                = OV7725_MANUF_ID_EXPECTED;
    m->dev_id                  = OV7725_DEV_ID_MIN;
    m->out_sync.pclk_edge      = CAM_PCLK_RISING;
    m->out_sync.hsync_pol      = CAM_POL_INACTIVE_LOW;
    m->out_sync.vsync_pol      = CAM_POL_INACTIVE_LOW;
    m->out_sync.bus_width_bits = 8u;

    ops->ctx              = m;
    ops->probe            = sensor_probe_cb;
    ops->reset            = sensor_reset_cb;
    ops->apply_config     = sensor_apply_cfg_cb;
    ops->set_mirror_flip  = sensor_mirror_flip_cb;
    ops->set_test_pattern = sensor_test_pattern_cb;
    ops->set_standby      = sensor_standby_cb;
}