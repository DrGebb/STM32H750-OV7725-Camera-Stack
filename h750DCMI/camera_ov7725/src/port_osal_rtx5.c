/**
 * @file    port_osal_rtx5.c
 * @brief   Implementation of cam_osal_ops_t over CMSIS-RTOS2 (Keil RTX5).
 */

#include "port_osal_rtx5.h"
#include "cmsis_compiler.h"
#include "cmsis_os2.h"

/**
 * @brief  Convert a duration in milliseconds to kernel ticks (ceiling rounding).
 * @param[in] ms            Duration in milliseconds (or osWaitForever).
 * @param[in] tick_freq_hz  RTOS kernel tick frequency in Hz.
 * @return Equivalent tick count, clamped to [0, osWaitForever - 1] unless ms == osWaitForever.
 */
static uint32_t ms_to_ticks(uint32_t ms, uint32_t tick_freq_hz)
{
    if (ms == 0u) {
        return 0u;
    }
    if (ms == osWaitForever) {
        return osWaitForever;
    }
    if (tick_freq_hz == 1000u) {
        return ms;
    }

    uint64_t ticks = (((uint64_t)ms * (uint64_t)tick_freq_hz) + 999u) / 1000u;
    if (ticks == 0u) {
        return 1u;
    }
    if (ticks >= (uint64_t)osWaitForever) {
        return osWaitForever - 1u;
    }
    return (uint32_t)ticks;
}

/**
 * @brief Delay the calling thread for a specified duration in milliseconds.
 * @param[in] vctx  Pointer to port_osal_rtx5_ctx_t context.
 * @param[in] ms    Delay duration in milliseconds.
 */
static void rtx5_delay_ms(void *vctx, uint32_t ms)
{
    port_osal_rtx5_ctx_t *ctx = (port_osal_rtx5_ctx_t *)vctx;
    if ((ctx == NULL) || !ctx->initialized || (ms == 0u)) {
        return;
    }

    uint32_t ticks = ms_to_ticks(ms, ctx->tick_freq_hz);
    if (ticks > 0u) {
        (void)osDelay(ticks);
    }
}

/**
 * @brief  Return the current RTOS tick counter converted to milliseconds.
 * @param[in] vctx  Pointer to port_osal_rtx5_ctx_t context.
 * @return Elapsed tick count in milliseconds.
 */
static uint32_t rtx5_get_tick_ms(void *vctx)
{
    port_osal_rtx5_ctx_t *ctx = (port_osal_rtx5_ctx_t *)vctx;
    uint32_t ticks = osKernelGetTickCount();

    if ((ctx == NULL) || (ctx->tick_freq_hz == 0u) || (ctx->tick_freq_hz == 1000u)) {
        return ticks;
    }
    return (uint32_t)(((uint64_t)ticks * 1000u) / (uint64_t)ctx->tick_freq_hz);
}

/**
 * @brief  Enter a critical section by saving PRIMASK and disabling maskable interrupts.
 * @param[in] vctx  Pointer to port_osal_rtx5_ctx_t context (unused).
 * @return Previous PRIMASK register value.
 */
static uint32_t rtx5_crit_enter(void *vctx)
{
    (void)vctx;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

/**
 * @brief Exit a critical section by restoring PRIMASK.
 * @param[in] vctx   Pointer to port_osal_rtx5_ctx_t context (unused).
 * @param[in] state  PRIMASK value returned by rtx5_crit_enter().
 */
static void rtx5_crit_exit(void *vctx, uint32_t state)
{
    (void)vctx;
    __set_PRIMASK(state);
}

/**
 * @brief  Set event flags from ISR context using osEventFlagsSet().
 * @param[in] vctx   Pointer to port_osal_rtx5_ctx_t context.
 * @param[in] flags  Bitmask of event flags to set.
 * @return CAM_OK on success, or CAM_ERR_INVALID_STATE on error.
 */
static cam_status_t rtx5_event_set_from_isr(void *vctx, uint32_t flags)
{
    port_osal_rtx5_ctx_t *ctx = (port_osal_rtx5_ctx_t *)vctx;
    if ((ctx == NULL) || !ctx->initialized || (ctx->evt_flags == NULL)) {
        return CAM_ERR_INVALID_STATE;
    }

    /* In CMSIS-RTOS2 / RTX5, osEventFlagsSet() is ISR-safe. */
    uint32_t res = osEventFlagsSet((osEventFlagsId_t)ctx->evt_flags, flags);
    if ((res & osFlagsError) != 0u) {
        return CAM_ERR_INVALID_STATE;
    }
    return CAM_OK;
}

/**
 * @brief  Wait for any bit in the specified event flag mask.
 * @param[in]  vctx        Pointer to port_osal_rtx5_ctx_t context.
 * @param[in]  flags       Event flags bitmask to wait on.
 * @param[in]  timeout_ms  Maximum wait duration in milliseconds.
 * @param[out] out_flags   Optional destination pointer for the matched flags mask.
 * @return CAM_OK on event, CAM_ERR_TIMEOUT on timeout, CAM_ERR_EMPTY on resource unavailable,
 *         or CAM_ERR_INVALID_STATE on error.
 */
static cam_status_t rtx5_event_wait(void *vctx,
                                    uint32_t flags,
                                    uint32_t timeout_ms,
                                    uint32_t *out_flags)
{
    port_osal_rtx5_ctx_t *ctx = (port_osal_rtx5_ctx_t *)vctx;
    if ((ctx == NULL) || !ctx->initialized || (ctx->evt_flags == NULL)) {
        return CAM_ERR_INVALID_STATE;
    }

    uint32_t ticks = ms_to_ticks(timeout_ms, ctx->tick_freq_hz);
    /* osFlagsWaitAny atomically clears returned flags inside RTX5. */
    uint32_t res = osEventFlagsWait((osEventFlagsId_t)ctx->evt_flags,
                                    flags,
                                    osFlagsWaitAny,
                                    ticks);
    if (res == osFlagsErrorTimeout) {
        return CAM_ERR_TIMEOUT;
    }
    if (res == osFlagsErrorResource) {
        return CAM_ERR_EMPTY;
    }
    if ((res & osFlagsError) != 0u) {
        return CAM_ERR_INVALID_STATE;
    }

    if (out_flags != NULL) {
        *out_flags = res;
    }
    return CAM_OK;
}

/**
 * @brief Clear specified event flags.
 * @param[in] vctx   Pointer to port_osal_rtx5_ctx_t context.
 * @param[in] flags  Bitmask of event flags to clear.
 */
static void rtx5_event_clear(void *vctx, uint32_t flags)
{
    port_osal_rtx5_ctx_t *ctx = (port_osal_rtx5_ctx_t *)vctx;
    if ((ctx == NULL) || !ctx->initialized || (ctx->evt_flags == NULL)) {
        return;
    }
    (void)osEventFlagsClear((osEventFlagsId_t)ctx->evt_flags, flags);
}

/**
 * @brief  Initialize the RTX5 OSAL adapter and populate cam_osal_ops_t.
 * @param[out] ctx            Pointer to OSAL context.
 * @param[in]  ext_evt_flags  Optional external osEventFlagsId_t handle, or NULL to allocate internally.
 * @param[out] out_ops        Destination cam_osal_ops_t operations table.
 * @return CAM_OK on success, CAM_ERR_INVALID_ARG on NULL pointers, or CAM_ERR_NO_MEM on allocation failure.
 */
cam_status_t port_osal_rtx5_init(port_osal_rtx5_ctx_t *ctx,
                                 void *ext_evt_flags,
                                 cam_osal_ops_t *out_ops)
{
    if ((ctx == NULL) || (out_ops == NULL)) {
        return CAM_ERR_INVALID_ARG;
    }

    if (ext_evt_flags != NULL) {
        ctx->evt_flags      = ext_evt_flags;
        ctx->owns_evt_flags = false;
    } else {
        osEventFlagsId_t id = osEventFlagsNew(NULL);
        if (id == NULL) {
            return CAM_ERR_NO_MEM;
        }
        ctx->evt_flags      = (void *)id;
        ctx->owns_evt_flags = true;
    }

    uint32_t freq = osKernelGetTickFreq();
    ctx->tick_freq_hz = (freq != 0u) ? freq : 1000u;
    ctx->initialized  = true;

    out_ops->ctx                = ctx;
    out_ops->delay_ms           = rtx5_delay_ms;
    out_ops->get_tick_ms        = rtx5_get_tick_ms;
    out_ops->crit_enter         = rtx5_crit_enter;
    out_ops->crit_exit          = rtx5_crit_exit;
    out_ops->event_set_from_isr = rtx5_event_set_from_isr;
    out_ops->event_wait         = rtx5_event_wait;
    out_ops->event_clear        = rtx5_event_clear;

    return CAM_OK;
}

/**
 * @brief  Deinitialize the RTX5 OSAL adapter and release internally owned event flags.
 * @param[in,out] ctx  Pointer to OSAL context.
 * @return CAM_OK on success, or CAM_ERR_INVALID_STATE if uninitialized.
 */
cam_status_t port_osal_rtx5_deinit(port_osal_rtx5_ctx_t *ctx)
{
    if ((ctx == NULL) || !ctx->initialized) {
        return CAM_ERR_INVALID_STATE;
    }

    if (ctx->owns_evt_flags && (ctx->evt_flags != NULL)) {
        (void)osEventFlagsDelete((osEventFlagsId_t)ctx->evt_flags);
    }

    ctx->evt_flags      = NULL;
    ctx->owns_evt_flags = false;
    ctx->initialized    = false;
    return CAM_OK;
}