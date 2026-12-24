/**
 * @file    port_osal_rtx5.h
 * @brief   cam_osal_ops_t adapter for CMSIS-RTOS2 (Keil RTX5).
 */

#ifndef PORT_OSAL_RTX5_H
#define PORT_OSAL_RTX5_H

#include "cam_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief OSAL abstraction layer context for RTX5. */
typedef struct {
    void    *evt_flags;         /**< Underlying osEventFlagsId_t handle. */
    uint32_t tick_freq_hz;      /**< RTX5 kernel tick frequency in Hz (cached at init). */
    bool     initialized;
    bool     owns_evt_flags;    /**< True if the event flags object was created during init. */
} port_osal_rtx5_ctx_t;

/**
 * @brief  Initialize the RTX5 OSAL adapter and populate cam_osal_ops_t.
 * @param[out] ctx            Pointer to OSAL context.
 * @param[in]  ext_evt_flags  Optional external osEventFlagsId_t handle (e.g., backed by static
 *                            RTX5 control block memory); if NULL, created via osEventFlagsNew(NULL).
 * @param[out] out_ops        Destination cam_osal_ops_t operations table.
 * @return CAM_OK on success, or an error status code on failure.
 */
cam_status_t port_osal_rtx5_init(port_osal_rtx5_ctx_t *ctx,
                                 void *ext_evt_flags,
                                 cam_osal_ops_t *out_ops);

/**
 * @brief  Release OSAL resources (deletes evt_flags only if allocated internally during init).
 * @param[in,out] ctx  Pointer to OSAL context.
 * @return CAM_OK on success, or an error status code on invalid arguments or state.
 */
cam_status_t port_osal_rtx5_deinit(port_osal_rtx5_ctx_t *ctx);

#ifdef __cplusplus
}
#endif

#endif /* PORT_OSAL_RTX5_H */