/**
 * @file    cam_service.h
 * @brief   High-level frame capture service decoupled from HAL, STM32, and RTOS specifics.
 */

#ifndef CAM_SERVICE_H
#define CAM_SERVICE_H

#include "cam_frame_pool.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Camera service initialization parameters. */
typedef struct {
    const cam_sensor_ops_t  *sensor;              /**< Sensor interface (OV7725 or mock). */
    const cam_capture_ops_t *capture;             /**< Capture interface (DCMI+DMA or mock). */
    const cam_osal_ops_t    *osal;                /**< RTOS abstraction interface (RTX5 or mock). */
    uint8_t *const          *buffers;             /**< Array of pointers to frame buffers. */
    uint8_t                  buffer_count;        /**< Number of buffers (1..CAM_POOL_MAX_BUFFERS). */
    uint32_t                 buffer_capacity;     /**< Capacity of each buffer in bytes. */
    uint32_t                 buffer_align;        /**< Required alignment in bytes (CAM_CACHE_LINE_BYTES on CM7). */
    bool                     drop_oldest_on_full; /**< True to evict the oldest READY frame in continuous mode when full. */
} cam_service_params_t;

/** @brief Camera service context (statically allocated; no dynamic allocation). */
typedef struct {
    const cam_sensor_ops_t  *sensor;
    const cam_capture_ops_t *capture;
    const cam_osal_ops_t    *osal;
    cam_frame_pool_t         pool;

    cam_config_t             cfg;
    cam_sync_cfg_t           sync;
    cam_stats_t              stats;

    uint16_t                 manuf_id;
    uint16_t                 dev_id;

    uint16_t                 out_width;
    uint16_t                 out_height;
    uint16_t                 out_stride;
    uint32_t                 frame_bytes;
    uint32_t                 next_frame_id;

    uint8_t                  dma_pool_idx[2];   /**< Pool slot index mapped to DMA slot 0/1 (0xFF = unassigned). */
    uint32_t                 pending_err_flags; /**< Deferred ISR error flags not yet reported to the consumer. */

    bool                     drop_oldest_on_full;
    bool                     use_double_buf;    /**< True when buffer_count >= 3 and start_double is available. */
    bool                     dma_active;        /**< True while hardware capture DMA is currently armed. */
    bool                     initialized;
    bool                     configured;
    bool                     running;
} cam_service_t;

/**
 * @brief  Initialize the service, buffer pool, capture port, and sensor (probe and reset).
 * @param[out] svc     Pointer to service context.
 * @param[in]  params  Pointer to initialization parameters.
 * @return CAM_OK on success, or an error status code on failure.
 */
cam_status_t cam_service_init(cam_service_t *svc, const cam_service_params_t *params);

/**
 * @brief  Stop capture if active and deinitialize the capture port.
 * @param[in,out] svc  Pointer to service context.
 * @return CAM_OK on success, or an error status code on failure.
 */
cam_status_t cam_service_deinit(cam_service_t *svc);

/**
 * @brief  Configure the sensor and capture interface (must be called while stopped).
 *         Validates 4-byte alignment for DMA/CROP and NDTR transfer limits.
 * @param[in,out] svc  Pointer to service context.
 * @param[in]     cfg  Pointer to requested camera configuration.
 * @return CAM_OK on success, or an error status code on invalid arguments or state.
 */
cam_status_t cam_service_configure(cam_service_t *svc, const cam_config_t *cfg);

/**
 * @brief  Start frame capture according to cfg.mode (continuous or snapshot).
 * @param[in,out] svc  Pointer to service context.
 * @return CAM_OK on success, or an error status code on failure.
 */
cam_status_t cam_service_start(cam_service_t *svc);

/**
 * @brief  Stop frame capture and return active DMA buffer slots to FREE.
 * @param[in,out] svc  Pointer to service context.
 * @return CAM_OK on success, or an error status code on failure.
 */
cam_status_t cam_service_stop(cam_service_t *svc);

/**
 * @brief  Acquire the next ready frame (zero-copy).
 *         Invalidates D-cache if capture->invalidate_dcache is provided.
 * @param[in,out] svc         Pointer to service context.
 * @param[out]    out_frame   Destination pointer for the acquired frame descriptor.
 * @param[in]     timeout_ms  Wait timeout in milliseconds (0 returns immediately if no frame is ready).
 * @return CAM_OK on success, or an error status code on timeout, empty queue, or capture error.
 */
cam_status_t cam_service_acquire_frame(cam_service_t *svc,
                                       cam_frame_t *out_frame,
                                       uint32_t timeout_ms);

/**
 * @brief  Return a frame to the pool after consumer processing (NN / USB / ETH / LCD).
 *         In continuous mode with 1-2 buffers, releasing may automatically rearm DMA.
 * @param[in,out] svc    Pointer to service context.
 * @param[in]     frame  Pointer to the frame descriptor to release.
 * @return CAM_OK on success, or an error status code on failure.
 */
cam_status_t cam_service_release_frame(cam_service_t *svc, const cam_frame_t *frame);

/**
 * @brief  Update sensor horizontal mirror and vertical flip settings at runtime.
 * @param[in,out] svc      Pointer to service context.
 * @param[in]     hmirror  Horizontal mirror enable state.
 * @param[in]     vflip    Vertical flip enable state.
 * @return CAM_OK on success, or an error status code on failure.
 */
cam_status_t cam_service_set_mirror_flip(cam_service_t *svc, bool hmirror, bool vflip);

/**
 * @brief  Enable or disable the sensor built-in color bar test pattern.
 * @param[in,out] svc     Pointer to service context.
 * @param[in]     enable  True to enable the test pattern, false to disable.
 * @return CAM_OK on success, or an error status code on failure.
 */
cam_status_t cam_service_set_test_pattern(cam_service_t *svc, bool enable);

/**
 * @brief  Retrieve a snapshot of the capture statistics counters.
 * @param[in]  svc        Pointer to service context.
 * @param[out] out_stats  Destination pointer for the statistics structure.
 * @return CAM_OK on success, or an error status code on invalid arguments or state.
 */
cam_status_t cam_service_get_stats(const cam_service_t *svc, cam_stats_t *out_stats);

/**
 * @brief  Reset capture statistics counters to zero.
 * @param[in,out] svc  Pointer to service context.
 * @return CAM_OK on success, or an error status code on invalid arguments or state.
 */
cam_status_t cam_service_reset_stats(cam_service_t *svc);

/**
 * @brief  Retrieve the sensor manufacturer and device IDs captured during initialization.
 * @param[in]  svc           Pointer to service context.
 * @param[out] out_manuf_id  Optional destination pointer for the manufacturer ID.
 * @param[out] out_dev_id    Optional destination pointer for the device ID.
 * @return CAM_OK on success, or an error status code on invalid arguments or state.
 */
cam_status_t cam_service_get_ids(const cam_service_t *svc,
                                 uint16_t *out_manuf_id,
                                 uint16_t *out_dev_id);

/**
 * @brief  Query whether frame capture is currently active.
 * @param[in] svc  Pointer to service context.
 * @return true if capture is running, false otherwise.
 */
bool cam_service_is_running(const cam_service_t *svc);

#ifdef __cplusplus
}
#endif

#endif /* CAM_SERVICE_H */