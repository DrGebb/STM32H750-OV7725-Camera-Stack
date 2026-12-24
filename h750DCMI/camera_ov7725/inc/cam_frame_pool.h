/**
 * @file    cam_frame_pool.h
 * @brief   Zero-copy frame buffer pool with a READY-frame FIFO queue.
 *
 * Slot lifecycle:
 *   FREE --(alloc_for_dma)--> DMA --(commit_dma)--> READY --(acquire_ready)--> IN_USE
 *    ▲                         │                      │                          │
 *    └────(abort_dma)──────────┘                      │                          │
 *    └────────────────────(reclaim_oldest_ready)──────┘                          │
 *    └────────────────────────────(release)──────────────────────────────────────┘
 */

#ifndef CAM_FRAME_POOL_H
#define CAM_FRAME_POOL_H

#include "cam_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Lifecycle state of an individual pool slot. */
typedef enum {
    CAM_BUF_STATE_FREE   = 0,   /**< Free and available for DMA allocation. */
    CAM_BUF_STATE_DMA    = 1,   /**< Reserved for active DCMI/DMA reception. */
    CAM_BUF_STATE_READY  = 2,   /**< Frame complete and queued in the READY FIFO. */
    CAM_BUF_STATE_IN_USE = 3    /**< Acquired by the consumer (NN / USB / ETH / LCD). */
} cam_buf_state_t;

/** @brief Metadata for a completed frame passed to cam_frame_pool_commit_dma(). */
typedef struct {
    uint32_t     bytes_valid;
    uint16_t     width;
    uint16_t     height;
    uint16_t     stride_bytes;
    cam_pixfmt_t format;
    uint32_t     frame_id;
    uint32_t     timestamp_ms;
    uint32_t     flags;
} cam_frame_meta_t;

/** @brief Internal descriptor for a single buffer slot. */
typedef struct {
    uint8_t          *data;
    cam_buf_state_t   state;
    cam_frame_meta_t  meta;
} cam_buf_slot_t;

/** @brief Pool context (statically allocated by the caller; no dynamic allocation). */
typedef struct {
    cam_buf_slot_t        slots[CAM_POOL_MAX_BUFFERS];
    uint8_t               ready_q[CAM_POOL_MAX_BUFFERS]; /**< Circular FIFO of READY slot indices. */
    uint8_t               q_head;
    uint8_t               q_tail;
    uint8_t               q_count;
    uint8_t               count;                         /**< Number of active slots (1..4). */
    uint32_t              capacity;                      /**< Capacity of each buffer in bytes. */
    uint32_t              dropped_count;                 /**< Number of READY frames evicted for newer frames. */
    const cam_osal_ops_t *osal;                          /**< Critical-section interface (may be NULL for unlocked access). */
    bool                  initialized;
} cam_frame_pool_t;

/**
 * @brief  Initialize the pool over an array of caller-allocated buffers.
 * @param[out] pool            Pointer to pool context.
 * @param[in]  bufs            Array of buffer pointers (must be non-NULL, distinct, and non-overlapping).
 * @param[in]  count           Number of buffers (1..CAM_POOL_MAX_BUFFERS).
 * @param[in]  buf_capacity    Capacity of each buffer in bytes (> 0).
 * @param[in]  required_align  Required power-of-two alignment for buffer addresses and capacity
 *                             (e.g., CAM_CACHE_LINE_BYTES = 32; 0 disables alignment checks).
 * @param[in]  osal            Optional OSAL critical-section interface (or NULL for single-threaded use).
 * @return CAM_OK on success, or an error status code on invalid arguments or alignment failure.
 */
cam_status_t cam_frame_pool_init(cam_frame_pool_t *pool,
                                 uint8_t *const *bufs,
                                 uint8_t count,
                                 uint32_t buf_capacity,
                                 uint32_t required_align,
                                 const cam_osal_ops_t *osal);

/**
 * @brief  Reset all slots to FREE, clear the READY FIFO, and zero the drop counter.
 *         Must only be called while DMA is stopped and no buffers are held by consumers.
 * @param[in,out] pool  Pointer to pool context.
 * @return CAM_OK on success, or CAM_ERR_INVALID_STATE if not initialized.
 */
cam_status_t cam_frame_pool_reset(cam_frame_pool_t *pool);

/**
 * @brief  Reserve a FREE slot for DMA reception (FREE -> DMA).
 * @param[in,out] pool     Pointer to pool context.
 * @param[out]    out_idx  Optional destination pointer for the allocated slot index.
 * @param[out]    out_ptr  Optional destination pointer for the buffer base address.
 * @return CAM_OK with slot index/pointer, or CAM_ERR_NO_MEM if no FREE slot is available.
 */
cam_status_t cam_frame_pool_alloc_for_dma(cam_frame_pool_t *pool,
                                          uint8_t *out_idx,
                                          uint8_t **out_ptr);

/**
 * @brief  Reclaim the oldest READY frame (READY -> FREE) and increment dropped_count.
 *         Allows capture to continue when the consumer (NN/LCD) is slower than the sensor.
 * @param[in,out] pool     Pointer to pool context.
 * @param[out]    out_idx  Optional destination pointer for the reclaimed slot index.
 * @return CAM_OK if a slot was returned to FREE, or CAM_ERR_EMPTY if the READY FIFO is empty.
 */
cam_status_t cam_frame_pool_reclaim_oldest_ready(cam_frame_pool_t *pool,
                                                 uint8_t *out_idx);

/**
 * @brief  Commit a completed frame and enqueue it into the READY FIFO (DMA -> READY).
 * @param[in,out] pool  Pointer to pool context.
 * @param[in]     idx   Slot index previously allocated for DMA.
 * @param[in]     meta  Pointer to frame metadata descriptor.
 * @return CAM_OK on success, or an error status code on invalid state or arguments.
 */
cam_status_t cam_frame_pool_commit_dma(cam_frame_pool_t *pool,
                                       uint8_t idx,
                                       const cam_frame_meta_t *meta);

/**
 * @brief  Abort capture on a DMA-reserved slot on error, overrun, or stop (DMA -> FREE).
 * @param[in,out] pool  Pointer to pool context.
 * @param[in]     idx   Slot index previously allocated for DMA.
 * @return CAM_OK on success, or an error status code on invalid state or index.
 */
cam_status_t cam_frame_pool_abort_dma(cam_frame_pool_t *pool, uint8_t idx);

/**
 * @brief  Dequeue the oldest READY frame for consumer processing (READY -> IN_USE).
 * @param[in,out] pool       Pointer to pool context.
 * @param[out]    out_frame  Destination pointer for the acquired frame descriptor.
 * @return CAM_OK on success, or CAM_ERR_EMPTY if no READY frame is available.
 */
cam_status_t cam_frame_pool_acquire_ready(cam_frame_pool_t *pool,
                                          cam_frame_t *out_frame);

/**
 * @brief  Return a previously acquired frame to the pool (IN_USE -> FREE).
 * @param[in,out] pool   Pointer to pool context.
 * @param[in]     frame  Pointer to the frame descriptor to release.
 * @return CAM_OK on success, or an error status code on invalid state, pointer, or index.
 */
cam_status_t cam_frame_pool_release(cam_frame_pool_t *pool,
                                    const cam_frame_t *frame);

/**
 * @brief  Retrieve the raw buffer pointer associated with a slot index.
 * @param[in] pool  Pointer to pool context.
 * @param[in] idx   Slot index.
 * @return Buffer base pointer, or NULL on invalid context or out-of-range index.
 */
uint8_t *cam_frame_pool_get_ptr(const cam_frame_pool_t *pool, uint8_t idx);

/**
 * @brief  Return the current number of frames queued in the READY FIFO.
 * @param[in] pool  Pointer to pool context.
 * @return READY frame count, or 0 if uninitialized or NULL.
 */
uint8_t cam_frame_pool_ready_count(const cam_frame_pool_t *pool);

/**
 * @brief  Count slots currently in the specified lifecycle state (for diagnostics and unit tests).
 * @param[in] pool   Pointer to pool context.
 * @param[in] state  Target slot state.
 * @return Number of slots in the given state, or 0 if uninitialized or NULL.
 */
uint8_t cam_frame_pool_count_in_state(const cam_frame_pool_t *pool,
                                      cam_buf_state_t state);

/**
 * @brief  Return the total number of READY frames evicted via cam_frame_pool_reclaim_oldest_ready().
 * @param[in] pool  Pointer to pool context.
 * @return Evicted frame count, or 0 if uninitialized or NULL.
 */
uint32_t cam_frame_pool_get_dropped(const cam_frame_pool_t *pool);

#ifdef __cplusplus
}
#endif

#endif /* CAM_FRAME_POOL_H */