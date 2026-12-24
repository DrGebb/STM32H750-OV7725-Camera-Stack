/**
 * @file    cam_frame_pool.c
 * @brief   Implementation of the zero-copy frame buffer pool.
 */

#include "cam_frame_pool.h"
#include <string.h>

/**
 * @brief  Check whether an integer value is a non-zero power of two.
 * @param[in] val  Value to test.
 * @return true if val is a non-zero power of two, false otherwise.
 */
static bool is_power_of_two(uint32_t val)
{
    return (val != 0u) && ((val & (val - 1u)) == 0u);
}

/**
 * @brief  Enter the pool critical section if OSAL lock callbacks are configured.
 * @param[in] pool  Pointer to pool context.
 * @return Saved critical-section state token, or 0 if locking is disabled.
 */
static uint32_t pool_lock(const cam_frame_pool_t *pool)
{
    if ((pool->osal != NULL) &&
        (pool->osal->crit_enter != NULL) &&
        (pool->osal->crit_exit != NULL)) {
        return pool->osal->crit_enter(pool->osal->ctx);
    }
    return 0u;
}

/**
 * @brief Exit the pool critical section if OSAL lock callbacks are configured.
 * @param[in] pool   Pointer to pool context.
 * @param[in] state  State token returned by pool_lock().
 */
static void pool_unlock(const cam_frame_pool_t *pool, uint32_t state)
{
    if ((pool->osal != NULL) &&
        (pool->osal->crit_enter != NULL) &&
        (pool->osal->crit_exit != NULL)) {
        pool->osal->crit_exit(pool->osal->ctx, state);
    }
}

/**
 * @brief  Determine whether two equal-sized memory regions overlap.
 * @param[in] a     Base pointer of the first buffer.
 * @param[in] b     Base pointer of the second buffer.
 * @param[in] size  Size of each buffer in bytes.
 * @return true if the address ranges overlap, false otherwise.
 */
static bool buffers_overlap(const uint8_t *a, const uint8_t *b, uint32_t size)
{
    uintptr_t a_start = (uintptr_t)a;
    uintptr_t b_start = (uintptr_t)b;
    uintptr_t a_end   = a_start + (uintptr_t)size;
    uintptr_t b_end   = b_start + (uintptr_t)size;

    return (a_start < b_end) && (b_start < a_end);
}

/**
 * @brief  Compute the next circular queue index with wraparound.
 * @param[in] idx    Current queue index.
 * @param[in] count  Total number of queue entries.
 * @return Incremented index wrapped to [0, count - 1].
 */
static uint8_t queue_next_idx(uint8_t idx, uint8_t count)
{
    uint8_t next = (uint8_t)(idx + 1u);
    return (next >= count) ? 0u : next;
}

/**
 * @brief  Remove and return the oldest slot index from the READY FIFO (caller holds lock).
 * @param[in,out] pool  Pointer to pool context.
 * @return Dequeued slot index.
 */
static uint8_t queue_pop_locked(cam_frame_pool_t *pool)
{
    uint8_t idx = pool->ready_q[pool->q_head];
    pool->q_head = queue_next_idx(pool->q_head, pool->count);
    pool->q_count--;
    return idx;
}

/**
 * @brief Append a slot index to the tail of the READY FIFO (caller holds lock).
 * @param[in,out] pool  Pointer to pool context.
 * @param[in]     idx   Slot index to enqueue.
 */
static void queue_push_locked(cam_frame_pool_t *pool, uint8_t idx)
{
    pool->ready_q[pool->q_tail] = idx;
    pool->q_tail = queue_next_idx(pool->q_tail, pool->count);
    pool->q_count++;
}

/**
 * @brief  Initialize the pool over an array of caller-allocated buffers.
 * @param[out] pool            Pointer to pool context.
 * @param[in]  bufs            Array of buffer pointers (non-NULL, distinct, and non-overlapping).
 * @param[in]  count           Number of buffers (1..CAM_POOL_MAX_BUFFERS).
 * @param[in]  buf_capacity    Capacity of each buffer in bytes (> 0).
 * @param[in]  required_align  Required power-of-two alignment (0 disables alignment checks).
 * @param[in]  osal            Optional OSAL critical-section interface (or NULL).
 * @return CAM_OK on success, or an error status code on invalid arguments or alignment failure.
 */
cam_status_t cam_frame_pool_init(cam_frame_pool_t *pool,
                                 uint8_t *const *bufs,
                                 uint8_t count,
                                 uint32_t buf_capacity,
                                 uint32_t required_align,
                                 const cam_osal_ops_t *osal)
{
    if ((pool == NULL) || (bufs == NULL)) {
        return CAM_ERR_INVALID_ARG;
    }

    (void)memset(pool, 0, sizeof(*pool));

    if ((count == 0u) || (count > CAM_POOL_MAX_BUFFERS) || (buf_capacity == 0u)) {
        return CAM_ERR_INVALID_ARG;
    }

    if (required_align != 0u) {
        if (!is_power_of_two(required_align)) {
            return CAM_ERR_INVALID_ARG;
        }
        if (!cam_is_aligned((uintptr_t)buf_capacity, required_align)) {
            return CAM_ERR_ALIGNMENT;
        }
    }

    for (uint8_t i = 0u; i < count; i++) {
        uintptr_t addr = (uintptr_t)bufs[i];

        if (bufs[i] == NULL) {
            return CAM_ERR_INVALID_ARG;
        }
        if (buf_capacity > (UINTPTR_MAX - addr)) {
            return CAM_ERR_INVALID_ARG;
        }
        if ((required_align != 0u) && !cam_is_aligned(addr, required_align)) {
            return CAM_ERR_ALIGNMENT;
        }
        for (uint8_t j = 0u; j < i; j++) {
            if (buffers_overlap(bufs[i], bufs[j], buf_capacity)) {
                return CAM_ERR_INVALID_ARG;
            }
        }
        pool->slots[i].data  = bufs[i];
        pool->slots[i].state = CAM_BUF_STATE_FREE;
    }

    pool->count         = count;
    pool->capacity      = buf_capacity;
    pool->osal          = osal;
    pool->q_head        = 0u;
    pool->q_tail        = 0u;
    pool->q_count       = 0u;
    pool->dropped_count = 0u;
    pool->initialized   = true;

    return CAM_OK;
}

/**
 * @brief  Reset all slots to FREE, clear the READY FIFO, and zero the drop counter.
 * @param[in,out] pool  Pointer to pool context.
 * @return CAM_OK on success, or CAM_ERR_INVALID_STATE if uninitialized.
 */
cam_status_t cam_frame_pool_reset(cam_frame_pool_t *pool)
{
    if ((pool == NULL) || !pool->initialized) {
        return CAM_ERR_INVALID_STATE;
    }

    uint32_t key = pool_lock(pool);

    for (uint8_t i = 0u; i < pool->count; i++) {
        pool->slots[i].state = CAM_BUF_STATE_FREE;
        (void)memset(&pool->slots[i].meta, 0, sizeof(pool->slots[i].meta));
        pool->ready_q[i] = 0u;
    }
    pool->q_head        = 0u;
    pool->q_tail        = 0u;
    pool->q_count       = 0u;
    pool->dropped_count = 0u;

    pool_unlock(pool, key);
    return CAM_OK;
}

/**
 * @brief  Reserve a FREE slot for DMA reception (FREE -> DMA).
 * @param[in,out] pool     Pointer to pool context.
 * @param[out]    out_idx  Destination pointer for the allocated slot index.
 * @param[out]    out_ptr  Optional destination pointer for the buffer base address.
 * @return CAM_OK on success, CAM_ERR_NO_MEM if exhausted, or an error status code.
 */
cam_status_t cam_frame_pool_alloc_for_dma(cam_frame_pool_t *pool,
                                          uint8_t *out_idx,
                                          uint8_t **out_ptr)
{
    if ((pool == NULL) || !pool->initialized) {
        return CAM_ERR_INVALID_STATE;
    }
    if (out_idx == NULL) {
        return CAM_ERR_INVALID_ARG;
    }

    uint32_t key = pool_lock(pool);

    for (uint8_t i = 0u; i < pool->count; i++) {
        if (pool->slots[i].state == CAM_BUF_STATE_FREE) {
            pool->slots[i].state = CAM_BUF_STATE_DMA;
            (void)memset(&pool->slots[i].meta, 0, sizeof(pool->slots[i].meta));
            *out_idx = i;
            if (out_ptr != NULL) {
                *out_ptr = pool->slots[i].data;
            }
            pool_unlock(pool, key);
            return CAM_OK;
        }
    }

    pool_unlock(pool, key);
    return CAM_ERR_NO_MEM;
}

/**
 * @brief  Evict the oldest READY frame (READY -> FREE) and increment dropped_count.
 * @param[in,out] pool     Pointer to pool context.
 * @param[out]    out_idx  Optional destination pointer for the reclaimed slot index.
 * @return CAM_OK on success, CAM_ERR_EMPTY if the FIFO is empty, or CAM_ERR_INVALID_STATE.
 */
cam_status_t cam_frame_pool_reclaim_oldest_ready(cam_frame_pool_t *pool,
                                                 uint8_t *out_idx)
{
    if ((pool == NULL) || !pool->initialized) {
        return CAM_ERR_INVALID_STATE;
    }

    uint32_t key = pool_lock(pool);

    if (pool->q_count == 0u) {
        pool_unlock(pool, key);
        return CAM_ERR_EMPTY;
    }

    uint8_t idx = queue_pop_locked(pool);
    if ((idx >= pool->count) || (pool->slots[idx].state != CAM_BUF_STATE_READY)) {
        pool_unlock(pool, key);
        return CAM_ERR_INVALID_STATE;
    }

    pool->slots[idx].state = CAM_BUF_STATE_FREE;
    (void)memset(&pool->slots[idx].meta, 0, sizeof(pool->slots[idx].meta));
    pool->dropped_count++;

    if (out_idx != NULL) {
        *out_idx = idx;
    }

    pool_unlock(pool, key);
    return CAM_OK;
}

/**
 * @brief  Commit a completed DMA buffer and enqueue it into the READY FIFO (DMA -> READY).
 * @param[in,out] pool  Pointer to pool context.
 * @param[in]     idx   Slot index in DMA state.
 * @param[in]     meta  Pointer to completed frame metadata.
 * @return CAM_OK on success, or an error status code on invalid arguments or state.
 */
cam_status_t cam_frame_pool_commit_dma(cam_frame_pool_t *pool,
                                       uint8_t idx,
                                       const cam_frame_meta_t *meta)
{
    if ((pool == NULL) || !pool->initialized) {
        return CAM_ERR_INVALID_STATE;
    }
    if ((meta == NULL) || (idx >= pool->count) || (meta->bytes_valid > pool->capacity)) {
        return CAM_ERR_INVALID_ARG;
    }

    uint32_t key = pool_lock(pool);

    if ((pool->slots[idx].state != CAM_BUF_STATE_DMA) || (pool->q_count >= pool->count)) {
        pool_unlock(pool, key);
        return CAM_ERR_INVALID_STATE;
    }

    pool->slots[idx].meta  = *meta;
    pool->slots[idx].state = CAM_BUF_STATE_READY;
    queue_push_locked(pool, idx);

    pool_unlock(pool, key);
    return CAM_OK;
}

/**
 * @brief  Abort capture on a DMA-reserved slot and return it to FREE (DMA -> FREE).
 * @param[in,out] pool  Pointer to pool context.
 * @param[in]     idx   Slot index in DMA state.
 * @return CAM_OK on success, or an error status code on invalid index or state.
 */
cam_status_t cam_frame_pool_abort_dma(cam_frame_pool_t *pool, uint8_t idx)
{
    if ((pool == NULL) || !pool->initialized) {
        return CAM_ERR_INVALID_STATE;
    }
    if (idx >= pool->count) {
        return CAM_ERR_INVALID_ARG;
    }

    uint32_t key = pool_lock(pool);

    if (pool->slots[idx].state != CAM_BUF_STATE_DMA) {
        pool_unlock(pool, key);
        return CAM_ERR_INVALID_STATE;
    }

    pool->slots[idx].state = CAM_BUF_STATE_FREE;
    (void)memset(&pool->slots[idx].meta, 0, sizeof(pool->slots[idx].meta));

    pool_unlock(pool, key);
    return CAM_OK;
}

/**
 * @brief  Dequeue the oldest READY frame for consumer access (READY -> IN_USE).
 * @param[in,out] pool       Pointer to pool context.
 * @param[out]    out_frame  Destination pointer for the frame descriptor.
 * @return CAM_OK on success, CAM_ERR_EMPTY if no READY frame exists, or an error status code.
 */
cam_status_t cam_frame_pool_acquire_ready(cam_frame_pool_t *pool,
                                          cam_frame_t *out_frame)
{
    if ((pool == NULL) || !pool->initialized) {
        return CAM_ERR_INVALID_STATE;
    }
    if (out_frame == NULL) {
        return CAM_ERR_INVALID_ARG;
    }

    uint32_t key = pool_lock(pool);

    if (pool->q_count == 0u) {
        pool_unlock(pool, key);
        return CAM_ERR_EMPTY;
    }

    uint8_t idx = queue_pop_locked(pool);
    if ((idx >= pool->count) || (pool->slots[idx].state != CAM_BUF_STATE_READY)) {
        pool_unlock(pool, key);
        return CAM_ERR_INVALID_STATE;
    }

    cam_buf_slot_t *slot = &pool->slots[idx];
    slot->state = CAM_BUF_STATE_IN_USE;

    out_frame->data         = slot->data;
    out_frame->capacity     = pool->capacity;
    out_frame->bytes_valid  = slot->meta.bytes_valid;
    out_frame->width        = slot->meta.width;
    out_frame->height       = slot->meta.height;
    out_frame->stride_bytes = slot->meta.stride_bytes;
    out_frame->format       = slot->meta.format;
    out_frame->frame_id     = slot->meta.frame_id;
    out_frame->timestamp_ms = slot->meta.timestamp_ms;
    out_frame->flags        = slot->meta.flags;
    out_frame->pool_index   = idx;

    pool_unlock(pool, key);
    return CAM_OK;
}

/**
 * @brief  Return an acquired frame buffer back to the pool (IN_USE -> FREE).
 * @param[in,out] pool   Pointer to pool context.
 * @param[in]     frame  Pointer to the frame descriptor to release.
 * @return CAM_OK on success, or an error status code on invalid arguments or state.
 */
cam_status_t cam_frame_pool_release(cam_frame_pool_t *pool,
                                    const cam_frame_t *frame)
{
    if ((pool == NULL) || !pool->initialized) {
        return CAM_ERR_INVALID_STATE;
    }
    if ((frame == NULL) || (frame->pool_index >= pool->count)) {
        return CAM_ERR_INVALID_ARG;
    }

    uint32_t key = pool_lock(pool);

    cam_buf_slot_t *slot = &pool->slots[frame->pool_index];
    if ((slot->state != CAM_BUF_STATE_IN_USE) || (slot->data != frame->data)) {
        pool_unlock(pool, key);
        return CAM_ERR_INVALID_STATE;
    }

    slot->state = CAM_BUF_STATE_FREE;
    (void)memset(&slot->meta, 0, sizeof(slot->meta));

    pool_unlock(pool, key);
    return CAM_OK;
}

/**
 * @brief  Retrieve the raw buffer base address associated with a slot index.
 * @param[in] pool  Pointer to pool context.
 * @param[in] idx   Slot index.
 * @return Buffer pointer, or NULL on invalid context or out-of-range index.
 */
uint8_t *cam_frame_pool_get_ptr(const cam_frame_pool_t *pool, uint8_t idx)
{
    if ((pool == NULL) || !pool->initialized || (idx >= pool->count)) {
        return NULL;
    }
    return pool->slots[idx].data;
}

/**
 * @brief  Return the current number of frames queued in the READY FIFO.
 * @param[in] pool  Pointer to pool context.
 * @return READY frame count, or 0 if uninitialized or NULL.
 */
uint8_t cam_frame_pool_ready_count(const cam_frame_pool_t *pool)
{
    if ((pool == NULL) || !pool->initialized) {
        return 0u;
    }

    uint32_t key = pool_lock(pool);
    uint8_t cnt  = pool->q_count;
    pool_unlock(pool, key);

    return cnt;
}

/**
 * @brief  Count slots currently residing in the specified state.
 * @param[in] pool   Pointer to pool context.
 * @param[in] state  Target lifecycle state.
 * @return Matching slot count, or 0 if uninitialized or NULL.
 */
uint8_t cam_frame_pool_count_in_state(const cam_frame_pool_t *pool,
                                      cam_buf_state_t state)
{
    if ((pool == NULL) || !pool->initialized) {
        return 0u;
    }

    uint32_t key = pool_lock(pool);
    uint8_t cnt  = 0u;
    for (uint8_t i = 0u; i < pool->count; i++) {
        if (pool->slots[i].state == state) {
            cnt++;
        }
    }
    pool_unlock(pool, key);

    return cnt;
}

/**
 * @brief  Return the cumulative number of READY frames evicted to accommodate newer frames.
 * @param[in] pool  Pointer to pool context.
 * @return Evicted frame count, or 0 if uninitialized or NULL.
 */
uint32_t cam_frame_pool_get_dropped(const cam_frame_pool_t *pool)
{
    if ((pool == NULL) || !pool->initialized) {
        return 0u;
    }

    uint32_t key = pool_lock(pool);
    uint32_t cnt = pool->dropped_count;
    pool_unlock(pool, key);

    return cnt;
}