/**
 * @file    cam_service.c
 * @brief   Implementation of the zero-copy frame capture orchestrator (ISR to RTOS).
 */

#include "cam_service.h"
#include <string.h>

/** @brief Sentinel indicating no pool slot is currently bound to a DMA slot. */
#define CAM_DMA_IDX_NONE            (0xFFu)
/** @brief Maximum DCMI crop horizontal offset in PIXCLK cycles. */
#define CAM_CROP_MAX_HOFFCNT        (0x3FFFu)   /* HOFFCNT[13:0] */
/** @brief Maximum DCMI crop vertical start line index. */
#define CAM_CROP_MAX_VST            (0x1FFFu)   /* VST[12:0] */
/** @brief Maximum DCMI crop capture width in PIXCLK cycles. */
#define CAM_CROP_MAX_CAPCNT         (0x4000u)   /* CAPCNT[13:0] + 1 */
/** @brief Maximum DCMI crop vertical line count. */
#define CAM_CROP_MAX_VLINE          (0x4000u)   /* VLINE[13:0] + 1 */

/* -------------------------------------------------------------------------- */
/* Internal synchronization helpers                                           */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Enter the service critical section if OSAL lock callbacks are provided.
 * @param[in] svc  Pointer to service context.
 * @return Saved critical-section state token, or 0 if locking is disabled.
 */
static uint32_t svc_lock(const cam_service_t *svc)
{
    if ((svc->osal != NULL) &&
        (svc->osal->crit_enter != NULL) &&
        (svc->osal->crit_exit != NULL)) {
        return svc->osal->crit_enter(svc->osal->ctx);
    }
    return 0u;
}

/**
 * @brief Exit the service critical section if OSAL lock callbacks are provided.
 * @param[in] svc  Pointer to service context.
 * @param[in] key  State token returned by svc_lock().
 */
static void svc_unlock(const cam_service_t *svc, uint32_t key)
{
    if ((svc->osal != NULL) &&
        (svc->osal->crit_enter != NULL) &&
        (svc->osal->crit_exit != NULL)) {
        svc->osal->crit_exit(svc->osal->ctx, key);
    }
}

/**
 * @brief  Query the monotonic millisecond tick counter from OSAL.
 * @param[in] svc  Pointer to service context.
 * @return Current tick in milliseconds, or 0 if get_tick_ms is unavailable.
 */
static uint32_t svc_get_tick_ms(const cam_service_t *svc)
{
    if ((svc->osal != NULL) && (svc->osal->get_tick_ms != NULL)) {
        return svc->osal->get_tick_ms(svc->osal->ctx);
    }
    return 0u;
}

/**
 * @brief Signal event flags from ISR context if OSAL event signaling is available.
 * @param[in] svc    Pointer to service context.
 * @param[in] flags  Bitmask of CAM_EVT_* flags to set.
 */
static void svc_signal_isr(const cam_service_t *svc, uint32_t flags)
{
    if ((svc->osal != NULL) && (svc->osal->event_set_from_isr != NULL)) {
        (void)svc->osal->event_set_from_isr(svc->osal->ctx, flags);
    }
}

/**
 * @brief Clear event flags if OSAL event clearing is available.
 * @param[in] svc    Pointer to service context.
 * @param[in] flags  Bitmask of CAM_EVT_* flags to clear.
 */
static void svc_clear_events(const cam_service_t *svc, uint32_t flags)
{
    if ((svc->osal != NULL) && (svc->osal->event_clear != NULL)) {
        svc->osal->event_clear(svc->osal->ctx, flags);
    }
}

/**
 * @brief Abort all active DMA-reserved pool slots and clear dma_active (caller holds lock).
 * @param[in,out] svc  Pointer to service context.
 */
static void svc_abort_active_slots_locked(cam_service_t *svc)
{
    for (uint8_t s = 0u; s < 2u; s++) {
        uint8_t idx = svc->dma_pool_idx[s];
        if (idx != CAM_DMA_IDX_NONE) {
            (void)cam_frame_pool_abort_dma(&svc->pool, idx);
            svc->dma_pool_idx[s] = CAM_DMA_IDX_NONE;
        }
    }
    svc->dma_active = false;
}

/**
 * @brief Populate frame metadata from the active service configuration and tick counter.
 * @param[in]  svc   Pointer to service context.
 * @param[out] meta  Destination metadata structure.
 */
static void svc_fill_meta(const cam_service_t *svc, cam_frame_meta_t *meta)
{
    meta->bytes_valid  = svc->frame_bytes;
    meta->width        = svc->out_width;
    meta->height       = svc->out_height;
    meta->stride_bytes = svc->out_stride;
    meta->format       = svc->cfg.pixfmt;
    meta->frame_id     = svc->next_frame_id;
    meta->timestamp_ms = svc_get_tick_ms(svc);
    meta->flags        = svc->cfg.crop.enabled ? CAM_FRAME_FLAG_CROPPED
                                               : CAM_FRAME_FLAG_NONE;
}

/**
 * @brief  Allocate pool slot(s) and arm single-buffer or double-buffer DMA capture (caller holds lock).
 * @param[in,out] svc  Pointer to service context.
 * @return CAM_OK on success, or an error status code on allocation or capture start failure.
 */
static cam_status_t svc_arm_capture_locked(cam_service_t *svc)
{
    if (svc->use_double_buf) {
        uint8_t idx0 = 0u;
        uint8_t idx1 = 0u;
        uint8_t *ptr0 = NULL;
        uint8_t *ptr1 = NULL;

        cam_status_t st = cam_frame_pool_alloc_for_dma(&svc->pool, &idx0, &ptr0);
        if (st != CAM_OK) {
            return st;
        }
        st = cam_frame_pool_alloc_for_dma(&svc->pool, &idx1, &ptr1);
        if (st != CAM_OK) {
            (void)cam_frame_pool_abort_dma(&svc->pool, idx0);
            return st;
        }

        svc->dma_pool_idx[0] = idx0;
        svc->dma_pool_idx[1] = idx1;
        svc->dma_active      = true;

        st = svc->capture->start_double(svc->capture->ctx, ptr0, ptr1, svc->frame_bytes);
        if (st != CAM_OK) {
            svc_abort_active_slots_locked(svc);
        }
        return st;
    } else {
        uint8_t idx0 = 0u;
        uint8_t *ptr0 = NULL;

        cam_status_t st = cam_frame_pool_alloc_for_dma(&svc->pool, &idx0, &ptr0);
        if (st != CAM_OK) {
            return st;
        }

        svc->dma_pool_idx[0] = idx0;
        svc->dma_pool_idx[1] = CAM_DMA_IDX_NONE;
        svc->dma_active      = true;

        st = svc->capture->start_single(svc->capture->ctx, ptr0, svc->frame_bytes);
        if (st != CAM_OK) {
            svc_abort_active_slots_locked(svc);
        }
        return st;
    }
}

/**
 * @brief  Map a CAM_EVT_* error bitmask to the highest-priority cam_status_t code.
 * @param[in] err_flags  Bitmask of error event flags.
 * @return Corresponding cam_status_t error code, or CAM_OK if no error bit is set.
 */
static cam_status_t svc_err_from_flags(uint32_t err_flags)
{
    if ((err_flags & CAM_EVT_OVERRUN) != 0u) {
        return CAM_ERR_OVERRUN;
    }
    if ((err_flags & CAM_EVT_DMA_ERR) != 0u) {
        return CAM_ERR_DMA;
    }
    if ((err_flags & CAM_EVT_SYNC_ERR) != 0u) {
        return CAM_ERR_SYNC;
    }
    return CAM_OK;
}

/**
 * @brief  Consume pending ISR error flags, stop capture, abort DMA slots, and rearm if continuous.
 * @param[in,out] svc  Pointer to service context.
 * @return Mapped error status code if an error was pending, or CAM_OK otherwise.
 */
static cam_status_t svc_handle_pending_errors(cam_service_t *svc)
{
    uint32_t key = svc_lock(svc);
    uint32_t err_flags = svc->pending_err_flags;
    svc->pending_err_flags = 0u;
    bool need_restart = (err_flags != 0u) &&
                        svc->running &&
                        !svc->dma_active &&
                        (svc->cfg.mode == CAM_MODE_CONTINUOUS);
    svc_unlock(svc, key);

    if (err_flags == 0u) {
        return CAM_OK;
    }

    if (svc->capture->stop != NULL) {
        (void)svc->capture->stop(svc->capture->ctx);
    }

    key = svc_lock(svc);
    svc_abort_active_slots_locked(svc);
    if (need_restart && svc->running) {
        (void)svc_arm_capture_locked(svc);
    }
    svc_unlock(svc, key);

    return svc_err_from_flags(err_flags);
}


/**
 * @brief Stop and rearm single-buffer continuous capture after a frame wait timeout.
 * @param[in,out] svc  Pointer to service context.
 */
static void svc_recover_on_timeout(cam_service_t *svc)
{
    uint32_t key = svc_lock(svc);
    bool should_rearm = svc->running &&
                        !svc->use_double_buf &&
                        (svc->cfg.mode == CAM_MODE_CONTINUOUS) &&
                        (svc->capture->stop != NULL);
    svc_unlock(svc, key);

    if (!should_rearm) {
        return;
    }

    (void)svc->capture->stop(svc->capture->ctx);

    key = svc_lock(svc);
    svc_abort_active_slots_locked(svc);
    svc->stats.sync_errors++;
    if (svc->running) {
        (void)svc_arm_capture_locked(svc);
    }
    svc_unlock(svc, key);
}
/* -------------------------------------------------------------------------- */
/* Capture port interrupt callback (DCMI/DMA)                                 */
/* -------------------------------------------------------------------------- */

/**
 * @brief Handle frame-completion and error interrupts reported by the capture port.
 * @param[in,out] cb_ctx    Pointer to cam_service_t context.
 * @param[in]     evt_mask  Bitmask of CAM_EVT_* flags.
 * @param[in]     buf_slot  Completed DMA slot index (0/1 for DBM) or CAM_BUF_SLOT_UNKNOWN.
 * @param[in]     bytes_rx  Received byte count reported by the port (unused).
 */
static void cam_service_isr_cb(void *cb_ctx,
                               uint32_t evt_mask,
                               uint32_t buf_slot,
                               uint32_t bytes_rx)
{
    cam_service_t *svc = (cam_service_t *)cb_ctx;
    (void)bytes_rx;

    if ((svc == NULL) || !svc->initialized) {
        return;
    }

    uint32_t key = svc_lock(svc);

    if (!svc->running) {
        svc_unlock(svc, key);
        return;
    }

    if ((evt_mask & CAM_EVT_ANY_ERR) != 0u) {
        if ((evt_mask & CAM_EVT_OVERRUN) != 0u) {
            svc->stats.overruns++;
        }
        if ((evt_mask & CAM_EVT_SYNC_ERR) != 0u) {
            svc->stats.sync_errors++;
        }
        if ((evt_mask & CAM_EVT_DMA_ERR) != 0u) {
            svc->stats.dma_errors++;
        }

        svc_abort_active_slots_locked(svc);
        svc->pending_err_flags |= (evt_mask & CAM_EVT_ANY_ERR);

        if (svc->cfg.mode == CAM_MODE_SNAPSHOT) {
            svc->running = false;
        }

        svc_unlock(svc, key);
        svc_signal_isr(svc, evt_mask & CAM_EVT_ANY_ERR);
        return;
    }

    if ((evt_mask & CAM_EVT_FRAME_DONE) == 0u) {
        svc_unlock(svc, key);
        return;
    }

    if (svc->use_double_buf) {
        if (buf_slot > 1u) {
            svc->stats.dma_errors++;
            svc->pending_err_flags |= CAM_EVT_DMA_ERR;
            svc_abort_active_slots_locked(svc);
            svc_unlock(svc, key);
            svc_signal_isr(svc, CAM_EVT_DMA_ERR);
            return;
        }

        uint8_t slot     = (uint8_t)buf_slot;
        uint8_t done_idx = svc->dma_pool_idx[slot];
        if (done_idx == CAM_DMA_IDX_NONE) {
            svc_unlock(svc, key);
            return;
        }

        cam_frame_meta_t meta;
        svc_fill_meta(svc, &meta);
        svc->dma_pool_idx[slot] = CAM_DMA_IDX_NONE;

        if (cam_frame_pool_commit_dma(&svc->pool, done_idx, &meta) == CAM_OK) {
            svc->stats.frames_captured++;
            svc->next_frame_id++;
        } else {
            (void)cam_frame_pool_abort_dma(&svc->pool, done_idx);
        }

        /* Allocate a free buffer to replace the completed DBM slot. */
        uint8_t  next_idx = 0u;
        uint8_t *next_ptr = NULL;
        cam_status_t st = cam_frame_pool_alloc_for_dma(&svc->pool, &next_idx, &next_ptr);
        if ((st == CAM_ERR_NO_MEM) && svc->drop_oldest_on_full) {
            if (cam_frame_pool_reclaim_oldest_ready(&svc->pool, NULL) == CAM_OK) {
                svc->stats.frames_dropped++;
                st = cam_frame_pool_alloc_for_dma(&svc->pool, &next_idx, &next_ptr);
            }
        }

        if (st == CAM_OK) {
            svc->dma_pool_idx[slot] = next_idx;
            if (svc->capture->set_next_buf(svc->capture->ctx, slot, next_ptr) != CAM_OK) {
                svc->stats.dma_errors++;
                svc->pending_err_flags |= CAM_EVT_DMA_ERR;
                svc_abort_active_slots_locked(svc);
                svc_unlock(svc, key);
                svc_signal_isr(svc, CAM_EVT_DMA_ERR);
                return;
            }
        } else {
            /* Consumer holds the remaining buffers; stop DMA without overwriting READY/IN_USE
             * slots. Capture restarts in cam_service_release_frame(). */
            if (svc->capture->stop != NULL) {
                (void)svc->capture->stop(svc->capture->ctx);
            }
            svc_abort_active_slots_locked(svc);
        }
    } else {
        uint8_t done_idx = svc->dma_pool_idx[0];
        svc->dma_pool_idx[0] = CAM_DMA_IDX_NONE;
        svc->dma_active      = false;

        if (done_idx == CAM_DMA_IDX_NONE) {
            svc_unlock(svc, key);
            return;
        }

        cam_frame_meta_t meta;
        svc_fill_meta(svc, &meta);

        if (cam_frame_pool_commit_dma(&svc->pool, done_idx, &meta) == CAM_OK) {
            svc->stats.frames_captured++;
            svc->next_frame_id++;
        } else {
            (void)cam_frame_pool_abort_dma(&svc->pool, done_idx);
        }

        if (svc->cfg.mode == CAM_MODE_SNAPSHOT) {
            svc->running = false;
        } else {
            uint8_t  next_idx = 0u;
            uint8_t *next_ptr = NULL;
            cam_status_t st = cam_frame_pool_alloc_for_dma(&svc->pool, &next_idx, &next_ptr);

            /* With 1-2 buffers, evict the oldest READY frame only when >= 2 are ready
             * to avoid leaving the consumer with zero available frames. */
            if ((st == CAM_ERR_NO_MEM) &&
                svc->drop_oldest_on_full &&
                (cam_frame_pool_ready_count(&svc->pool) >= 2u)) {
                if (cam_frame_pool_reclaim_oldest_ready(&svc->pool, NULL) == CAM_OK) {
                    svc->stats.frames_dropped++;
                    st = cam_frame_pool_alloc_for_dma(&svc->pool, &next_idx, &next_ptr);
                }
            }

            if (st == CAM_OK) {
                svc->dma_pool_idx[0] = next_idx;
                svc->dma_active      = true;
                if (svc->capture->start_single(svc->capture->ctx, next_ptr, svc->frame_bytes) != CAM_OK) {
                    svc->stats.dma_errors++;
                    svc->pending_err_flags |= CAM_EVT_DMA_ERR;
                    svc_abort_active_slots_locked(svc);
                    svc_unlock(svc, key);
                    svc_signal_isr(svc, CAM_EVT_DMA_ERR);
                    return;
                }
            }
        }
    }

    svc_unlock(svc, key);
    svc_signal_isr(svc, CAM_EVT_FRAME_DONE);
}

/* -------------------------------------------------------------------------- */
/* Public API                                                                 */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Initialize the service, buffer pool, capture port, and sensor (probe and reset).
 * @param[out] svc     Pointer to service context.
 * @param[in]  params  Pointer to initialization parameters.
 * @return CAM_OK on success, or an error status code on failure.
 */
cam_status_t cam_service_init(cam_service_t *svc, const cam_service_params_t *params)
{
    if ((svc == NULL) || (params == NULL) ||
        (params->sensor == NULL) || (params->capture == NULL)) {
        return CAM_ERR_INVALID_ARG;
    }

    if ((params->sensor->probe == NULL) ||
        (params->sensor->reset == NULL) ||
        (params->sensor->apply_config == NULL)) {
        return CAM_ERR_INVALID_ARG;
    }

    if ((params->capture->init == NULL) ||
        (params->capture->configure == NULL) ||
        (params->capture->start_single == NULL) ||
        (params->capture->stop == NULL)) {
        return CAM_ERR_INVALID_ARG;
    }

    (void)memset(svc, 0, sizeof(*svc));
    svc->dma_pool_idx[0] = CAM_DMA_IDX_NONE;
    svc->dma_pool_idx[1] = CAM_DMA_IDX_NONE;

    uint32_t align = params->buffer_align;
    if ((align == 0u) && (params->capture->invalidate_dcache != NULL)) {
        align = CAM_CACHE_LINE_BYTES;
    }

    cam_status_t st = cam_frame_pool_init(&svc->pool,
                                          params->buffers,
                                          params->buffer_count,
                                          params->buffer_capacity,
                                          align,
                                          params->osal);
    if (st != CAM_OK) {
        return st;
    }

    svc->sensor              = params->sensor;
    svc->capture             = params->capture;
    svc->osal                = params->osal;
    svc->drop_oldest_on_full = params->drop_oldest_on_full;

    st = svc->capture->init(svc->capture->ctx, cam_service_isr_cb, svc);
    if (st != CAM_OK) {
        return st;
    }

    st = svc->sensor->probe(svc->sensor->ctx, &svc->manuf_id, &svc->dev_id);
    if (st != CAM_OK) {
        svc->stats.bus_errors++;
        if (svc->capture->deinit != NULL) {
            (void)svc->capture->deinit(svc->capture->ctx);
        }
        return st;
    }

    st = svc->sensor->reset(svc->sensor->ctx);
    if (st != CAM_OK) {
        svc->stats.bus_errors++;
        if (svc->capture->deinit != NULL) {
            (void)svc->capture->deinit(svc->capture->ctx);
        }
        return st;
    }

    svc->initialized = true;
    return CAM_OK;
}

/**
 * @brief  Stop capture if active, deinitialize the capture port, and place sensor in standby.
 * @param[in,out] svc  Pointer to service context.
 * @return CAM_OK on success, or an error status code on failure.
 */
cam_status_t cam_service_deinit(cam_service_t *svc)
{
    if ((svc == NULL) || !svc->initialized) {
        return CAM_ERR_INVALID_STATE;
    }

    if (svc->running) {
        (void)cam_service_stop(svc);
    }

    cam_status_t st = CAM_OK;
    if (svc->capture->deinit != NULL) {
        st = svc->capture->deinit(svc->capture->ctx);
    }

    if (svc->sensor->set_standby != NULL) {
        (void)svc->sensor->set_standby(svc->sensor->ctx, true);
    }

    svc->initialized = false;
    svc->configured  = false;
    return st;
}

/**
 * @brief  Configure sensor and capture pipeline timing while stopped.
 * @param[in,out] svc  Pointer to service context.
 * @param[in]     cfg  Pointer to requested camera configuration.
 * @return CAM_OK on success, or an error status code on invalid arguments or state.
 */
cam_status_t cam_service_configure(cam_service_t *svc, const cam_config_t *cfg)
{
    if ((svc == NULL) || !svc->initialized) {
        return CAM_ERR_INVALID_STATE;
    }
    if (svc->running) {
        return CAM_ERR_INVALID_STATE;
    }
    if (cfg == NULL) {
        return CAM_ERR_INVALID_ARG;
    }

    uint8_t bpp = cam_pixfmt_bpp(cfg->pixfmt);
    if ((bpp == 0u) || (cfg->width == 0u) || (cfg->height == 0u)) {
        return CAM_ERR_INVALID_ARG;
    }
    if ((cfg->fps_div != CAM_FPS_DIV_1) &&
        (cfg->fps_div != CAM_FPS_DIV_2) &&
        (cfg->fps_div != CAM_FPS_DIV_4)) {
        return CAM_ERR_INVALID_ARG;
    }

    uint16_t out_w = cfg->width;
    uint16_t out_h = cfg->height;
    if (cfg->crop.enabled) {
        if ((cfg->crop.width_px == 0u) || (cfg->crop.height_lines == 0u)) {
            return CAM_ERR_INVALID_ARG;
        }
        if (((uint32_t)cfg->crop.x_offset_px + cfg->crop.width_px > cfg->width) ||
            ((uint32_t)cfg->crop.y_offset_lines + cfg->crop.height_lines > cfg->height)) {
            return CAM_ERR_INVALID_ARG;
        }
        out_w = cfg->crop.width_px;
        out_h = cfg->crop.height_lines;
    }

    uint32_t stride      = (uint32_t)out_w * (uint32_t)bpp;
    uint32_t frame_bytes = stride * (uint32_t)out_h;
    if ((stride > 0xFFFFu) ||
        (frame_bytes == 0u) ||
        ((frame_bytes & 3u) != 0u) ||
        (frame_bytes > CAM_DMA_MAX_BYTES) ||
        (frame_bytes > svc->pool.capacity)) {
        return CAM_ERR_INVALID_ARG;
    }

    cam_sync_cfg_t sync;
    (void)memset(&sync, 0, sizeof(sync));
    cam_status_t st = svc->sensor->apply_config(svc->sensor->ctx, cfg, &sync);
    if (st != CAM_OK) {
        svc->stats.bus_errors++;
        return st;
    }

    if ((sync.bus_width_bits != 8u) &&
        (sync.bus_width_bits != 10u) &&
        (sync.bus_width_bits != 12u) &&
        (sync.bus_width_bits != 14u)) {
        return CAM_ERR_NOT_SUPPORTED;
    }

    uint32_t wire_div    = (sync.bus_width_bits > 8u) ? 2u : 1u;
    uint32_t clks_per_px = ((uint32_t)bpp / wire_div) * (sync.byte_skip_enable ? 2u : 1u);
    if (clks_per_px == 0u) {
        return CAM_ERR_INVALID_ARG;
    }

    cam_capture_cfg_t cap_cfg;
    (void)memset(&cap_cfg, 0, sizeof(cap_cfg));
    cap_cfg.sync        = sync;
    cap_cfg.mode        = cfg->mode;
    cap_cfg.fps_div     = cfg->fps_div;
    cap_cfg.frame_bytes = frame_bytes;
    cap_cfg.jpeg_mode   = false;

    if (cfg->crop.enabled) {
        /* Horizontal offset must be even for YUV422 and GRAY8 to preserve Y/U/V byte phase. */
        if (((cfg->pixfmt == CAM_PIXFMT_YUV422_YUYV) ||
             (cfg->pixfmt == CAM_PIXFMT_YUV422_UYVY) ||
             (cfg->pixfmt == CAM_PIXFMT_GRAY8)) &&
            ((cfg->crop.x_offset_px & 1u) != 0u)) {
            return CAM_ERR_INVALID_ARG;
        }

        uint32_t hoffcnt = (uint32_t)cfg->crop.x_offset_px * clks_per_px;
        uint32_t capcnt  = (uint32_t)out_w * clks_per_px;

        if ((hoffcnt > CAM_CROP_MAX_HOFFCNT) ||
            (cfg->crop.y_offset_lines > CAM_CROP_MAX_VST) ||
            (capcnt > CAM_CROP_MAX_CAPCNT) ||
            (out_h > CAM_CROP_MAX_VLINE) ||
            ((capcnt & 3u) != 0u)) {
            return CAM_ERR_INVALID_ARG;
        }

        cap_cfg.crop_enable  = true;
        cap_cfg.crop_hoffcnt = (uint16_t)hoffcnt;
        cap_cfg.crop_vst     = cfg->crop.y_offset_lines;
        cap_cfg.crop_capcnt  = (uint16_t)capcnt;
        cap_cfg.crop_vline   = out_h;
    }

    st = svc->capture->configure(svc->capture->ctx, &cap_cfg);
    if (st != CAM_OK) {
        return st;
    }

    svc->cfg            = *cfg;
    svc->sync           = sync;
    svc->out_width      = out_w;
    svc->out_height     = out_h;
    svc->out_stride     = (uint16_t)stride;
    svc->frame_bytes    = frame_bytes;
    svc->use_double_buf = (cfg->mode == CAM_MODE_CONTINUOUS) &&
                          (svc->pool.count >= 3u) &&
                          (svc->capture->start_double != NULL) &&
                          (svc->capture->set_next_buf != NULL);
    svc->configured     = true;

    return CAM_OK;
}

/**
 * @brief  Reset the frame pool, clear events, and arm capture according to cfg.mode.
 * @param[in,out] svc  Pointer to service context.
 * @return CAM_OK on success, or an error status code on invalid state or start failure.
 */
cam_status_t cam_service_start(cam_service_t *svc)
{
    if ((svc == NULL) || !svc->initialized || !svc->configured) {
        return CAM_ERR_INVALID_STATE;
    }
    if (svc->running) {
        return CAM_ERR_INVALID_STATE;
    }

    cam_status_t st = cam_frame_pool_reset(&svc->pool);
    if (st != CAM_OK) {
        return st;
    }

    svc_clear_events(svc, CAM_EVT_ALL);

    uint32_t key = svc_lock(svc);
    svc->pending_err_flags = 0u;
    svc->dma_pool_idx[0]   = CAM_DMA_IDX_NONE;
    svc->dma_pool_idx[1]   = CAM_DMA_IDX_NONE;
    svc->running           = true;

    st = svc_arm_capture_locked(svc);
    if (st != CAM_OK) {
        svc->running = false;
    }
    svc_unlock(svc, key);

    return st;
}

/**
 * @brief  Stop hardware capture, abort active DMA slots, and clear pending events.
 * @param[in,out] svc  Pointer to service context.
 * @return CAM_OK on success, or an error status code on invalid state or stop failure.
 */
cam_status_t cam_service_stop(cam_service_t *svc)
{
    if ((svc == NULL) || !svc->initialized) {
        return CAM_ERR_INVALID_STATE;
    }

    uint32_t key = svc_lock(svc);
    svc->running = false;
    svc_unlock(svc, key);

    cam_status_t st = svc->capture->stop(svc->capture->ctx);

    key = svc_lock(svc);
    svc_abort_active_slots_locked(svc);
    svc->pending_err_flags = 0u;
    svc_unlock(svc, key);

    svc_clear_events(svc, CAM_EVT_ALL);
    return st;
}

/**
 * @brief  Acquire the next READY frame (zero-copy) with optional wait timeout and D-cache invalidation.
 * @param[in,out] svc         Pointer to service context.
 * @param[out]    out_frame   Destination frame descriptor.
 * @param[in]     timeout_ms  Wait timeout in milliseconds (0 disables waiting).
 * @return CAM_OK on success, or an error status code on empty queue, timeout, or capture error.
 */
cam_status_t cam_service_acquire_frame(cam_service_t *svc,
                                       cam_frame_t *out_frame,
                                       uint32_t timeout_ms)
{
    if ((svc == NULL) || !svc->initialized) {
        return CAM_ERR_INVALID_STATE;
    }
    if (out_frame == NULL) {
        return CAM_ERR_INVALID_ARG;
    }

    cam_status_t err_st = svc_handle_pending_errors(svc);
    if (err_st != CAM_OK) {
        return err_st;
    }

    cam_status_t st = cam_frame_pool_acquire_ready(&svc->pool, out_frame);
    if (st == CAM_OK) {
        if (svc->capture->invalidate_dcache != NULL) {
            svc->capture->invalidate_dcache(svc->capture->ctx,
                                              out_frame->data,
                                              out_frame->bytes_valid);
        }
        uint32_t key = svc_lock(svc);
        svc->stats.frames_delivered++;
        svc_unlock(svc, key);
        return CAM_OK;
    }

    if ((timeout_ms == 0u) ||
        (svc->osal == NULL) ||
        (svc->osal->event_wait == NULL)) {
        return CAM_ERR_EMPTY;
    }

    uint32_t start_ms = svc_get_tick_ms(svc);
    for (;;) {
        uint32_t elapsed = svc_get_tick_ms(svc) - start_ms;
        if (elapsed >= timeout_ms) {
            svc_recover_on_timeout(svc);
            return CAM_ERR_TIMEOUT;
        }

        uint32_t remain = timeout_ms - elapsed;
        uint32_t got    = 0u;

        st = svc->osal->event_wait(svc->osal->ctx, CAM_EVT_ALL, remain, &got);
        if (st != CAM_OK) {
            if (st == CAM_ERR_TIMEOUT) {
                svc_recover_on_timeout(svc);
            }
            return st;
        }

        err_st = svc_handle_pending_errors(svc);
        if (err_st != CAM_OK) {
            return err_st;
        }

        st = cam_frame_pool_acquire_ready(&svc->pool, out_frame);
        if (st == CAM_OK) {
            if (svc->capture->invalidate_dcache != NULL) {
                svc->capture->invalidate_dcache(svc->capture->ctx,
                                                  out_frame->data,
                                                  out_frame->bytes_valid);
            }
            uint32_t key = svc_lock(svc);
            svc->stats.frames_delivered++;
            svc_unlock(svc, key);
            return CAM_OK;
        }
    }
}

/**
 * @brief  Release an acquired frame back to the pool and rearm continuous DMA if paused.
 * @param[in,out] svc    Pointer to service context.
 * @param[in]     frame  Pointer to frame descriptor to release.
 * @return CAM_OK on success, or an error status code on failure.
 */
cam_status_t cam_service_release_frame(cam_service_t *svc, const cam_frame_t *frame)
{
    if ((svc == NULL) || !svc->initialized) {
        return CAM_ERR_INVALID_STATE;
    }

    cam_status_t st = cam_frame_pool_release(&svc->pool, frame);
    if (st != CAM_OK) {
        return st;
    }

    /* Immediately rearm capture if DMA was paused due to buffer exhaustion. */
    uint32_t key = svc_lock(svc);
    if (svc->running &&
        !svc->dma_active &&
        (svc->cfg.mode == CAM_MODE_CONTINUOUS)) {
        cam_status_t arm_st = svc_arm_capture_locked(svc);
        if (arm_st != CAM_OK) {
            svc->stats.dma_errors++;
            svc->pending_err_flags |= CAM_EVT_DMA_ERR;
        }
    }
    svc_unlock(svc, key);

    return CAM_OK;
}

/**
 * @brief  Update sensor horizontal mirror and vertical flip settings at runtime.
 * @param[in,out] svc      Pointer to service context.
 * @param[in]     hmirror  Horizontal mirror enable state.
 * @param[in]     vflip    Vertical flip enable state.
 * @return CAM_OK on success, or an error status code on unsupported operation or bus error.
 */
cam_status_t cam_service_set_mirror_flip(cam_service_t *svc, bool hmirror, bool vflip)
{
    if ((svc == NULL) || !svc->initialized) {
        return CAM_ERR_INVALID_STATE;
    }
    if (svc->sensor->set_mirror_flip == NULL) {
        return CAM_ERR_NOT_SUPPORTED;
    }

    cam_status_t st = svc->sensor->set_mirror_flip(svc->sensor->ctx, hmirror, vflip);
    if (st == CAM_OK) {
        svc->cfg.hmirror = hmirror;
        svc->cfg.vflip   = vflip;
    } else {
        svc->stats.bus_errors++;
    }
    return st;
}

/**
 * @brief  Enable or disable the sensor test pattern generator at runtime.
 * @param[in,out] svc     Pointer to service context.
 * @param[in]     enable  True to enable the test pattern, false to disable.
 * @return CAM_OK on success, or an error status code on unsupported operation or bus error.
 */
cam_status_t cam_service_set_test_pattern(cam_service_t *svc, bool enable)
{
    if ((svc == NULL) || !svc->initialized) {
        return CAM_ERR_INVALID_STATE;
    }
    if (svc->sensor->set_test_pattern == NULL) {
        return CAM_ERR_NOT_SUPPORTED;
    }

    cam_status_t st = svc->sensor->set_test_pattern(svc->sensor->ctx, enable);
    if (st == CAM_OK) {
        svc->cfg.test_pattern = enable;
    } else {
        svc->stats.bus_errors++;
    }
    return st;
}

/**
 * @brief  Read a consistent snapshot of the capture statistics counters.
 * @param[in]  svc        Pointer to service context.
 * @param[out] out_stats  Destination statistics structure.
 * @return CAM_OK on success, or CAM_ERR_INVALID_ARG on invalid arguments or state.
 */
cam_status_t cam_service_get_stats(const cam_service_t *svc, cam_stats_t *out_stats)
{
    if ((svc == NULL) || !svc->initialized || (out_stats == NULL)) {
        return CAM_ERR_INVALID_ARG;
    }

    uint32_t key = svc_lock(svc);
    *out_stats = svc->stats;
    svc_unlock(svc, key);
    return CAM_OK;
}

/**
 * @brief  Clear all capture statistics counters.
 * @param[in,out] svc  Pointer to service context.
 * @return CAM_OK on success, or CAM_ERR_INVALID_STATE if uninitialized.
 */
cam_status_t cam_service_reset_stats(cam_service_t *svc)
{
    if ((svc == NULL) || !svc->initialized) {
        return CAM_ERR_INVALID_STATE;
    }

    uint32_t key = svc_lock(svc);
    (void)memset(&svc->stats, 0, sizeof(svc->stats));
    svc_unlock(svc, key);
    return CAM_OK;
}

/**
 * @brief  Retrieve the sensor manufacturer and device IDs recorded during initialization.
 * @param[in]  svc           Pointer to service context.
 * @param[out] out_manuf_id  Optional destination pointer for the manufacturer ID.
 * @param[out] out_dev_id    Optional destination pointer for the device ID.
 * @return CAM_OK on success, or CAM_ERR_INVALID_STATE if uninitialized.
 */
cam_status_t cam_service_get_ids(const cam_service_t *svc,
                                 uint16_t *out_manuf_id,
                                 uint16_t *out_dev_id)
{
    if ((svc == NULL) || !svc->initialized) {
        return CAM_ERR_INVALID_STATE;
    }
    if (out_manuf_id != NULL) {
        *out_manuf_id = svc->manuf_id;
    }
    if (out_dev_id != NULL) {
        *out_dev_id = svc->dev_id;
    }
    return CAM_OK;
}

/**
 * @brief  Query whether frame capture is currently active.
 * @param[in] svc  Pointer to service context.
 * @return true if capture is running, false otherwise.
 */
bool cam_service_is_running(const cam_service_t *svc)
{
    if ((svc == NULL) || !svc->initialized) {
        return false;
    }
    uint32_t key = svc_lock(svc);
    bool r = svc->running;
    svc_unlock(svc, key);
    return r;
}