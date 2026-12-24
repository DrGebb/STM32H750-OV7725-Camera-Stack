/**
 * @file    cam_types.h
 * @brief   Common types, frame formats, and abstract interface definitions for the camera driver.
 *
 * Independent of HAL, CMSIS, and RTOS layers; suitable for armclang (MDK 6)
 * builds as well as host and Arm Virtual Hardware unit tests.
 */

#ifndef CAM_TYPES_H
#define CAM_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* -------------------------------------------------------------------------- */
/* Hardware alignment constants and transfer limits                           */
/* -------------------------------------------------------------------------- */

/** @brief Cortex-M7 L1 D-cache line size in bytes. */
#define CAM_CACHE_LINE_BYTES        (32u)

/** @brief Maximum number of 32-bit words per DMA1/DMA2 transaction (16-bit NDTR). */
#define CAM_DMA_MAX_WORDS           (65535u)

/** @brief Maximum byte count per DMA1/DMA2 transaction with 32-bit alignment. */
#define CAM_DMA_MAX_BYTES           (CAM_DMA_MAX_WORDS * 4u)

/** @brief Maximum number of buffers supported in the frame pool. */
#define CAM_POOL_MAX_BUFFERS        (4u)

/** @brief Sentinel indicating an unspecified DMA buffer slot in ISR callbacks. */
#define CAM_BUF_SLOT_UNKNOWN        (0xFFFFFFFFu)

/* -------------------------------------------------------------------------- */
/* Return status codes                                                        */
/* -------------------------------------------------------------------------- */

/** @brief Camera subsystem status and error codes. */
typedef enum {
    CAM_OK = 0,
    CAM_ERR_INVALID_ARG     = -1,
    CAM_ERR_INVALID_STATE   = -2,
    CAM_ERR_NOT_SUPPORTED   = -3,
    CAM_ERR_NO_MEM          = -4,
    CAM_ERR_ALIGNMENT       = -5,
    CAM_ERR_BUS_IO          = -6,   /**< SCCB/I2C bus error (NACK, arbitration loss, etc.). */
    CAM_ERR_DEVICE_ID       = -7,   /**< Unrecognized sensor PID/VER/MID identifier. */
    CAM_ERR_TIMEOUT         = -8,
    CAM_ERR_EMPTY           = -9,   /**< No ready frame is available. */
    CAM_ERR_OVERRUN         = -10,  /**< DCMI FIFO overrun / DMA failed to keep up. */
    CAM_ERR_SYNC            = -11,  /**< Frame synchronization error. */
    CAM_ERR_DMA             = -12   /**< DMA transfer error. */
} cam_status_t;

/* -------------------------------------------------------------------------- */
/* Pixel formats (with explicit in-memory byte order)                         */
/* -------------------------------------------------------------------------- */

/** @brief Supported pixel formats and memory byte orderings. */
typedef enum {
    CAM_PIXFMT_INVALID = 0,
    /** @brief 16 bits/pixel, big-endian byte order in memory: [R4..R0 G5..G3][G2..G0 B4..B0].
     *         Native layout for OV7725 + DCMI (little-endian packing) and ST7735 SPI LCD. */
    CAM_PIXFMT_RGB565_BE,
    /** @brief 16 bits/pixel, little-endian uint16 layout (for alternate sensors or conversion). */
    CAM_PIXFMT_RGB565_LE,
    /** @brief YUV 4:2:2, memory byte order: Y0 U0 Y1 V0. */
    CAM_PIXFMT_YUV422_YUYV,
    /** @brief YUV 4:2:2, memory byte order: U0 Y0 V0 Y1. */
    CAM_PIXFMT_YUV422_UYVY,
    /** @brief 8 bits/pixel grayscale (e.g., hardware Y extraction via DCMI BSM). */
    CAM_PIXFMT_GRAY8,
    /** @brief 8 bits/pixel raw Bayer data (for downstream demosaicing or NN input). */
    CAM_PIXFMT_BAYER_RAW8
} cam_pixfmt_t;

/**
 * @brief  Return the number of bytes per pixel for a given format.
 * @param[in] fmt  Pixel format identifier.
 * @return Bytes per pixel, or 0 for an invalid or unknown format.
 */
static inline uint8_t cam_pixfmt_bpp(cam_pixfmt_t fmt)
{
    switch (fmt) {
    case CAM_PIXFMT_RGB565_BE:
    case CAM_PIXFMT_RGB565_LE:
    case CAM_PIXFMT_YUV422_YUYV:
    case CAM_PIXFMT_YUV422_UYVY:
        return 2u;
    case CAM_PIXFMT_GRAY8:
    case CAM_PIXFMT_BAYER_RAW8:
        return 1u;
    default:
        return 0u;
    }
}

/**
 * @brief  Check whether a pointer address or size is aligned to a power-of-two boundary.
 * @param[in] val    Address or byte count to validate.
 * @param[in] align  Alignment boundary (must be a non-zero power of two).
 * @return true if align is non-zero and val is aligned to align, false otherwise.
 */
static inline bool cam_is_aligned(uintptr_t val, uint32_t align)
{
    return (align != 0u) && ((val & ((uintptr_t)align - 1u)) == 0u);
}

/* -------------------------------------------------------------------------- */
/* Capture and DCMI synchronization modes                                     */
/* -------------------------------------------------------------------------- */

/** @brief Frame capture operating mode. */
typedef enum {
    CAM_MODE_CONTINUOUS = 0,    /**< Continuous frame streaming. */
    CAM_MODE_SNAPSHOT   = 1     /**< Single-frame capture with automatic stop. */
} cam_mode_t;

/** @brief Hardware frame-rate decimation factor (DCMI FCRC). */
typedef enum {
    CAM_FPS_DIV_1 = 0,          /**< Capture every frame (DCMI FCRC = 00). */
    CAM_FPS_DIV_2 = 1,          /**< Capture every second frame (DCMI FCRC = 01). */
    CAM_FPS_DIV_4 = 2           /**< Capture one of every four frames (DCMI FCRC = 10). */
} cam_fps_div_t;

/** @brief Logic level on DCMI_HSYNC/DCMI_VSYNC during blanking (invalid data) per RM0433. */
typedef enum {
    CAM_POL_INACTIVE_LOW  = 0,  /**< DCMI_CR: 0 (blanking = LOW, active data = HIGH). */
    CAM_POL_INACTIVE_HIGH = 1   /**< DCMI_CR: 1 (blanking = HIGH, active data = LOW). */
} cam_sync_pol_t;

/** @brief Active pixel clock sampling edge. */
typedef enum {
    CAM_PCLK_FALLING = 0,       /**< Sample data on falling edge of DCMI_PIXCLK. */
    CAM_PCLK_RISING  = 1        /**< Sample data on rising edge of DCMI_PIXCLK. */
} cam_pclk_edge_t;

/** @brief Hardware crop window specification (DCMI CROP). */
typedef struct {
    bool     enabled;
    uint16_t x_offset_px;       /**< Horizontal offset from start of line in pixels. */
    uint16_t y_offset_lines;    /**< Vertical offset from start of frame in lines. */
    uint16_t width_px;          /**< Crop window width in pixels. */
    uint16_t height_lines;      /**< Crop window height in lines. */
} cam_crop_t;

/** @brief Physical DCMI interface synchronization and subsampling parameters. */
typedef struct {
    cam_pclk_edge_t pclk_edge;
    cam_sync_pol_t  hsync_pol;
    cam_sync_pol_t  vsync_pol;
    uint8_t         bus_width_bits;     /**< Parallel bus width: 8, 10, 12, or 14 (8 for OV7725). */
    bool            byte_skip_enable;   /**< BSM=01: capture every 2nd byte (extract Y from YUV422). */
    uint8_t         byte_skip_start;    /**< OEBS: 0 = first byte, 1 = second byte. */
    bool            line_skip_enable;   /**< LSM=1: capture every 2nd line. */
    uint8_t         line_skip_start;    /**< OELS: 0 = first line, 1 = second line. */
} cam_sync_cfg_t;

/** @brief Application-level camera capture configuration. */
typedef struct {
    uint16_t       width;
    uint16_t       height;
    cam_pixfmt_t   pixfmt;
    cam_mode_t     mode;
    cam_fps_div_t  fps_div;
    cam_crop_t     crop;
    bool           hmirror;
    bool           vflip;
    bool           test_pattern;        /**< Sensor built-in color bar test pattern enable. */
} cam_config_t;

/* -------------------------------------------------------------------------- */
/* Frame descriptor (zero-copy contract for NN / USB / Ethernet / LCD)        */
/* -------------------------------------------------------------------------- */

/** @brief Per-frame status flags bitmask definitions. */
enum {
    CAM_FRAME_FLAG_NONE     = 0u,
    CAM_FRAME_FLAG_OVERRUN  = (1u << 0),
    CAM_FRAME_FLAG_SYNC_ERR = (1u << 1),
    CAM_FRAME_FLAG_DMA_ERR  = (1u << 2),
    CAM_FRAME_FLAG_CROPPED  = (1u << 3)
};

/** @brief Zero-copy descriptor representing an acquired frame buffer. */
typedef struct {
    uint8_t     *data;          /**< Pointer to pixel data buffer (32-byte aligned). */
    uint32_t     capacity;      /**< Total allocated buffer capacity in bytes. */
    uint32_t     bytes_valid;   /**< Actual valid frame payload length in bytes. */
    uint16_t     width;         /**< Effective frame width in pixels (after crop). */
    uint16_t     height;        /**< Effective frame height in lines (after crop). */
    uint16_t     stride_bytes;  /**< Line stride in bytes (width * bpp). */
    cam_pixfmt_t format;        /**< Pixel format and byte order. */
    uint32_t     frame_id;      /**< Monotonic frame sequence identifier. */
    uint32_t     timestamp_ms;  /**< Capture completion timestamp (OSAL tick). */
    uint32_t     flags;         /**< Bitmask of CAM_FRAME_FLAG_* flags. */
    uint8_t      pool_index;    /**< Internal slot index within cam_frame_pool. */
} cam_frame_t;

/** @brief Capture subsystem runtime statistics counters. */
typedef struct {
    uint32_t frames_captured;   /**< Total frames completed by DMA/DCMI. */
    uint32_t frames_delivered;  /**< Total frames delivered to the consumer via acquire. */
    uint32_t frames_dropped;    /**< Total frames dropped due to lack of free buffers. */
    uint32_t overruns;          /**< Hardware DCMI overrun count. */
    uint32_t sync_errors;       /**< Synchronization error count. */
    uint32_t dma_errors;        /**< DMA transfer error count. */
    uint32_t bus_errors;        /**< SCCB/I2C bus error count. */
} cam_stats_t;

/** @brief Event flag bits signaled from the capture port ISR to the service/task. */
enum {
    CAM_EVT_FRAME_DONE = (1u << 0),
    CAM_EVT_OVERRUN    = (1u << 1),
    CAM_EVT_SYNC_ERR   = (1u << 2),
    CAM_EVT_DMA_ERR    = (1u << 3),
    CAM_EVT_ANY_ERR    = (CAM_EVT_OVERRUN | CAM_EVT_SYNC_ERR | CAM_EVT_DMA_ERR),
    CAM_EVT_ALL        = (CAM_EVT_FRAME_DONE | CAM_EVT_ANY_ERR)
};

/* -------------------------------------------------------------------------- */
/* Abstract port interfaces (dependency inversion)                            */
/* -------------------------------------------------------------------------- */

/**
 * @brief Sensor control bus interface (SCCB / I2C) with optional PWDN/RESET pins.
 *        Uses 7-bit device addressing (OV7725: 0x21 -> WR 0x42 / RD 0x43).
 */
typedef struct {
    void *ctx;
    cam_status_t (*reg_write8)(void *ctx, uint8_t addr7, uint8_t reg, uint8_t val);
    cam_status_t (*reg_read8)(void *ctx, uint8_t addr7, uint8_t reg, uint8_t *val);
    /** @brief Control PWDN pin state (may be NULL if unconnected or SB1 is open). */
    void (*set_pwdn)(void *ctx, bool assert_pwdn);
    /** @brief Control RESET pin state (may be NULL if tied to SYS_RESET). */
    void (*set_reset)(void *ctx, bool assert_reset);
    /** @brief Optional I2C/SCCB bus recovery handler (may be NULL). */
    cam_status_t (*bus_recover)(void *ctx);
} cam_bus_ops_t;

/** @brief Hardware capture pipeline configuration (crop timing expressed in PIXCLK cycles). */
typedef struct {
    cam_sync_cfg_t sync;
    bool           crop_enable;
    uint16_t       crop_hoffcnt;    /**< HOFFCNT in DCMI_PIXCLK cycles. */
    uint16_t       crop_vst;        /**< VST (zero-based starting line index). */
    uint16_t       crop_capcnt;     /**< Number of PIXCLK cycles per line (multiple of 4). */
    uint16_t       crop_vline;      /**< Number of active lines. */
    cam_mode_t     mode;
    cam_fps_div_t  fps_div;
    uint32_t       frame_bytes;     /**< Expected frame payload size in bytes (multiple of 4). */
    bool           jpeg_mode;       /**< false for OV7725. */
} cam_capture_cfg_t;

/**
 * @brief Interrupt callback invoked by the capture port from ISR context.
 * @param[in] cb_ctx    Subscriber context pointer (cam_service).
 * @param[in] evt_mask  Bitmask of CAM_EVT_* flags.
 * @param[in] buf_slot  Completed DMA slot index (0/1 for double-buffer) or CAM_BUF_SLOT_UNKNOWN.
 * @param[in] bytes_rx  Received byte count (0 if unknown).
 */
typedef void (*cam_capture_event_cb_t)(void *cb_ctx,
                                       uint32_t evt_mask,
                                       uint32_t buf_slot,
                                       uint32_t bytes_rx);

/** @brief Abstract video capture pipeline interface (DCMI + DMA + D-cache). */
typedef struct {
    void *ctx;
    cam_status_t (*init)(void *ctx, cam_capture_event_cb_t isr_cb, void *cb_ctx);
    cam_status_t (*deinit)(void *ctx);
    cam_status_t (*configure)(void *ctx, const cam_capture_cfg_t *cfg);
    cam_status_t (*start_single)(void *ctx, uint8_t *buf, uint32_t bytes);
    /** @brief Optional DMA double-buffer start (DBM); if NULL, the service falls back to start_single. */
    cam_status_t (*start_double)(void *ctx, uint8_t *buf0, uint8_t *buf1, uint32_t bytes);
    /** @brief Update the address of the inactive slot (0 or 1) during double-buffer capture. */
    cam_status_t (*set_next_buf)(void *ctx, uint8_t slot, uint8_t *buf);
    cam_status_t (*stop)(void *ctx);
    /** @brief Invalidate D-cache for a received buffer (NULL for non-cacheable memory or host builds). */
    void (*invalidate_dcache)(void *ctx, void *addr, uint32_t size);
} cam_capture_ops_t;

/** @brief Abstract image sensor interface (enables mock substitution or alternate sensors). */
typedef struct {
    void *ctx;
    cam_status_t (*probe)(void *ctx, uint16_t *out_manuf_id, uint16_t *out_dev_id);
    cam_status_t (*reset)(void *ctx);
    cam_status_t (*apply_config)(void *ctx, const cam_config_t *cfg, cam_sync_cfg_t *out_sync);
    cam_status_t (*set_mirror_flip)(void *ctx, bool hmirror, bool vflip);
    cam_status_t (*set_test_pattern)(void *ctx, bool enable);
    cam_status_t (*set_standby)(void *ctx, bool enable);
} cam_sensor_ops_t;

/** @brief Abstract OSAL interface (targets RTX5 CMSIS-RTOS2 or host-side mocks). */
typedef struct {
    void *ctx;
    void (*delay_ms)(void *ctx, uint32_t ms);
    uint32_t (*get_tick_ms)(void *ctx);
    /** @brief Short critical section entry (ISR-safe; uses PRIMASK on Cortex-M7). */
    uint32_t (*crit_enter)(void *ctx);
    void (*crit_exit)(void *ctx, uint32_t state);
    /** @brief Signal/wait/clear event flags across ISR and thread contexts. */
    cam_status_t (*event_set_from_isr)(void *ctx, uint32_t flags);
    cam_status_t (*event_wait)(void *ctx, uint32_t flags, uint32_t timeout_ms, uint32_t *out_flags);
    void (*event_clear)(void *ctx, uint32_t flags);
} cam_osal_ops_t;

#ifdef __cplusplus
}
#endif

#endif /* CAM_TYPES_H */