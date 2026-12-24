/**
 * @file    test_cam_service.c
 * @brief   Unity unit tests for the cam_service frame capture orchestrator.
 */

#include "unity.h"
#include "cam_service.h"
#include "test_mocks.h"
#include <string.h>

/** @brief Capacity of each test frame buffer in bytes. */
#define SVC_BUF_CAP                 (1024u)
/** @brief Default test frame width in pixels. */
#define SVC_DEF_W                   (16u)
/** @brief Default test frame height in lines. */
#define SVC_DEF_H                   (8u)
/** @brief Default test frame payload size in bytes. */
#define SVC_DEF_BYTES               (SVC_DEF_W * SVC_DEF_H * 2u) /* 256 B RGB565_BE */

/** @brief Static aligned backing storage for service test buffers. */
static uint8_t s_svc_mem[3][SVC_BUF_CAP] __attribute__((aligned(32)));

/** @brief Test fixture aggregating the service instance, mocks, and buffer pointers. */
typedef struct {
    cam_service_t     svc;
    mock_sensor_t     msens;
    mock_capture_t    mcap;
    mock_osal_t       mosal;
    cam_sensor_ops_t  sens;
    cam_capture_ops_t cap;
    cam_osal_ops_t    osal;
    uint8_t          *bufs[3];
} svc_fixture_t;

/** @brief Shared static test fixture instance. */
static svc_fixture_t s_fx;

/**
 * @brief  Build a default RGB565_BE camera configuration.
 * @param[in] mode  Operating capture mode.
 * @return Initialized cam_config_t structure.
 */
static cam_config_t make_default_cfg(cam_mode_t mode)
{
    cam_config_t cfg = {
        .width        = SVC_DEF_W,
        .height       = SVC_DEF_H,
        .pixfmt       = CAM_PIXFMT_RGB565_BE,
        .mode         = mode,
        .fps_div      = CAM_FPS_DIV_1,
        .crop         = { false, 0u, 0u, 0u, 0u },
        .hmirror      = false,
        .vflip        = false,
        .test_pattern = false
    };
    return cfg;
}

/**
 * @brief Initialize the shared fixture and underlying cam_service instance.
 * @param[in] buf_count      Number of frame buffers supplied to the service.
 * @param[in] enable_dbm     Enable hardware double-buffer mode in the capture mock.
 * @param[in] enable_dcache  Enable D-cache invalidation callback in the capture mock.
 * @param[in] drop_oldest    Enable oldest-frame eviction when the pool is full.
 */
static void init_fixture(uint8_t buf_count,
                         bool enable_dbm,
                         bool enable_dcache,
                         bool drop_oldest)
{
    (void)memset(&s_fx, 0, sizeof(s_fx));
    mock_sensor_init(&s_fx.msens, &s_fx.sens);
    mock_capture_init(&s_fx.mcap, &s_fx.cap, enable_dbm, enable_dcache);
    mock_osal_init(&s_fx.mosal, &s_fx.osal);

    s_fx.bufs[0] = s_svc_mem[0];
    s_fx.bufs[1] = s_svc_mem[1];
    s_fx.bufs[2] = s_svc_mem[2];

    cam_service_params_t params = {
        .sensor              = &s_fx.sens,
        .capture             = &s_fx.cap,
        .osal                = &s_fx.osal,
        .buffers             = s_fx.bufs,
        .buffer_count        = buf_count,
        .buffer_capacity     = SVC_BUF_CAP,
        .buffer_align        = CAM_CACHE_LINE_BYTES,
        .drop_oldest_on_full = drop_oldest
    };

    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_init(&s_fx.svc, &params));
}

/** @brief Context structure for the OSAL event-wait ISR injection hook. */
typedef struct {
    mock_capture_t *cap;
    uint32_t        bytes;
    uint32_t        fire_on_call;
} wait_hook_ctx_t;

/**
 * @brief OSAL event-wait hook that injects a frame-done interrupt on a specified call index.
 * @param[in,out] m           Pointer to mock OSAL state.
 * @param[in]     timeout_ms  Wait timeout parameter (unused).
 */
static void hook_fire_frame_isr(mock_osal_t *m, uint32_t timeout_ms)
{
    (void)timeout_ms;
    wait_hook_ctx_t *hc = (wait_hook_ctx_t *)m->on_wait_ctx;
    if ((hc != NULL) && (m->event_wait_calls == hc->fire_on_call)) {
        mock_capture_fire_isr(hc->cap, CAM_EVT_FRAME_DONE, 0u, hc->bytes);
    }
}

/* -------------------------------------------------------------------------- */
/* Initialization and configuration tests                                     */
/* -------------------------------------------------------------------------- */

/** @brief Verify nominal service initialization, ID retrieval, and deinitialization sequence. */
static void test_svc_init_and_deinit_happy_path(void)
{
    init_fixture(2u, true, true, true);

    TEST_ASSERT_EQUAL_UINT32(1u, s_fx.mcap.init_calls);
    TEST_ASSERT_EQUAL_UINT32(1u, s_fx.msens.probe_calls);
    TEST_ASSERT_EQUAL_UINT32(1u, s_fx.msens.reset_calls);

    uint16_t mid = 0u, did = 0u;
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_get_ids(&s_fx.svc, &mid, &did));
    TEST_ASSERT_EQUAL_HEX16(0x7FA2u, mid);
    TEST_ASSERT_EQUAL_HEX16(0x7721u, did);
    TEST_ASSERT_FALSE(cam_service_is_running(&s_fx.svc));

    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_deinit(&s_fx.svc));
    TEST_ASSERT_EQUAL_UINT32(1u, s_fx.mcap.deinit_calls);
    TEST_ASSERT_EQUAL_UINT32(1u, s_fx.msens.standby_calls);
    TEST_ASSERT_TRUE(s_fx.msens.last_standby);
}

/** @brief Verify 32-byte alignment is enforced automatically when D-cache invalidation is enabled. */
static void test_svc_init_auto_enforces_32b_align_with_dcache(void)
{
    (void)memset(&s_fx, 0, sizeof(s_fx));
    mock_sensor_init(&s_fx.msens, &s_fx.sens);
    mock_capture_init(&s_fx.mcap, &s_fx.cap, false, true);
    mock_osal_init(&s_fx.mosal, &s_fx.osal);

    s_fx.bufs[0] = &s_svc_mem[0][4]; /* Not 32-byte aligned. */
    s_fx.bufs[1] = s_svc_mem[1];

    cam_service_params_t params = {
        .sensor              = &s_fx.sens,
        .capture             = &s_fx.cap,
        .osal                = &s_fx.osal,
        .buffers             = s_fx.bufs,
        .buffer_count        = 2u,
        .buffer_capacity     = SVC_BUF_CAP,
        .buffer_align        = 0u, /* Must be promoted to 32 when invalidate_dcache != NULL. */
        .drop_oldest_on_full = true
    };
    TEST_ASSERT_EQUAL_INT(CAM_ERR_ALIGNMENT, cam_service_init(&s_fx.svc, &params));
}

/** @brief Verify capture interface is deinitialized on sensor probe or reset failure. */
static void test_svc_init_rolls_back_capture_on_probe_or_reset_fail(void)
{
    (void)memset(&s_fx, 0, sizeof(s_fx));
    mock_sensor_init(&s_fx.msens, &s_fx.sens);
    mock_capture_init(&s_fx.mcap, &s_fx.cap, false, false);
    mock_osal_init(&s_fx.mosal, &s_fx.osal);
    s_fx.bufs[0] = s_svc_mem[0];

    cam_service_params_t params = {
        .sensor              = &s_fx.sens,
        .capture             = &s_fx.cap,
        .osal                = &s_fx.osal,
        .buffers             = s_fx.bufs,
        .buffer_count        = 1u,
        .buffer_capacity     = SVC_BUF_CAP,
        .buffer_align        = 32u,
        .drop_oldest_on_full = false
    };

    s_fx.msens.ret_probe = CAM_ERR_DEVICE_ID;
    TEST_ASSERT_EQUAL_INT(CAM_ERR_DEVICE_ID, cam_service_init(&s_fx.svc, &params));
    TEST_ASSERT_EQUAL_UINT32(1u, s_fx.mcap.deinit_calls);
    TEST_ASSERT_EQUAL_UINT32(0u, s_fx.msens.reset_calls);

    s_fx.msens.ret_probe = CAM_OK;
    s_fx.msens.ret_reset = CAM_ERR_BUS_IO;
    TEST_ASSERT_EQUAL_INT(CAM_ERR_BUS_IO, cam_service_init(&s_fx.svc, &params));
    TEST_ASSERT_EQUAL_UINT32(2u, s_fx.mcap.deinit_calls);
}

/** @brief Verify initialization rejects missing mandatory sensor or capture callbacks. */
static void test_svc_init_rejects_missing_required_callbacks(void)
{
    (void)memset(&s_fx, 0, sizeof(s_fx));
    mock_sensor_init(&s_fx.msens, &s_fx.sens);
    mock_capture_init(&s_fx.mcap, &s_fx.cap, false, false);
    s_fx.bufs[0] = s_svc_mem[0];

    cam_service_params_t params = {
        .sensor          = &s_fx.sens,
        .capture         = &s_fx.cap,
        .osal            = NULL,
        .buffers         = s_fx.bufs,
        .buffer_count    = 1u,
        .buffer_capacity = SVC_BUF_CAP,
        .buffer_align    = 32u
    };

    s_fx.sens.apply_config = NULL;
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG, cam_service_init(&s_fx.svc, &params));

    mock_sensor_init(&s_fx.msens, &s_fx.sens);
    s_fx.cap.start_single = NULL;
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG, cam_service_init(&s_fx.svc, &params));
}

/** @brief Verify RGB565 crop window translation to capture timing parameters and single-buffer selection. */
static void test_svc_configure_rgb565_crop_math(void)
{
    init_fixture(2u, true, true, true);

    cam_config_t cfg = {
        .width        = 32u,
        .height       = 16u,
        .pixfmt       = CAM_PIXFMT_RGB565_BE,
        .mode         = CAM_MODE_CONTINUOUS,
        .fps_div      = CAM_FPS_DIV_2,
        .crop         = { true, 4u, 2u, 16u, 8u },
        .hmirror      = true,
        .vflip        = false,
        .test_pattern = true
    };

    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_configure(&s_fx.svc, &cfg));
    TEST_ASSERT_TRUE(s_fx.mcap.last_cfg.crop_enable);
    /* RGB565 over an 8-bit bus requires 2 PIXCLK cycles per pixel. */
    TEST_ASSERT_EQUAL_UINT16(8u,   s_fx.mcap.last_cfg.crop_hoffcnt);
    TEST_ASSERT_EQUAL_UINT16(2u,   s_fx.mcap.last_cfg.crop_vst);
    TEST_ASSERT_EQUAL_UINT16(32u,  s_fx.mcap.last_cfg.crop_capcnt);
    TEST_ASSERT_EQUAL_UINT16(8u,   s_fx.mcap.last_cfg.crop_vline);
    TEST_ASSERT_EQUAL_UINT32(256u, s_fx.mcap.last_cfg.frame_bytes);
    TEST_ASSERT_FALSE(s_fx.svc.use_double_buf); /* Two buffers force safe start_single operation. */
}

/** @brief Verify GRAY8 crop timing translation and rejection of odd horizontal offsets. */
static void test_svc_configure_gray8_crop_and_odd_x_rejected(void)
{
    init_fixture(2u, true, false, true);
    s_fx.msens.out_sync.byte_skip_enable = true;
    s_fx.msens.out_sync.byte_skip_start  = 0u;

    cam_config_t cfg = {
        .width  = 32u,
        .height = 16u,
        .pixfmt = CAM_PIXFMT_GRAY8,
        .mode   = CAM_MODE_CONTINUOUS,
        .fps_div = CAM_FPS_DIV_1,
        .crop   = { true, 1u, 0u, 16u, 8u } /* Odd X offset is disallowed for YUV/GRAY8. */
    };
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG, cam_service_configure(&s_fx.svc, &cfg));

    cfg.crop.x_offset_px = 4u;
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_configure(&s_fx.svc, &cfg));
    /* GRAY8 transfers as YUYV (2 PIXCLK/pixel on bus, 1 byte/pixel in RAM). */
    TEST_ASSERT_EQUAL_UINT16(8u,   s_fx.mcap.last_cfg.crop_hoffcnt);
    TEST_ASSERT_EQUAL_UINT16(32u,  s_fx.mcap.last_cfg.crop_capcnt);
    TEST_ASSERT_EQUAL_UINT32(128u, s_fx.mcap.last_cfg.frame_bytes);
}

/** @brief Verify Bayer RAW8 crop width alignment constraints and timing parameter calculation. */
static void test_svc_configure_bayer_raw8_crop_alignment(void)
{
    init_fixture(2u, false, false, true);

    cam_config_t cfg = {
        .width   = 32u,
        .height  = 16u,
        .pixfmt  = CAM_PIXFMT_BAYER_RAW8,
        .mode    = CAM_MODE_SNAPSHOT,
        .fps_div = CAM_FPS_DIV_1,
        .crop    = { true, 4u, 2u, 18u, 8u } /* 18 is not a multiple of 4. */
    };
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG, cam_service_configure(&s_fx.svc, &cfg));

    cfg.crop.width_px = 16u;
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_configure(&s_fx.svc, &cfg));
    TEST_ASSERT_EQUAL_UINT16(4u,   s_fx.mcap.last_cfg.crop_hoffcnt);
    TEST_ASSERT_EQUAL_UINT16(16u,  s_fx.mcap.last_cfg.crop_capcnt);
    TEST_ASSERT_EQUAL_UINT32(128u, s_fx.mcap.last_cfg.frame_bytes);
}

/** @brief Verify configure rejects oversized frames, unaligned sizes, invalid crops, bad fps_div, and running state. */
static void test_svc_configure_rejects_bounds_capacity_and_running(void)
{
    init_fixture(2u, false, false, true);

    cam_config_t cfg = make_default_cfg(CAM_MODE_CONTINUOUS);
    cfg.width = 64u;
    cfg.height = 16u; /* 2048 > SVC_BUF_CAP(1024) */
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG, cam_service_configure(&s_fx.svc, &cfg));

    cfg = make_default_cfg(CAM_MODE_CONTINUOUS);
    cfg.pixfmt = CAM_PIXFMT_GRAY8;
    cfg.width  = 6u;
    cfg.height = 3u; /* 18 bytes is not a multiple of 4. */
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG, cam_service_configure(&s_fx.svc, &cfg));

    cfg = make_default_cfg(CAM_MODE_CONTINUOUS);
    cfg.crop.enabled = true;
    cfg.crop.x_offset_px = 10u;
    cfg.crop.width_px    = 8u; /* 10 + 8 > 16 */
    cfg.crop.height_lines = 4u;
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG, cam_service_configure(&s_fx.svc, &cfg));

    cfg = make_default_cfg(CAM_MODE_CONTINUOUS);
    cfg.fps_div = (cam_fps_div_t)9;
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG, cam_service_configure(&s_fx.svc, &cfg));

    cfg = make_default_cfg(CAM_MODE_CONTINUOUS);
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_configure(&s_fx.svc, &cfg));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_start(&s_fx.svc));
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_STATE, cam_service_configure(&s_fx.svc, &cfg));
}

/* -------------------------------------------------------------------------- */
/* Snapshot and 2-buffer mode (start_single ping-pong) tests                  */
/* -------------------------------------------------------------------------- */

/** @brief Verify snapshot capture auto-stops after one frame and invalidates D-cache on acquire. */
static void test_svc_snapshot_single_frame_autostop_and_dcache(void)
{
    init_fixture(1u, false, true, false);
    cam_config_t cfg = make_default_cfg(CAM_MODE_SNAPSHOT);
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_configure(&s_fx.svc, &cfg));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_start(&s_fx.svc));

    TEST_ASSERT_TRUE(cam_service_is_running(&s_fx.svc));
    TEST_ASSERT_EQUAL_UINT32(1u, s_fx.mcap.start_single_calls);
    TEST_ASSERT_EQUAL_PTR(s_svc_mem[0], s_fx.mcap.last_single_buf);

    s_fx.mosal.tick_ms = 55u;
    mock_capture_fire_isr(&s_fx.mcap, CAM_EVT_FRAME_DONE, 0u, SVC_DEF_BYTES);
    TEST_ASSERT_FALSE(cam_service_is_running(&s_fx.svc));
    TEST_ASSERT_EQUAL_UINT32(1u, s_fx.mcap.start_single_calls);

    cam_frame_t frame;
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_acquire_frame(&s_fx.svc, &frame, 100u));
    TEST_ASSERT_EQUAL_PTR(s_svc_mem[0], frame.data);
    TEST_ASSERT_EQUAL_UINT32(SVC_DEF_BYTES, frame.bytes_valid);
    TEST_ASSERT_EQUAL_UINT32(55u, frame.timestamp_ms);
    TEST_ASSERT_EQUAL_UINT32(0u, frame.frame_id);
    TEST_ASSERT_EQUAL_UINT32(1u, s_fx.mcap.invalidate_calls);
    TEST_ASSERT_EQUAL_PTR(s_svc_mem[0], s_fx.mcap.last_inv_addr);
    TEST_ASSERT_EQUAL_UINT32(SVC_DEF_BYTES, s_fx.mcap.last_inv_size);

    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_release_frame(&s_fx.svc, &frame));
    TEST_ASSERT_EQUAL_UINT32(1u, s_fx.mcap.start_single_calls); /* Auto-stop: capture is not restarted. */
}

/** @brief Verify 2-buffer continuous mode alternates buffers using start_single ping-pong transfers. */
static void test_svc_continuous_2buf_pingpong_alternates(void)
{
    init_fixture(2u, true, false, true);
    cam_config_t cfg = make_default_cfg(CAM_MODE_CONTINUOUS);
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_configure(&s_fx.svc, &cfg));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_start(&s_fx.svc));

    TEST_ASSERT_EQUAL_UINT32(0u, s_fx.mcap.start_double_calls);
    TEST_ASSERT_EQUAL_PTR(s_svc_mem[0], s_fx.mcap.single_hist[0]);

    for (uint32_t i = 0u; i < 3u; i++) {
        mock_capture_fire_isr(&s_fx.mcap, CAM_EVT_FRAME_DONE, 0u, SVC_DEF_BYTES);
        cam_frame_t frame;
        TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_acquire_frame(&s_fx.svc, &frame, 0u));
        TEST_ASSERT_EQUAL_UINT32(i, frame.frame_id);
        TEST_ASSERT_EQUAL_PTR(s_svc_mem[i & 1u], frame.data);
        TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_release_frame(&s_fx.svc, &frame));
    }

    TEST_ASSERT_EQUAL_UINT32(4u, s_fx.mcap.start_single_calls);
    TEST_ASSERT_EQUAL_PTR(s_svc_mem[0], s_fx.mcap.single_hist[0]);
    TEST_ASSERT_EQUAL_PTR(s_svc_mem[1], s_fx.mcap.single_hist[1]);
    TEST_ASSERT_EQUAL_PTR(s_svc_mem[0], s_fx.mcap.single_hist[2]);
    TEST_ASSERT_EQUAL_PTR(s_svc_mem[1], s_fx.mcap.single_hist[3]);
}

/** @brief Verify 2-buffer mode pauses DMA when one buffer is in use and restarts upon release. */
static void test_svc_continuous_2buf_pauses_when_consumer_holds_one_and_restarts_on_release(void)
{
    init_fixture(2u, false, false, true);
    cam_config_t cfg = make_default_cfg(CAM_MODE_CONTINUOUS);
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_configure(&s_fx.svc, &cfg));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_start(&s_fx.svc));

    /* B0 is ready; DMA is armed for B1. */
    mock_capture_fire_isr(&s_fx.mcap, CAM_EVT_FRAME_DONE, 0u, SVC_DEF_BYTES);
    cam_frame_t f0;
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_acquire_frame(&s_fx.svc, &f0, 0u));

    /* B1 completes while consumer holds B0 (IN_USE): ready_count == 1 < 2; B1 is preserved. */
    mock_capture_fire_isr(&s_fx.mcap, CAM_EVT_FRAME_DONE, 0u, SVC_DEF_BYTES);
    TEST_ASSERT_FALSE(s_fx.svc.dma_active);
    TEST_ASSERT_EQUAL_UINT32(2u, s_fx.mcap.start_single_calls);
    TEST_ASSERT_EQUAL_UINT32(0u, s_fx.svc.stats.frames_dropped);

    /* Releasing B0 immediately restarts DMA into B0. */
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_release_frame(&s_fx.svc, &f0));
    TEST_ASSERT_TRUE(s_fx.svc.dma_active);
    TEST_ASSERT_EQUAL_UINT32(3u, s_fx.mcap.start_single_calls);
    TEST_ASSERT_EQUAL_PTR(s_svc_mem[0], s_fx.mcap.last_single_buf);

    /* Consumer immediately acquires preserved B1. */
    cam_frame_t f1;
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_acquire_frame(&s_fx.svc, &f1, 0u));
    TEST_ASSERT_EQUAL_PTR(s_svc_mem[1], f1.data);
    TEST_ASSERT_EQUAL_UINT32(1u, f1.frame_id);
}

/** @brief Verify 2-buffer mode drops the oldest READY frame when both buffers are ready and drop_oldest is enabled. */
static void test_svc_continuous_2buf_drop_oldest_when_two_ready(void)
{
    init_fixture(2u, false, false, true);
    cam_config_t cfg = make_default_cfg(CAM_MODE_CONTINUOUS);
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_configure(&s_fx.svc, &cfg));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_start(&s_fx.svc));

    /* Both frames arrived without acquire: oldest (B0) is evicted and DMA restarts into B0. */
    mock_capture_fire_isr(&s_fx.mcap, CAM_EVT_FRAME_DONE, 0u, SVC_DEF_BYTES);
    mock_capture_fire_isr(&s_fx.mcap, CAM_EVT_FRAME_DONE, 0u, SVC_DEF_BYTES);

    TEST_ASSERT_EQUAL_UINT32(1u, s_fx.svc.stats.frames_dropped);
    TEST_ASSERT_EQUAL_UINT32(3u, s_fx.mcap.start_single_calls);
    TEST_ASSERT_EQUAL_PTR(s_svc_mem[0], s_fx.mcap.last_single_buf);

    cam_frame_t fresh;
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_acquire_frame(&s_fx.svc, &fresh, 0u));
    TEST_ASSERT_EQUAL_UINT32(1u, fresh.frame_id);
    TEST_ASSERT_EQUAL_PTR(s_svc_mem[1], fresh.data);
}

/** @brief Verify 2-buffer mode pauses without dropping frames when drop_oldest is disabled. */
static void test_svc_continuous_2buf_no_drop_when_disabled(void)
{
    init_fixture(2u, false, false, false);
    cam_config_t cfg = make_default_cfg(CAM_MODE_CONTINUOUS);
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_configure(&s_fx.svc, &cfg));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_start(&s_fx.svc));

    mock_capture_fire_isr(&s_fx.mcap, CAM_EVT_FRAME_DONE, 0u, SVC_DEF_BYTES);
    mock_capture_fire_isr(&s_fx.mcap, CAM_EVT_FRAME_DONE, 0u, SVC_DEF_BYTES);

    TEST_ASSERT_EQUAL_UINT32(0u, s_fx.svc.stats.frames_dropped);
    TEST_ASSERT_FALSE(s_fx.svc.dma_active);

    cam_frame_t f0;
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_acquire_frame(&s_fx.svc, &f0, 0u));
    TEST_ASSERT_EQUAL_UINT32(0u, f0.frame_id);
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_release_frame(&s_fx.svc, &f0));
    TEST_ASSERT_TRUE(s_fx.svc.dma_active);
}

/* -------------------------------------------------------------------------- */
/* 3-buffer hardware double-buffer (DBM) tests                                */
/* -------------------------------------------------------------------------- */

/** @brief Verify 3-buffer continuous mode enables hardware DBM and rotates free buffers across slots. */
static void test_svc_continuous_3buf_uses_hardware_double_buf(void)
{
    init_fixture(3u, true, false, true);
    cam_config_t cfg = make_default_cfg(CAM_MODE_CONTINUOUS);
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_configure(&s_fx.svc, &cfg));
    TEST_ASSERT_TRUE(s_fx.svc.use_double_buf);
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_start(&s_fx.svc));

    TEST_ASSERT_EQUAL_UINT32(1u, s_fx.mcap.start_double_calls);
    TEST_ASSERT_EQUAL_PTR(s_svc_mem[0], s_fx.mcap.last_dbuf0);
    TEST_ASSERT_EQUAL_PTR(s_svc_mem[1], s_fx.mcap.last_dbuf1);

    /* Slot 0 ready (B0); free buffer B2 is assigned to slot 0. */
    mock_capture_fire_isr(&s_fx.mcap, CAM_EVT_FRAME_DONE, 0u, SVC_DEF_BYTES);
    TEST_ASSERT_EQUAL_UINT32(1u, s_fx.mcap.set_next_buf_calls);
    TEST_ASSERT_EQUAL_UINT8(0u, s_fx.mcap.next_slot_hist[0]);
    TEST_ASSERT_EQUAL_PTR(s_svc_mem[2], s_fx.mcap.next_buf_hist[0]);

    cam_frame_t f0;
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_acquire_frame(&s_fx.svc, &f0, 0u));
    TEST_ASSERT_EQUAL_PTR(s_svc_mem[0], f0.data);
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_release_frame(&s_fx.svc, &f0));

    /* Slot 1 ready (B1); released buffer B0 is assigned to slot 1. */
    mock_capture_fire_isr(&s_fx.mcap, CAM_EVT_FRAME_DONE, 1u, SVC_DEF_BYTES);
    TEST_ASSERT_EQUAL_UINT32(2u, s_fx.mcap.set_next_buf_calls);
    TEST_ASSERT_EQUAL_UINT8(1u, s_fx.mcap.next_slot_hist[1]);
    TEST_ASSERT_EQUAL_PTR(s_svc_mem[0], s_fx.mcap.next_buf_hist[1]);
}

/** @brief Verify DBM mode reports CAM_ERR_DMA on invalid slot indices and set_next_buf failures. */
static void test_svc_dbm_invalid_slot_and_set_next_buf_failure(void)
{
    init_fixture(3u, true, false, true);
    cam_config_t cfg = make_default_cfg(CAM_MODE_CONTINUOUS);
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_configure(&s_fx.svc, &cfg));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_start(&s_fx.svc));

    /* Invalid slot index in DBM mode. */
    mock_capture_fire_isr(&s_fx.mcap, CAM_EVT_FRAME_DONE, 2u, SVC_DEF_BYTES);
    cam_frame_t frame;
    TEST_ASSERT_EQUAL_INT(CAM_ERR_DMA, cam_service_acquire_frame(&s_fx.svc, &frame, 0u));
    TEST_ASSERT_EQUAL_UINT32(1u, s_fx.svc.stats.dma_errors);

    /* set_next_buf failure during ISR. */
    s_fx.mcap.ret_set_next_buf = CAM_ERR_INVALID_STATE;
    mock_capture_fire_isr(&s_fx.mcap, CAM_EVT_FRAME_DONE, 0u, SVC_DEF_BYTES);
    TEST_ASSERT_EQUAL_INT(CAM_ERR_DMA, cam_service_acquire_frame(&s_fx.svc, &frame, 0u));
    TEST_ASSERT_EQUAL_UINT32(2u, s_fx.svc.stats.dma_errors);
}

/** @brief Verify DBM mode drops the oldest READY frame when no free buffer is available. */
static void test_svc_dbm_drop_oldest_when_consumer_slow(void)
{
    init_fixture(3u, true, false, true);
    cam_config_t cfg = make_default_cfg(CAM_MODE_CONTINUOUS);
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_configure(&s_fx.svc, &cfg));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_start(&s_fx.svc));

    /* Consumer is idle: slot 0 -> B2, then slot 1 evicts B0 and assigns it to slot 1. */
    mock_capture_fire_isr(&s_fx.mcap, CAM_EVT_FRAME_DONE, 0u, SVC_DEF_BYTES);
    mock_capture_fire_isr(&s_fx.mcap, CAM_EVT_FRAME_DONE, 1u, SVC_DEF_BYTES);

    TEST_ASSERT_EQUAL_UINT32(1u, s_fx.svc.stats.frames_dropped);
    TEST_ASSERT_EQUAL_PTR(s_svc_mem[0], s_fx.mcap.last_next_buf);

    cam_frame_t frame;
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_acquire_frame(&s_fx.svc, &frame, 0u));
    TEST_ASSERT_EQUAL_PTR(s_svc_mem[1], frame.data);
    TEST_ASSERT_EQUAL_UINT32(1u, frame.frame_id);
}

/* -------------------------------------------------------------------------- */
/* Error handling, timeout, spurious wakeup, and late ISR tests               */
/* -------------------------------------------------------------------------- */

/** @brief Verify overrun, sync, and DMA error reporting, continuous auto-restart, and snapshot stop-on-error. */
static void test_svc_error_overrun_sync_dma_and_auto_restart(void)
{
    init_fixture(2u, false, false, true);
    cam_config_t cfg = make_default_cfg(CAM_MODE_CONTINUOUS);
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_configure(&s_fx.svc, &cfg));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_start(&s_fx.svc));

    cam_frame_t frame;
    mock_capture_fire_isr(&s_fx.mcap, CAM_EVT_OVERRUN, CAM_BUF_SLOT_UNKNOWN, 0u);
    TEST_ASSERT_EQUAL_INT(CAM_ERR_OVERRUN, cam_service_acquire_frame(&s_fx.svc, &frame, 0u));
    TEST_ASSERT_EQUAL_UINT32(1u, s_fx.svc.stats.overruns);
    TEST_ASSERT_TRUE(s_fx.svc.dma_active);
    TEST_ASSERT_EQUAL_UINT32(2u, s_fx.mcap.start_single_calls);

    mock_capture_fire_isr(&s_fx.mcap, CAM_EVT_SYNC_ERR, CAM_BUF_SLOT_UNKNOWN, 0u);
    TEST_ASSERT_EQUAL_INT(CAM_ERR_SYNC, cam_service_acquire_frame(&s_fx.svc, &frame, 0u));
    TEST_ASSERT_EQUAL_UINT32(1u, s_fx.svc.stats.sync_errors);
    TEST_ASSERT_TRUE(s_fx.svc.dma_active);

    /* In snapshot mode, an error stops the service. */
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_stop(&s_fx.svc));
    cfg.mode = CAM_MODE_SNAPSHOT;
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_configure(&s_fx.svc, &cfg));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_start(&s_fx.svc));

    mock_capture_fire_isr(&s_fx.mcap, CAM_EVT_DMA_ERR, CAM_BUF_SLOT_UNKNOWN, 0u);
    TEST_ASSERT_FALSE(cam_service_is_running(&s_fx.svc));
    TEST_ASSERT_EQUAL_INT(CAM_ERR_DMA, cam_service_acquire_frame(&s_fx.svc, &frame, 0u));
    TEST_ASSERT_EQUAL_UINT32(1u, s_fx.svc.stats.dma_errors);
}

/** @brief Verify acquire timeout stops and rearms single-buffer DMA to recover from stalled transfers. */
static void test_svc_timeout_recovery_rearms_single_capture(void)
{
    init_fixture(2u, false, false, true);
    cam_config_t cfg = make_default_cfg(CAM_MODE_CONTINUOUS);
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_configure(&s_fx.svc, &cfg));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_start(&s_fx.svc));

    /* Regression: short frame did not trigger TCIF; acquire returns TIMEOUT and rearms DMA. */
    cam_frame_t frame;
    TEST_ASSERT_EQUAL_INT(CAM_ERR_TIMEOUT, cam_service_acquire_frame(&s_fx.svc, &frame, 100u));
    TEST_ASSERT_EQUAL_UINT32(1u, s_fx.svc.stats.sync_errors);
    TEST_ASSERT_EQUAL_UINT32(1u, s_fx.mcap.stop_calls);
    TEST_ASSERT_EQUAL_UINT32(2u, s_fx.mcap.start_single_calls);
    TEST_ASSERT_TRUE(s_fx.svc.dma_active);

    /* Subsequent valid frame is acquired successfully. */
    mock_capture_fire_isr(&s_fx.mcap, CAM_EVT_FRAME_DONE, 0u, SVC_DEF_BYTES);
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_acquire_frame(&s_fx.svc, &frame, 100u));
}

/** @brief Verify acquire retries across spurious wakeups and adjusts remaining timeout until ISR completion. */
static void test_svc_acquire_waits_through_spurious_wakeup_and_wakes_on_isr(void)
{
    init_fixture(2u, false, false, true);
    cam_config_t cfg = make_default_cfg(CAM_MODE_CONTINUOUS);
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_configure(&s_fx.svc, &cfg));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_start(&s_fx.svc));

    wait_hook_ctx_t hc = {
        .cap          = &s_fx.mcap,
        .bytes        = SVC_DEF_BYTES,
        .fire_on_call = 2u
    };
    s_fx.mosal.spurious_wakeups = 1u;
    s_fx.mosal.on_wait_hook     = hook_fire_frame_isr;
    s_fx.mosal.on_wait_ctx      = &hc;

    cam_frame_t frame;
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_acquire_frame(&s_fx.svc, &frame, 100u));
    TEST_ASSERT_EQUAL_UINT32(2u, s_fx.mosal.event_wait_calls);
    TEST_ASSERT_EQUAL_UINT32(99u, s_fx.mosal.last_wait_timeout_ms);
}

/** @brief Verify late interrupts after stop() are ignored and runtime controls, stats reset, and lock balance work. */
static void test_svc_late_isr_after_stop_ignored_and_runtime_controls(void)
{
    init_fixture(2u, false, false, true);
    cam_config_t cfg = make_default_cfg(CAM_MODE_CONTINUOUS);
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_configure(&s_fx.svc, &cfg));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_start(&s_fx.svc));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_stop(&s_fx.svc));

    /* Late interrupt after stop() must be ignored. */
    mock_capture_fire_isr(&s_fx.mcap, CAM_EVT_FRAME_DONE, 0u, SVC_DEF_BYTES);
    cam_stats_t stats;
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_get_stats(&s_fx.svc, &stats));
    TEST_ASSERT_EQUAL_UINT32(0u, stats.frames_captured);
    TEST_ASSERT_EQUAL_UINT8(0u, cam_frame_pool_ready_count(&s_fx.svc.pool));

    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_set_mirror_flip(&s_fx.svc, true, true));
    TEST_ASSERT_EQUAL_UINT32(1u, s_fx.msens.mirror_flip_calls);
    TEST_ASSERT_TRUE(s_fx.msens.last_hmirror);
    TEST_ASSERT_TRUE(s_fx.msens.last_vflip);

    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_set_test_pattern(&s_fx.svc, true));
    TEST_ASSERT_EQUAL_UINT32(1u, s_fx.msens.test_pattern_calls);
    TEST_ASSERT_TRUE(s_fx.msens.last_test_pattern);

    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_reset_stats(&s_fx.svc));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_service_get_stats(&s_fx.svc, &stats));
    TEST_ASSERT_EQUAL_UINT32(0u, stats.frames_captured);
    TEST_ASSERT_EQUAL_UINT32(0u, stats.frames_delivered);

    TEST_ASSERT_EQUAL_INT32(0, s_fx.mosal.crit_depth);
    TEST_ASSERT_EQUAL_UINT32(s_fx.mosal.crit_enter_count, s_fx.mosal.crit_exit_count);
}

/** @brief Execute the cam_service Unity test suite. */
void run_test_cam_service(void)
{
    RUN_TEST(test_svc_init_and_deinit_happy_path);
    RUN_TEST(test_svc_init_auto_enforces_32b_align_with_dcache);
    RUN_TEST(test_svc_init_rolls_back_capture_on_probe_or_reset_fail);
    RUN_TEST(test_svc_init_rejects_missing_required_callbacks);
    RUN_TEST(test_svc_configure_rgb565_crop_math);
    RUN_TEST(test_svc_configure_gray8_crop_and_odd_x_rejected);
    RUN_TEST(test_svc_configure_bayer_raw8_crop_alignment);
    RUN_TEST(test_svc_configure_rejects_bounds_capacity_and_running);
    RUN_TEST(test_svc_snapshot_single_frame_autostop_and_dcache);
    RUN_TEST(test_svc_continuous_2buf_pingpong_alternates);
    RUN_TEST(test_svc_continuous_2buf_pauses_when_consumer_holds_one_and_restarts_on_release);
    RUN_TEST(test_svc_continuous_2buf_drop_oldest_when_two_ready);
    RUN_TEST(test_svc_continuous_2buf_no_drop_when_disabled);
    RUN_TEST(test_svc_continuous_3buf_uses_hardware_double_buf);
    RUN_TEST(test_svc_dbm_invalid_slot_and_set_next_buf_failure);
    RUN_TEST(test_svc_dbm_drop_oldest_when_consumer_slow);
    RUN_TEST(test_svc_error_overrun_sync_dma_and_auto_restart);
    RUN_TEST(test_svc_timeout_recovery_rearms_single_capture);
    RUN_TEST(test_svc_acquire_waits_through_spurious_wakeup_and_wakes_on_isr);
    RUN_TEST(test_svc_late_isr_after_stop_ignored_and_runtime_controls);
}