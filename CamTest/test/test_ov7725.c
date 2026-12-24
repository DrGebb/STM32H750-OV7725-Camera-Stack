/**
 * @file    test_ov7725.c
 * @brief   Unity unit tests for the OV7725 image sensor driver over mocked bus and OSAL interfaces.
 */

#include "unity.h"
#include "ov7725.h"
#include "ov7725_regs.h"
#include "test_mocks.h"
#include <string.h>

/**
 * @brief Initialize mock bus/OSAL instances and bind an OV7725 device context.
 * @param[out] dev            OV7725 device context to initialize.
 * @param[out] mbus           Mock bus state structure.
 * @param[out] bus            Populated bus operations table.
 * @param[out] mosal          Mock OSAL state structure.
 * @param[out] osal           Populated OSAL operations table.
 * @param[in]  optional_pins  True to expose optional PWDN/RESET/recovery callbacks in the bus mock.
 */
static void setup_ov7725(ov7725_dev_t *dev,
                         mock_bus_t *mbus,
                         cam_bus_ops_t *bus,
                         mock_osal_t *mosal,
                         cam_osal_ops_t *osal,
                         bool optional_pins)
{
    mock_bus_init(mbus, bus, optional_pins);
    mock_osal_init(mosal, osal);
    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_init_ctx(dev, bus, osal, 0u));
}

/** @brief Verify context initialization NULL checks, default SCCB address, and custom address override. */
static void test_ov7725_init_ctx_defaults_and_null_guards(void)
{
    ov7725_dev_t dev;
    mock_bus_t mbus;
    cam_bus_ops_t bus;
    mock_osal_t mosal;
    cam_osal_ops_t osal;

    mock_bus_init(&mbus, &bus, false);
    mock_osal_init(&mosal, &osal);

    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG, ov7725_init_ctx(NULL, &bus, &osal, 0u));
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG, ov7725_init_ctx(&dev, NULL, &osal, 0u));

    bus.reg_read8 = NULL;
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG, ov7725_init_ctx(&dev, &bus, &osal, 0u));

    mock_bus_init(&mbus, &bus, false);
    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_init_ctx(&dev, &bus, &osal, 0u));
    TEST_ASSERT_EQUAL_HEX8(OV7725_SCCB_ADDR_7BIT, dev.addr7);
    TEST_ASSERT_FALSE(dev.initialized);

    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_init_ctx(&dev, &bus, &osal, 0x33u));
    TEST_ASSERT_EQUAL_HEX8(0x33u, dev.addr7);
}

/** @brief Verify probe validates expected IDs (0x7721/0x7723) without issuing bank-select writes. */
static void test_ov7725_probe_valid_id_and_no_bank_write(void)
{
    ov7725_dev_t dev;
    mock_bus_t mbus;
    cam_bus_ops_t bus;
    mock_osal_t mosal;
    cam_osal_ops_t osal;
    setup_ov7725(&dev, &mbus, &bus, &mosal, &osal, true);

    uint16_t mid = 0u, did = 0u;
    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_probe(&dev, &mid, &did));
    TEST_ASSERT_EQUAL_HEX16(0x7FA2u, mid);
    TEST_ASSERT_EQUAL_HEX16(0x7721u, did);
    TEST_ASSERT_EQUAL_HEX8(OV7725_SCCB_ADDR_7BIT, mbus.last_addr7);

    /* Regression check: OV7725 has no bank-select register at 0xFF (unlike OV2640). */
    TEST_ASSERT_EQUAL_UINT32(0u, mbus.write_count);
    TEST_ASSERT_FALSE(mock_bus_any_write_to(&mbus, 0xFFu));

    /* Revision 0x7723 is also valid. */
    mbus.regs[OV7725_REG_VER] = 0x23u;
    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_probe(&dev, &mid, &did));
    TEST_ASSERT_EQUAL_HEX16(0x7723u, did);
}

/** @brief Verify probe rejects invalid manufacturer ID and out-of-range device revision values. */
static void test_ov7725_probe_rejects_bad_mid_and_did(void)
{
    ov7725_dev_t dev;
    mock_bus_t mbus;
    cam_bus_ops_t bus;
    mock_osal_t mosal;
    cam_osal_ops_t osal;
    setup_ov7725(&dev, &mbus, &bus, &mosal, &osal, false);

    uint16_t mid = 0u, did = 0u;
    mbus.regs[OV7725_REG_MIDL] = 0xAAu;
    TEST_ASSERT_EQUAL_INT(CAM_ERR_DEVICE_ID, ov7725_probe(&dev, &mid, &did));
    TEST_ASSERT_EQUAL_HEX16(0x7FAAu, mid);
    TEST_ASSERT_EQUAL_HEX16(0x7721u, did);

    mbus.regs[OV7725_REG_MIDL] = 0xA2u;
    mbus.regs[OV7725_REG_VER]  = 0x20u;
    TEST_ASSERT_EQUAL_INT(CAM_ERR_DEVICE_ID, ov7725_probe(&dev, &mid, &did));

    mbus.regs[OV7725_REG_VER] = 0x24u;
    TEST_ASSERT_EQUAL_INT(CAM_ERR_DEVICE_ID, ov7725_probe(&dev, &mid, &did));
}

/** @brief Verify probe propagates bus read errors. */
static void test_ov7725_probe_propagates_bus_error(void)
{
    ov7725_dev_t dev;
    mock_bus_t mbus;
    cam_bus_ops_t bus;
    mock_osal_t mosal;
    cam_osal_ops_t osal;
    setup_ov7725(&dev, &mbus, &bus, &mosal, &osal, false);

    mbus.fail_read_on_call = 2u;
    TEST_ASSERT_EQUAL_INT(CAM_ERR_BUS_IO, ov7725_probe(&dev, NULL, NULL));
}

/** @brief Verify reset sequences PWDN/RESET pins, issues software reset, and writes DSP_CTRL4 = 0x00. */
static void test_ov7725_reset_loads_safe_dsp_ctrl4_and_sequences_pins(void)
{
    ov7725_dev_t dev;
    mock_bus_t mbus;
    cam_bus_ops_t bus;
    mock_osal_t mosal;
    cam_osal_ops_t osal;
    setup_ov7725(&dev, &mbus, &bus, &mosal, &osal, true);

    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_reset(&dev));
    TEST_ASSERT_TRUE(dev.initialized);
    TEST_ASSERT_EQUAL_UINT16(640u, dev.width);
    TEST_ASSERT_EQUAL_UINT16(480u, dev.height);
    TEST_ASSERT_EQUAL_INT(CAM_PIXFMT_RGB565_BE, dev.pixfmt);

    /* Verify PWDN/RESET pin sequence. */
    TEST_ASSERT_EQUAL_UINT32(1u, mbus.pwdn_calls);
    TEST_ASSERT_FALSE(mbus.last_pwdn);
    TEST_ASSERT_TRUE(mbus.reset_high_seen);
    TEST_ASSERT_TRUE(mbus.reset_low_seen);
    TEST_ASSERT_FALSE(mbus.last_reset);

    /* First write must be software reset COM7 = 0x80. */
    TEST_ASSERT_TRUE(mbus.log_count > 10u);
    TEST_ASSERT_EQUAL_HEX8(OV7725_REG_COM7, mbus.log[0].reg);
    TEST_ASSERT_EQUAL_HEX8(OV7725_COM7_RESET, mbus.log[0].val);

    /* Hardware regression check: DSP_CTRL4 must be 0x00, not 0x48 (which suppresses HREF). */
    uint8_t dsp4 = 0xFFu;
    TEST_ASSERT_TRUE(mock_bus_last_write_to(&mbus, OV7725_REG_DSP_CTRL4, &dsp4));
    TEST_ASSERT_EQUAL_HEX8(0x00u, dsp4);

    /* COM7 = OUT_RGB | RGB_565 (0x06), COM10 = VSYNC_NEG (0x02), no write to 0xFF. */
    TEST_ASSERT_EQUAL_HEX8(0x06u, mbus.regs[OV7725_REG_COM7]);
    TEST_ASSERT_EQUAL_HEX8(OV7725_COM10_VSYNC_NEG, mbus.regs[OV7725_REG_COM10]);
    TEST_ASSERT_FALSE(mock_bus_any_write_to(&mbus, 0xFFu));
    TEST_ASSERT_TRUE(mosal.total_delay_ms >= 300u);
}

/** @brief Verify reset succeeds when optional PWDN and RESET pin callbacks are absent. */
static void test_ov7725_reset_without_optional_pins(void)
{
    ov7725_dev_t dev;
    mock_bus_t mbus;
    cam_bus_ops_t bus;
    mock_osal_t mosal;
    cam_osal_ops_t osal;
    setup_ov7725(&dev, &mbus, &bus, &mosal, &osal, false);

    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_reset(&dev));
    TEST_ASSERT_TRUE(dev.initialized);
    TEST_ASSERT_EQUAL_UINT32(0u, mbus.pwdn_calls);
    TEST_ASSERT_EQUAL_UINT32(0u, mbus.reset_calls);
}

/** @brief Verify reset propagates bus write errors and leaves initialized cleared. */
static void test_ov7725_reset_propagates_write_error(void)
{
    ov7725_dev_t dev;
    mock_bus_t mbus;
    cam_bus_ops_t bus;
    mock_osal_t mosal;
    cam_osal_ops_t osal;
    setup_ov7725(&dev, &mbus, &bus, &mosal, &osal, false);

    mbus.fail_write_on_call = 5u;
    TEST_ASSERT_EQUAL_INT(CAM_ERR_BUS_IO, ov7725_reset(&dev));
    TEST_ASSERT_FALSE(dev.initialized);
}

/** @brief Verify RGB565_BE selection clears the full COM7 format mask while preserving resolution and DSP_CTRL4[2]. */
static void test_ov7725_set_pixformat_rgb565_clears_full_com7_fmt_mask(void)
{
    ov7725_dev_t dev;
    mock_bus_t mbus;
    cam_bus_ops_t bus;
    mock_osal_t mosal;
    cam_osal_ops_t osal;
    setup_ov7725(&dev, &mbus, &bus, &mosal, &osal, false);

    /* Regression check: transitioning from QVGA (0x40) + RGB444 (0x0C) to RGB565 must yield 0x46. */
    mbus.regs[OV7725_REG_COM7]      = 0x4Cu;
    mbus.regs[OV7725_REG_DSP_CTRL4] = 0x04u; /* Bit 2 (AEC sel) must be preserved. */

    cam_sync_cfg_t sync;
    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_set_pixformat(&dev, CAM_PIXFMT_RGB565_BE, &sync));
    TEST_ASSERT_EQUAL_HEX8(0x46u, mbus.regs[OV7725_REG_COM7]);
    TEST_ASSERT_EQUAL_HEX8(0x04u, mbus.regs[OV7725_REG_DSP_CTRL4]);
    TEST_ASSERT_EQUAL_UINT8(8u, sync.bus_width_bits);
    TEST_ASSERT_FALSE(sync.byte_skip_enable);
    TEST_ASSERT_EQUAL_INT(CAM_PCLK_RISING, sync.pclk_edge);
    TEST_ASSERT_EQUAL_INT(CAM_POL_INACTIVE_LOW, sync.hsync_pol);
    TEST_ASSERT_EQUAL_INT(CAM_POL_INACTIVE_LOW, sync.vsync_pol);
}

/** @brief Verify YUV422 YUYV and UYVY byte-order bit configuration in COM3 and DSP_CTRL3. */
static void test_ov7725_set_pixformat_yuv422_yuyv_and_uyvy_order(void)
{
    ov7725_dev_t dev;
    mock_bus_t mbus;
    cam_bus_ops_t bus;
    mock_osal_t mosal;
    cam_osal_ops_t osal;
    setup_ov7725(&dev, &mbus, &bus, &mosal, &osal, false);

    mbus.regs[OV7725_REG_COM3]      = OV7725_COM3_SWAP_YUV;
    mbus.regs[OV7725_REG_DSP_CTRL3] = OV7725_DSP_CTRL3_UV_SWAP;

    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_set_pixformat(&dev, CAM_PIXFMT_YUV422_YUYV, NULL));
    TEST_ASSERT_BITS_LOW(OV7725_COM3_SWAP_YUV, mbus.regs[OV7725_REG_COM3]);
    TEST_ASSERT_BITS_LOW(OV7725_DSP_CTRL3_UV_SWAP, mbus.regs[OV7725_REG_DSP_CTRL3]);
    TEST_ASSERT_BITS(OV7725_COM7_FMT_MASK, OV7725_COM7_OUT_YUV, mbus.regs[OV7725_REG_COM7]);

    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_set_pixformat(&dev, CAM_PIXFMT_YUV422_UYVY, NULL));
    TEST_ASSERT_BITS_HIGH(OV7725_COM3_SWAP_YUV, mbus.regs[OV7725_REG_COM3]);
    TEST_ASSERT_BITS_LOW(OV7725_DSP_CTRL3_UV_SWAP, mbus.regs[OV7725_REG_DSP_CTRL3]);
}

/** @brief Verify GRAY8 selection configures YUYV output and enables DCMI byte-skip mode. */
static void test_ov7725_set_pixformat_gray8_enables_dcmi_byte_skip(void)
{
    ov7725_dev_t dev;
    mock_bus_t mbus;
    cam_bus_ops_t bus;
    mock_osal_t mosal;
    cam_osal_ops_t osal;
    setup_ov7725(&dev, &mbus, &bus, &mosal, &osal, false);

    cam_sync_cfg_t sync;
    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_set_pixformat(&dev, CAM_PIXFMT_GRAY8, &sync));
    TEST_ASSERT_TRUE(sync.byte_skip_enable);
    TEST_ASSERT_EQUAL_UINT8(0u, sync.byte_skip_start);
    TEST_ASSERT_BITS_LOW(OV7725_COM3_SWAP_YUV, mbus.regs[OV7725_REG_COM3]);
    TEST_ASSERT_BITS_LOW(OV7725_DSP_CTRL3_UV_SWAP, mbus.regs[OV7725_REG_DSP_CTRL3]);
}

/** @brief Verify Bayer RAW8 configuration updates COM7 and DSP_CTRL4 with byte skip disabled. */
static void test_ov7725_set_pixformat_bayer_raw8(void)
{
    ov7725_dev_t dev;
    mock_bus_t mbus;
    cam_bus_ops_t bus;
    mock_osal_t mosal;
    cam_osal_ops_t osal;
    setup_ov7725(&dev, &mbus, &bus, &mosal, &osal, false);

    mbus.regs[OV7725_REG_DSP_CTRL4] = 0x04u;
    cam_sync_cfg_t sync;
    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_set_pixformat(&dev, CAM_PIXFMT_BAYER_RAW8, &sync));
    TEST_ASSERT_BITS(OV7725_COM7_FMT_MASK, OV7725_COM7_OUT_P_BAYER, mbus.regs[OV7725_REG_COM7]);
    TEST_ASSERT_EQUAL_HEX8(0x06u, mbus.regs[OV7725_REG_DSP_CTRL4]);
    TEST_ASSERT_FALSE(sync.byte_skip_enable);
}

/** @brief Verify unsupported and invalid pixel formats return CAM_ERR_NOT_SUPPORTED. */
static void test_ov7725_set_pixformat_rejects_unsupported(void)
{
    ov7725_dev_t dev;
    mock_bus_t mbus;
    cam_bus_ops_t bus;
    mock_osal_t mosal;
    cam_osal_ops_t osal;
    setup_ov7725(&dev, &mbus, &bus, &mosal, &osal, false);

    TEST_ASSERT_EQUAL_INT(CAM_ERR_NOT_SUPPORTED,
                          ov7725_set_pixformat(&dev, CAM_PIXFMT_RGB565_LE, NULL));
    TEST_ASSERT_EQUAL_INT(CAM_ERR_NOT_SUPPORTED,
                          ov7725_set_pixformat(&dev, CAM_PIXFMT_INVALID, NULL));
}

/** @brief Verify QVGA and VGA timing window and scaler register programming. */
static void test_ov7725_set_framesize_qvga_and_vga_windows(void)
{
    ov7725_dev_t dev;
    mock_bus_t mbus;
    cam_bus_ops_t bus;
    mock_osal_t mosal;
    cam_osal_ops_t osal;
    setup_ov7725(&dev, &mbus, &bus, &mosal, &osal, false);

    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_set_framesize(&dev, 320u, 240u));
    TEST_ASSERT_BITS_HIGH(OV7725_COM7_RES_QVGA, mbus.regs[OV7725_REG_COM7]);
    TEST_ASSERT_EQUAL_HEX8(0x3Fu, mbus.regs[OV7725_REG_HSTART]);
    TEST_ASSERT_EQUAL_HEX8(0x50u, mbus.regs[OV7725_REG_HSIZE]);
    TEST_ASSERT_EQUAL_HEX8(0x03u, mbus.regs[OV7725_REG_VSTART]);
    TEST_ASSERT_EQUAL_HEX8(0x78u, mbus.regs[OV7725_REG_VSIZE]);
    TEST_ASSERT_EQUAL_HEX8(0x50u, mbus.regs[OV7725_REG_HOUTSIZE]);
    TEST_ASSERT_EQUAL_HEX8(0x78u, mbus.regs[OV7725_REG_VOUTSIZE]);
    TEST_ASSERT_EQUAL_HEX8(0xFFu, mbus.regs[OV7725_REG_DSPAUTO]);

    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_set_framesize(&dev, 640u, 480u));
    TEST_ASSERT_BITS_LOW(OV7725_COM7_RES_MASK, mbus.regs[OV7725_REG_COM7]);
    TEST_ASSERT_EQUAL_HEX8(0x23u, mbus.regs[OV7725_REG_HSTART]);
    TEST_ASSERT_EQUAL_HEX8(0xA0u, mbus.regs[OV7725_REG_HSIZE]);
    TEST_ASSERT_EQUAL_HEX8(0x07u, mbus.regs[OV7725_REG_VSTART]);
    TEST_ASSERT_EQUAL_HEX8(0xF0u, mbus.regs[OV7725_REG_VSIZE]);
    TEST_ASSERT_EQUAL_HEX8(0xF3u, mbus.regs[OV7725_REG_DSPAUTO]);
    TEST_ASSERT_EQUAL_HEX8(0x00u, mbus.regs[OV7725_REG_SCAL0]);
    TEST_ASSERT_EQUAL_HEX8(0x40u, mbus.regs[OV7725_REG_SCAL1]);
    TEST_ASSERT_EQUAL_HEX8(0x40u, mbus.regs[OV7725_REG_SCAL2]);
}

/** @brief Verify odd frame dimension LSB encoding in EXHCH and rejection of out-of-range dimensions. */
static void test_ov7725_set_framesize_odd_lsb_and_bounds(void)
{
    ov7725_dev_t dev;
    mock_bus_t mbus;
    cam_bus_ops_t bus;
    mock_osal_t mosal;
    cam_osal_ops_t osal;
    setup_ov7725(&dev, &mbus, &bus, &mosal, &osal, false);

    mbus.regs[OV7725_REG_EXHCH] = 0xA0u; /* Upper dummy-pixel bits must be preserved. */
    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_set_framesize(&dev, 123u, 45u));
    TEST_ASSERT_EQUAL_HEX8((uint8_t)(123u >> 2), mbus.regs[OV7725_REG_HOUTSIZE]);
    TEST_ASSERT_EQUAL_HEX8((uint8_t)(45u >> 1), mbus.regs[OV7725_REG_VOUTSIZE]);
    TEST_ASSERT_EQUAL_HEX8(0xA7u, mbus.regs[OV7725_REG_EXHCH]);

    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG, ov7725_set_framesize(&dev, 0u, 240u));
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG, ov7725_set_framesize(&dev, 320u, 0u));
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG, ov7725_set_framesize(&dev, 641u, 240u));
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG, ov7725_set_framesize(&dev, 320u, 481u));
}

/** @brief Verify vertical start realignment occurs only when vflip changes state. */
static void test_ov7725_mirror_flip_realigns_only_on_vflip_change(void)
{
    ov7725_dev_t dev;
    mock_bus_t mbus;
    cam_bus_ops_t bus;
    mock_osal_t mosal;
    cam_osal_ops_t osal;
    setup_ov7725(&dev, &mbus, &bus, &mosal, &osal, false);

    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_set_framesize(&dev, 320u, 240u));
    mbus.log_count = 0u;

    /* Only hmirror changes; window registers must not be rewritten. */
    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_set_mirror_flip(&dev, true, false));
    TEST_ASSERT_BITS_HIGH(OV7725_COM3_HMIRROR, mbus.regs[OV7725_REG_COM3]);
    TEST_ASSERT_BITS_LOW(OV7725_COM3_VFLIP, mbus.regs[OV7725_REG_COM3]);
    TEST_ASSERT_EQUAL_UINT32(0u, mock_bus_count_writes_to(&mbus, OV7725_REG_VSTART));

    /* Enabling vflip updates HREF[6] and sets VSTART = 0x03 - 1 = 0x02. */
    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_set_mirror_flip(&dev, true, true));
    TEST_ASSERT_BITS_HIGH(OV7725_COM3_HMIRROR | OV7725_COM3_VFLIP, mbus.regs[OV7725_REG_COM3]);
    TEST_ASSERT_BITS_HIGH(OV7725_HREF_VFLIP_ALIGN, mbus.regs[OV7725_REG_HREF]);
    TEST_ASSERT_EQUAL_HEX8(0x02u, mbus.regs[OV7725_REG_VSTART]);
}

/** @brief Verify test-pattern toggling preserves unrelated DSP_CTRL3 bits. */
static void test_ov7725_test_pattern_preserves_dsp_ctrl3_bits(void)
{
    ov7725_dev_t dev;
    mock_bus_t mbus;
    cam_bus_ops_t bus;
    mock_osal_t mosal;
    cam_osal_ops_t osal;
    setup_ov7725(&dev, &mbus, &bus, &mosal, &osal, false);

    mbus.regs[OV7725_REG_DSP_CTRL3] = 0x80u;
    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_set_test_pattern(&dev, true));
    TEST_ASSERT_EQUAL_HEX8(0xA0u, mbus.regs[OV7725_REG_DSP_CTRL3]);
    TEST_ASSERT_TRUE(dev.test_pattern);

    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_set_test_pattern(&dev, false));
    TEST_ASSERT_EQUAL_HEX8(0x80u, mbus.regs[OV7725_REG_DSP_CTRL3]);
    TEST_ASSERT_FALSE(dev.test_pattern);
}

/** @brief Verify standby uses hardware PWDN when available, falling back to COM2 soft sleep otherwise. */
static void test_ov7725_standby_prefers_pwdn_else_soft_sleep(void)
{
    ov7725_dev_t dev;
    mock_bus_t mbus;
    cam_bus_ops_t bus;
    mock_osal_t mosal;
    cam_osal_ops_t osal;

    /* With hardware PWDN pin available. */
    setup_ov7725(&dev, &mbus, &bus, &mosal, &osal, true);
    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_set_standby(&dev, true));
    TEST_ASSERT_EQUAL_UINT32(1u, mbus.pwdn_calls);
    TEST_ASSERT_TRUE(mbus.last_pwdn);
    TEST_ASSERT_FALSE(mock_bus_any_write_to(&mbus, OV7725_REG_COM2));

    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_set_standby(&dev, false));
    TEST_ASSERT_FALSE(mbus.last_pwdn);

    /* Without hardware PWDN pin (SB1 open): use COM2_SOFT_SLEEP while preserving drive[1:0]. */
    setup_ov7725(&dev, &mbus, &bus, &mosal, &osal, false);
    mbus.regs[OV7725_REG_COM2] = OV7725_COM2_OUT_DRIVE_4X;
    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_set_standby(&dev, true));
    TEST_ASSERT_EQUAL_HEX8((uint8_t)(OV7725_COM2_SOFT_SLEEP | OV7725_COM2_OUT_DRIVE_4X),
                           mbus.regs[OV7725_REG_COM2]);
    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_set_standby(&dev, false));
    TEST_ASSERT_EQUAL_HEX8(OV7725_COM2_OUT_DRIVE_4X, mbus.regs[OV7725_REG_COM2]);
}

/** @brief Verify clock prescaler/PLL validation and COM8 auto-control flag updates. */
static void test_ov7725_set_clock_and_auto_controls(void)
{
    ov7725_dev_t dev;
    mock_bus_t mbus;
    cam_bus_ops_t bus;
    mock_osal_t mosal;
    cam_osal_ops_t osal;
    setup_ov7725(&dev, &mbus, &bus, &mosal, &osal, false);

    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG, ov7725_set_clock(&dev, 0x81u, 0x41u));

    mbus.regs[OV7725_REG_COM4] = 0x11u;
    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_set_clock(&dev, 0x83u, OV7725_COM4_PLL_6X));
    TEST_ASSERT_EQUAL_HEX8(0x83u, mbus.regs[OV7725_REG_CLKRC]);
    TEST_ASSERT_EQUAL_HEX8((uint8_t)(OV7725_COM4_PLL_6X | 0x11u), mbus.regs[OV7725_REG_COM4]);

    mbus.regs[OV7725_REG_COM8] = 0xF8u;
    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_set_auto_controls(&dev, true, false, true));
    TEST_ASSERT_EQUAL_HEX8(0xFDu, mbus.regs[OV7725_REG_COM8]);
}

/** @brief Verify apply_config writes frame size once and enforces the register settling delay. */
static void test_ov7725_apply_config_single_framesize_and_settling_delay(void)
{
    ov7725_dev_t dev;
    mock_bus_t mbus;
    cam_bus_ops_t bus;
    mock_osal_t mosal;
    cam_osal_ops_t osal;
    setup_ov7725(&dev, &mbus, &bus, &mosal, &osal, false);

    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_reset(&dev));
    mbus.log_count       = 0u;
    mosal.total_delay_ms = 0u;

    cam_config_t cfg = {
        .width        = 320u,
        .height       = 240u,
        .pixfmt       = CAM_PIXFMT_RGB565_BE,
        .mode         = CAM_MODE_CONTINUOUS,
        .fps_div      = CAM_FPS_DIV_1,
        .crop         = { false, 0u, 0u, 0u, 0u },
        .hmirror      = true,
        .vflip        = true,
        .test_pattern = true
    };
    cam_sync_cfg_t sync;
    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_apply_config(&dev, &cfg, &sync));

    /* Output window size must be written exactly once. */
    TEST_ASSERT_EQUAL_UINT32(1u, mock_bus_count_writes_to(&mbus, OV7725_REG_HOUTSIZE));
    TEST_ASSERT_EQUAL_HEX8(0x00u, mbus.regs[OV7725_REG_DSP_CTRL4]);
    TEST_ASSERT_EQUAL_HEX8(0x46u, mbus.regs[OV7725_REG_COM7]);
    TEST_ASSERT_BITS_HIGH(OV7725_DSP_CTRL3_CBAR_EN, mbus.regs[OV7725_REG_DSP_CTRL3]);
    TEST_ASSERT_BITS_HIGH(OV7725_COM3_HMIRROR | OV7725_COM3_VFLIP, mbus.regs[OV7725_REG_COM3]);
    TEST_ASSERT_EQUAL_HEX8(0x02u, mbus.regs[OV7725_REG_VSTART]);

    /* Regression check (t_S:REG): mode change must include a stabilization delay >= 150 ms. */
    TEST_ASSERT_TRUE(mosal.total_delay_ms >= 150u);
}

/** @brief Verify cam_sensor_ops_t vtable binding dispatches all operations to the OV7725 driver. */
static void test_ov7725_bind_sensor_ops_dispatches_via_vtable(void)
{
    ov7725_dev_t dev;
    mock_bus_t mbus;
    cam_bus_ops_t bus;
    mock_osal_t mosal;
    cam_osal_ops_t osal;
    cam_sensor_ops_t ops;

    setup_ov7725(&dev, &mbus, &bus, &mosal, &osal, true);
    TEST_ASSERT_EQUAL_INT(CAM_OK, ov7725_bind_sensor_ops(&dev, &ops));

    uint16_t mid = 0u, did = 0u;
    TEST_ASSERT_EQUAL_INT(CAM_OK, ops.probe(ops.ctx, &mid, &did));
    TEST_ASSERT_EQUAL_HEX16(0x7FA2u, mid);
    TEST_ASSERT_EQUAL_INT(CAM_OK, ops.reset(ops.ctx));
    TEST_ASSERT_EQUAL_INT(CAM_OK, ops.set_test_pattern(ops.ctx, true));
    TEST_ASSERT_EQUAL_INT(CAM_OK, ops.set_mirror_flip(ops.ctx, true, true));
    TEST_ASSERT_EQUAL_INT(CAM_OK, ops.set_standby(ops.ctx, true));
    TEST_ASSERT_TRUE(mbus.last_pwdn);
}

/** @brief Execute the OV7725 driver Unity test suite. */
void run_test_ov7725(void)
{
    RUN_TEST(test_ov7725_init_ctx_defaults_and_null_guards);
    RUN_TEST(test_ov7725_probe_valid_id_and_no_bank_write);
    RUN_TEST(test_ov7725_probe_rejects_bad_mid_and_did);
    RUN_TEST(test_ov7725_probe_propagates_bus_error);
    RUN_TEST(test_ov7725_reset_loads_safe_dsp_ctrl4_and_sequences_pins);
    RUN_TEST(test_ov7725_reset_without_optional_pins);
    RUN_TEST(test_ov7725_reset_propagates_write_error);
    RUN_TEST(test_ov7725_set_pixformat_rgb565_clears_full_com7_fmt_mask);
    RUN_TEST(test_ov7725_set_pixformat_yuv422_yuyv_and_uyvy_order);
    RUN_TEST(test_ov7725_set_pixformat_gray8_enables_dcmi_byte_skip);
    RUN_TEST(test_ov7725_set_pixformat_bayer_raw8);
    RUN_TEST(test_ov7725_set_pixformat_rejects_unsupported);
    RUN_TEST(test_ov7725_set_framesize_qvga_and_vga_windows);
    RUN_TEST(test_ov7725_set_framesize_odd_lsb_and_bounds);
    RUN_TEST(test_ov7725_mirror_flip_realigns_only_on_vflip_change);
    RUN_TEST(test_ov7725_test_pattern_preserves_dsp_ctrl3_bits);
    RUN_TEST(test_ov7725_standby_prefers_pwdn_else_soft_sleep);
    RUN_TEST(test_ov7725_set_clock_and_auto_controls);
    RUN_TEST(test_ov7725_apply_config_single_framesize_and_settling_delay);
    RUN_TEST(test_ov7725_bind_sensor_ops_dispatches_via_vtable);
}