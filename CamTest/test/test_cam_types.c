/**
 * @file    test_cam_types.c
 * @brief   Unity unit tests for base types and inline helpers in cam_types.h.
 */

#include "unity.h"
#include "cam_types.h"

/** @brief Verify cam_pixfmt_bpp returns 2 bytes per pixel for RGB565 and YUV422 formats. */
static void test_pixfmt_bpp_two_byte_formats(void)
{
    TEST_ASSERT_EQUAL_UINT8(2u, cam_pixfmt_bpp(CAM_PIXFMT_RGB565_BE));
    TEST_ASSERT_EQUAL_UINT8(2u, cam_pixfmt_bpp(CAM_PIXFMT_RGB565_LE));
    TEST_ASSERT_EQUAL_UINT8(2u, cam_pixfmt_bpp(CAM_PIXFMT_YUV422_YUYV));
    TEST_ASSERT_EQUAL_UINT8(2u, cam_pixfmt_bpp(CAM_PIXFMT_YUV422_UYVY));
}

/** @brief Verify cam_pixfmt_bpp returns 1 byte per pixel for GRAY8 and Bayer RAW8 formats. */
static void test_pixfmt_bpp_one_byte_formats(void)
{
    TEST_ASSERT_EQUAL_UINT8(1u, cam_pixfmt_bpp(CAM_PIXFMT_GRAY8));
    TEST_ASSERT_EQUAL_UINT8(1u, cam_pixfmt_bpp(CAM_PIXFMT_BAYER_RAW8));
}

/** @brief Verify cam_pixfmt_bpp returns 0 for invalid and out-of-range pixel format values. */
static void test_pixfmt_bpp_invalid_returns_zero(void)
{
    TEST_ASSERT_EQUAL_UINT8(0u, cam_pixfmt_bpp(CAM_PIXFMT_INVALID));
    TEST_ASSERT_EQUAL_UINT8(0u, cam_pixfmt_bpp((cam_pixfmt_t)99));
}

/** @brief Verify cam_is_aligned behavior across aligned, unaligned, and zero-alignment inputs. */
static void test_is_aligned_checks_power_of_two_and_zero(void)
{
    TEST_ASSERT_TRUE(cam_is_aligned(0u, 32u));
    TEST_ASSERT_TRUE(cam_is_aligned(0x24000000u, 32u));
    TEST_ASSERT_TRUE(cam_is_aligned(0x24000020u, 32u));
    TEST_ASSERT_TRUE(cam_is_aligned(153600u, 32u));
    TEST_ASSERT_TRUE(cam_is_aligned(4u, 4u));

    TEST_ASSERT_FALSE(cam_is_aligned(0x24000004u, 32u));
    TEST_ASSERT_FALSE(cam_is_aligned(0x2400001Fu, 32u));
    TEST_ASSERT_FALSE(cam_is_aligned(3u, 4u));
    TEST_ASSERT_FALSE(cam_is_aligned(0x24000000u, 0u));
}

/** @brief Execute the cam_types Unity test suite. */
void run_test_cam_types(void)
{
    RUN_TEST(test_pixfmt_bpp_two_byte_formats);
    RUN_TEST(test_pixfmt_bpp_one_byte_formats);
    RUN_TEST(test_pixfmt_bpp_invalid_returns_zero);
    RUN_TEST(test_is_aligned_checks_power_of_two_and_zero);
}