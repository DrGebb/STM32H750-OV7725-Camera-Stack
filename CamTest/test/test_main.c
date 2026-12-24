/**
 * @file    test_main.c
 * @brief   Unity test runner entry point (CameraTests) for Arm FVP Cortex-M7.
 *
 * Total: 61 tests
 *  - test_cam_types.c       :  4
 *  - test_cam_frame_pool.c  : 17
 *  - test_ov7725.c          : 20
 *  - test_cam_service.c     : 20
 */

#include "unity.h"

/** @brief Execute the cam_types test suite. */
extern void run_test_cam_types(void);
/** @brief Execute the cam_frame_pool test suite. */
extern void run_test_cam_frame_pool(void);
/** @brief Execute the OV7725 sensor driver test suite. */
extern void run_test_ov7725(void);
/** @brief Execute the cam_service test suite. */
extern void run_test_cam_service(void);

/** @brief Unity per-test setup hook. */
void setUp(void)
{
    /* Each test initializes its own local or module-scoped fixtures. */
}

/** @brief Unity per-test teardown hook. */
void tearDown(void)
{
}

/**
 * @brief  Test runner entry point.
 * @return 0 if all tests pass, 1 otherwise.
 */
int main(void)
{
    UNITY_BEGIN();

    run_test_cam_types();
    run_test_cam_frame_pool();
    run_test_ov7725();
    run_test_cam_service();

    return (UNITY_END() == 0) ? 0 : 1;
}