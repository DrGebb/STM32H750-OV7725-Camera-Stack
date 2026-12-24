/**
 * @file    test_cam_frame_pool.c
 * @brief   Unity unit tests for the cam_frame_pool frame buffer pool.
 */

#include "unity.h"
#include "cam_frame_pool.h"
#include "test_mocks.h"
#include <string.h>

/** @brief Buffer capacity in bytes used across pool unit tests. */
#define POOL_TEST_CAP               (64u)

/** @brief Static aligned backing storage for test frame buffers. */
static uint8_t s_mem[CAM_POOL_MAX_BUFFERS][128] __attribute__((aligned(32)));

/**
 * @brief  Construct a populated frame metadata descriptor for testing.
 * @param[in] frame_id     Frame sequence identifier.
 * @param[in] bytes_valid  Valid payload length in bytes.
 * @return Initialized cam_frame_meta_t structure.
 */
static cam_frame_meta_t make_meta(uint32_t frame_id, uint32_t bytes_valid)
{
    cam_frame_meta_t m;
    m.bytes_valid  = bytes_valid;
    m.width        = 8u;
    m.height       = 4u;
    m.stride_bytes = 16u;
    m.format       = CAM_PIXFMT_RGB565_BE;
    m.frame_id     = frame_id;
    m.timestamp_ms = 1000u + frame_id;
    m.flags        = CAM_FRAME_FLAG_CROPPED;
    return m;
}

/** @brief Verify valid pool initialization with multiple aligned buffers. */
static void test_pool_init_valid_multi_buffers(void)
{
    cam_frame_pool_t pool;
    mock_osal_t mosal;
    cam_osal_ops_t osal;
    mock_osal_init(&mosal, &osal);

    uint8_t *bufs[3] = { s_mem[0], s_mem[1], s_mem[2] };
    cam_status_t st = cam_frame_pool_init(&pool, bufs, 3u, POOL_TEST_CAP,
                                          CAM_CACHE_LINE_BYTES, &osal);

    TEST_ASSERT_EQUAL_INT(CAM_OK, st);
    TEST_ASSERT_EQUAL_UINT8(3u, cam_frame_pool_count_in_state(&pool, CAM_BUF_STATE_FREE));
    TEST_ASSERT_EQUAL_UINT8(0u, cam_frame_pool_ready_count(&pool));
    TEST_ASSERT_EQUAL_UINT32(0u, cam_frame_pool_get_dropped(&pool));
    TEST_ASSERT_EQUAL_PTR(s_mem[0], cam_frame_pool_get_ptr(&pool, 0u));
    TEST_ASSERT_EQUAL_PTR(s_mem[1], cam_frame_pool_get_ptr(&pool, 1u));
    TEST_ASSERT_EQUAL_PTR(s_mem[2], cam_frame_pool_get_ptr(&pool, 2u));
    TEST_ASSERT_NULL(cam_frame_pool_get_ptr(&pool, 3u));
}

/** @brief Verify pool initialization rejects NULL pointers, zero capacity, and invalid counts. */
static void test_pool_init_rejects_null_and_bad_count(void)
{
    cam_frame_pool_t pool;
    uint8_t *bufs[2] = { s_mem[0], s_mem[1] };
    uint8_t *with_null[2] = { s_mem[0], NULL };

    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG,
                          cam_frame_pool_init(NULL, bufs, 2u, POOL_TEST_CAP, 0u, NULL));
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG,
                          cam_frame_pool_init(&pool, NULL, 2u, POOL_TEST_CAP, 0u, NULL));
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG,
                          cam_frame_pool_init(&pool, bufs, 0u, POOL_TEST_CAP, 0u, NULL));
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG,
                          cam_frame_pool_init(&pool, bufs, (uint8_t)(CAM_POOL_MAX_BUFFERS + 1u),
                                              POOL_TEST_CAP, 0u, NULL));
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG,
                          cam_frame_pool_init(&pool, bufs, 2u, 0u, 0u, NULL));
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG,
                          cam_frame_pool_init(&pool, with_null, 2u, POOL_TEST_CAP, 0u, NULL));
}

/** @brief Verify pool initialization rejects invalid alignment values and misaligned buffers. */
static void test_pool_init_rejects_bad_alignment(void)
{
    cam_frame_pool_t pool;
    uint8_t *aligned_bufs[2]   = { s_mem[0], s_mem[1] };
    uint8_t *unaligned_bufs[2] = { s_mem[0], &s_mem[1][4] };

    /* Alignment is not a power of two. */
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG,
                          cam_frame_pool_init(&pool, aligned_bufs, 2u, POOL_TEST_CAP, 12u, NULL));
    /* Buffer capacity is not a multiple of 32. */
    TEST_ASSERT_EQUAL_INT(CAM_ERR_ALIGNMENT,
                          cam_frame_pool_init(&pool, aligned_bufs, 2u, 60u, 32u, NULL));
    /* Address of the second buffer is not 32-byte aligned. */
    TEST_ASSERT_EQUAL_INT(CAM_ERR_ALIGNMENT,
                          cam_frame_pool_init(&pool, unaligned_bufs, 2u, POOL_TEST_CAP, 32u, NULL));
}

/** @brief Verify pool initialization rejects duplicate and overlapping buffer ranges. */
static void test_pool_init_rejects_duplicate_and_overlapping_buffers(void)
{
    cam_frame_pool_t pool;
    uint8_t *dup_bufs[2]     = { s_mem[0], s_mem[0] };
    uint8_t *overlap_bufs[2] = { s_mem[0], &s_mem[0][32] };

    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG,
                          cam_frame_pool_init(&pool, dup_bufs, 2u, POOL_TEST_CAP, 32u, NULL));
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG,
                          cam_frame_pool_init(&pool, overlap_bufs, 2u, POOL_TEST_CAP, 32u, NULL));
}

/** @brief Verify pool initialization permits zero alignment and a NULL OSAL interface. */
static void test_pool_init_allows_zero_align_and_null_osal(void)
{
    cam_frame_pool_t pool;
    uint8_t *bufs[2] = { &s_mem[0][3], &s_mem[1][5] };

    TEST_ASSERT_EQUAL_INT(CAM_OK,
                          cam_frame_pool_init(&pool, bufs, 2u, 37u, 0u, NULL));
    TEST_ASSERT_EQUAL_UINT8(2u, cam_frame_pool_count_in_state(&pool, CAM_BUF_STATE_FREE));
}

/** @brief Verify full buffer lifecycle: alloc, commit, acquire, metadata propagation, and release. */
static void test_pool_lifecycle_alloc_commit_acquire_release(void)
{
    cam_frame_pool_t pool;
    uint8_t *bufs[2] = { s_mem[0], s_mem[1] };
    TEST_ASSERT_EQUAL_INT(CAM_OK,
                          cam_frame_pool_init(&pool, bufs, 2u, POOL_TEST_CAP, 32u, NULL));

    uint8_t idx = 0xFFu;
    uint8_t *ptr = NULL;
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_alloc_for_dma(&pool, &idx, &ptr));
    TEST_ASSERT_EQUAL_UINT8(0u, idx);
    TEST_ASSERT_EQUAL_PTR(s_mem[0], ptr);
    TEST_ASSERT_EQUAL_UINT8(1u, cam_frame_pool_count_in_state(&pool, CAM_BUF_STATE_DMA));
    TEST_ASSERT_EQUAL_UINT8(1u, cam_frame_pool_count_in_state(&pool, CAM_BUF_STATE_FREE));

    cam_frame_meta_t meta = make_meta(42u, POOL_TEST_CAP);
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_commit_dma(&pool, idx, &meta));
    TEST_ASSERT_EQUAL_UINT8(1u, cam_frame_pool_ready_count(&pool));
    TEST_ASSERT_EQUAL_UINT8(1u, cam_frame_pool_count_in_state(&pool, CAM_BUF_STATE_READY));

    cam_frame_t frame;
    (void)memset(&frame, 0, sizeof(frame));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_acquire_ready(&pool, &frame));
    TEST_ASSERT_EQUAL_PTR(s_mem[0], frame.data);
    TEST_ASSERT_EQUAL_UINT32(POOL_TEST_CAP, frame.capacity);
    TEST_ASSERT_EQUAL_UINT32(POOL_TEST_CAP, frame.bytes_valid);
    TEST_ASSERT_EQUAL_UINT16(8u, frame.width);
    TEST_ASSERT_EQUAL_UINT16(4u, frame.height);
    TEST_ASSERT_EQUAL_UINT16(16u, frame.stride_bytes);
    TEST_ASSERT_EQUAL_INT(CAM_PIXFMT_RGB565_BE, frame.format);
    TEST_ASSERT_EQUAL_UINT32(42u, frame.frame_id);
    TEST_ASSERT_EQUAL_UINT32(1042u, frame.timestamp_ms);
    TEST_ASSERT_EQUAL_HEX32(CAM_FRAME_FLAG_CROPPED, frame.flags);
    TEST_ASSERT_EQUAL_UINT8(idx, frame.pool_index);
    TEST_ASSERT_EQUAL_UINT8(1u, cam_frame_pool_count_in_state(&pool, CAM_BUF_STATE_IN_USE));

    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_release(&pool, &frame));
    TEST_ASSERT_EQUAL_UINT8(2u, cam_frame_pool_count_in_state(&pool, CAM_BUF_STATE_FREE));
}

/** @brief Verify FIFO ordering of ready frames across three buffers. */
static void test_pool_fifo_ordering_with_three_buffers(void)
{
    cam_frame_pool_t pool;
    uint8_t *bufs[3] = { s_mem[0], s_mem[1], s_mem[2] };
    TEST_ASSERT_EQUAL_INT(CAM_OK,
                          cam_frame_pool_init(&pool, bufs, 3u, POOL_TEST_CAP, 32u, NULL));

    uint8_t idx[3] = { 0u };
    for (uint8_t i = 0u; i < 3u; i++) {
        TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_alloc_for_dma(&pool, &idx[i], NULL));
        cam_frame_meta_t meta = make_meta((uint32_t)(10u * (i + 1u)), POOL_TEST_CAP);
        TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_commit_dma(&pool, idx[i], &meta));
    }

    TEST_ASSERT_EQUAL_UINT8(3u, cam_frame_pool_ready_count(&pool));

    for (uint32_t expected = 10u; expected <= 30u; expected += 10u) {
        cam_frame_t frame;
        TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_acquire_ready(&pool, &frame));
        TEST_ASSERT_EQUAL_UINT32(expected, frame.frame_id);
        TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_release(&pool, &frame));
    }
    TEST_ASSERT_EQUAL_UINT8(0u, cam_frame_pool_ready_count(&pool));
}

/** @brief Verify FIFO ring-buffer wraparound across multiple allocation cycles. */
static void test_pool_fifo_wraparound_across_cycles(void)
{
    cam_frame_pool_t pool;
    uint8_t *bufs[3] = { s_mem[0], s_mem[1], s_mem[2] };
    TEST_ASSERT_EQUAL_INT(CAM_OK,
                          cam_frame_pool_init(&pool, bufs, 3u, POOL_TEST_CAP, 32u, NULL));

    for (uint32_t id = 1u; id <= 10u; id++) {
        uint8_t idx = 0u;
        TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_alloc_for_dma(&pool, &idx, NULL));
        cam_frame_meta_t meta = make_meta(id, 32u);
        TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_commit_dma(&pool, idx, &meta));

        cam_frame_t frame;
        TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_acquire_ready(&pool, &frame));
        TEST_ASSERT_EQUAL_UINT32(id, frame.frame_id);
        TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_release(&pool, &frame));
    }
    TEST_ASSERT_EQUAL_UINT8(3u, cam_frame_pool_count_in_state(&pool, CAM_BUF_STATE_FREE));
}

/** @brief Verify DMA allocation returns CAM_ERR_NO_MEM when no FREE slots remain. */
static void test_pool_alloc_returns_no_mem_when_exhausted(void)
{
    cam_frame_pool_t pool;
    uint8_t *bufs[2] = { s_mem[0], s_mem[1] };
    TEST_ASSERT_EQUAL_INT(CAM_OK,
                          cam_frame_pool_init(&pool, bufs, 2u, POOL_TEST_CAP, 32u, NULL));

    uint8_t idx = 0u;
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_alloc_for_dma(&pool, &idx, NULL));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_alloc_for_dma(&pool, &idx, NULL));
    TEST_ASSERT_EQUAL_INT(CAM_ERR_NO_MEM, cam_frame_pool_alloc_for_dma(&pool, &idx, NULL));
}

/** @brief Verify acquire returns CAM_ERR_EMPTY when no READY frames are available. */
static void test_pool_acquire_returns_empty_when_no_ready(void)
{
    cam_frame_pool_t pool;
    uint8_t *bufs[2] = { s_mem[0], s_mem[1] };
    TEST_ASSERT_EQUAL_INT(CAM_OK,
                          cam_frame_pool_init(&pool, bufs, 2u, POOL_TEST_CAP, 32u, NULL));

    cam_frame_t frame;
    TEST_ASSERT_EQUAL_INT(CAM_ERR_EMPTY, cam_frame_pool_acquire_ready(&pool, &frame));

    uint8_t idx = 0u;
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_alloc_for_dma(&pool, &idx, NULL));
    TEST_ASSERT_EQUAL_INT(CAM_ERR_EMPTY, cam_frame_pool_acquire_ready(&pool, &frame));
}

/** @brief Verify reclaiming the oldest READY frame drops it and increments the drop counter. */
static void test_pool_reclaim_oldest_ready_drops_oldest_and_counts(void)
{
    cam_frame_pool_t pool;
    uint8_t *bufs[2] = { s_mem[0], s_mem[1] };
    TEST_ASSERT_EQUAL_INT(CAM_OK,
                          cam_frame_pool_init(&pool, bufs, 2u, POOL_TEST_CAP, 32u, NULL));

    uint8_t idx0 = 0u, idx1 = 0u;
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_alloc_for_dma(&pool, &idx0, NULL));
    cam_frame_meta_t m1 = make_meta(1u, 32u);
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_commit_dma(&pool, idx0, &m1));

    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_alloc_for_dma(&pool, &idx1, NULL));
    cam_frame_meta_t m2 = make_meta(2u, 32u);
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_commit_dma(&pool, idx1, &m2));

    uint8_t reclaimed = 0xFFu;
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_reclaim_oldest_ready(&pool, &reclaimed));
    TEST_ASSERT_EQUAL_UINT8(idx0, reclaimed);
    TEST_ASSERT_EQUAL_UINT32(1u, cam_frame_pool_get_dropped(&pool));
    TEST_ASSERT_EQUAL_UINT8(1u, cam_frame_pool_ready_count(&pool));

    cam_frame_t frame;
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_acquire_ready(&pool, &frame));
    TEST_ASSERT_EQUAL_UINT32(2u, frame.frame_id);
}

/** @brief Verify reclaiming from an empty READY queue returns CAM_ERR_EMPTY without incrementing drops. */
static void test_pool_reclaim_empty_returns_empty_without_counting(void)
{
    cam_frame_pool_t pool;
    uint8_t *bufs[2] = { s_mem[0], s_mem[1] };
    TEST_ASSERT_EQUAL_INT(CAM_OK,
                          cam_frame_pool_init(&pool, bufs, 2u, POOL_TEST_CAP, 32u, NULL));

    TEST_ASSERT_EQUAL_INT(CAM_ERR_EMPTY, cam_frame_pool_reclaim_oldest_ready(&pool, NULL));
    TEST_ASSERT_EQUAL_UINT32(0u, cam_frame_pool_get_dropped(&pool));
}

/** @brief Verify aborting a DMA slot returns it to FREE and rejects invalid repeat or out-of-range aborts. */
static void test_pool_abort_dma_returns_slot_to_free(void)
{
    cam_frame_pool_t pool;
    uint8_t *bufs[2] = { s_mem[0], s_mem[1] };
    TEST_ASSERT_EQUAL_INT(CAM_OK,
                          cam_frame_pool_init(&pool, bufs, 2u, POOL_TEST_CAP, 32u, NULL));

    uint8_t idx = 0u;
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_alloc_for_dma(&pool, &idx, NULL));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_abort_dma(&pool, idx));
    TEST_ASSERT_EQUAL_UINT8(2u, cam_frame_pool_count_in_state(&pool, CAM_BUF_STATE_FREE));
    TEST_ASSERT_EQUAL_UINT8(0u, cam_frame_pool_ready_count(&pool));

    /* Repeated abort on a FREE slot is invalid. */
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_STATE, cam_frame_pool_abort_dma(&pool, idx));
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG, cam_frame_pool_abort_dma(&pool, 2u));
}

/** @brief Verify invalid commit and release operations are rejected. */
static void test_pool_rejects_invalid_commit_and_release(void)
{
    cam_frame_pool_t pool;
    uint8_t *bufs[2] = { s_mem[0], s_mem[1] };
    TEST_ASSERT_EQUAL_INT(CAM_OK,
                          cam_frame_pool_init(&pool, bufs, 2u, POOL_TEST_CAP, 32u, NULL));

    cam_frame_meta_t good = make_meta(1u, POOL_TEST_CAP);
    cam_frame_meta_t big  = make_meta(2u, POOL_TEST_CAP + 4u);

    /* Commit on FREE slot, capacity exceeded, and index out of range. */
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_STATE, cam_frame_pool_commit_dma(&pool, 0u, &good));
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG, cam_frame_pool_commit_dma(&pool, 0u, &big));
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG, cam_frame_pool_commit_dma(&pool, 2u, &good));

    /* Acquire a valid frame. */
    uint8_t idx = 0u;
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_alloc_for_dma(&pool, &idx, NULL));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_commit_dma(&pool, idx, &good));
    cam_frame_t frame;
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_acquire_ready(&pool, &frame));

    /* Mismatched data pointer. */
    cam_frame_t wrong = frame;
    wrong.data = s_mem[1];
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_STATE, cam_frame_pool_release(&pool, &wrong));

    /* Pool index out of range. */
    wrong = frame;
    wrong.pool_index = 2u;
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_ARG, cam_frame_pool_release(&pool, &wrong));

    /* Initial release succeeds; repeated release (double-release) is rejected. */
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_release(&pool, &frame));
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_STATE, cam_frame_pool_release(&pool, &frame));
}

/** @brief Verify reset restores all slots to FREE, clears the FIFO, and zeroes the drop counter. */
static void test_pool_reset_clears_states_fifo_and_dropped(void)
{
    cam_frame_pool_t pool;
    uint8_t *bufs[3] = { s_mem[0], s_mem[1], s_mem[2] };
    TEST_ASSERT_EQUAL_INT(CAM_OK,
                          cam_frame_pool_init(&pool, bufs, 3u, POOL_TEST_CAP, 32u, NULL));

    uint8_t i0 = 0u, i1 = 0u, i2 = 0u;
    cam_frame_meta_t m = make_meta(1u, 32u);
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_alloc_for_dma(&pool, &i0, NULL));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_commit_dma(&pool, i0, &m));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_alloc_for_dma(&pool, &i1, NULL));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_commit_dma(&pool, i1, &m));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_alloc_for_dma(&pool, &i2, NULL));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_reclaim_oldest_ready(&pool, NULL));

    cam_frame_t frame;
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_acquire_ready(&pool, &frame));

    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_reset(&pool));
    TEST_ASSERT_EQUAL_UINT8(3u, cam_frame_pool_count_in_state(&pool, CAM_BUF_STATE_FREE));
    TEST_ASSERT_EQUAL_UINT8(0u, cam_frame_pool_ready_count(&pool));
    TEST_ASSERT_EQUAL_UINT32(0u, cam_frame_pool_get_dropped(&pool));
}

/** @brief Verify critical section enter/exit calls remain balanced across nominal and error paths. */
static void test_pool_crit_section_always_balanced(void)
{
    cam_frame_pool_t pool;
    mock_osal_t mosal;
    cam_osal_ops_t osal;
    mock_osal_init(&mosal, &osal);

    uint8_t *bufs[2] = { s_mem[0], s_mem[1] };
    TEST_ASSERT_EQUAL_INT(CAM_OK,
                          cam_frame_pool_init(&pool, bufs, 2u, POOL_TEST_CAP, 32u, &osal));

    cam_frame_t frame;
    cam_frame_meta_t m = make_meta(7u, 16u);
    uint8_t idx = 0u;

    (void)cam_frame_pool_acquire_ready(&pool, &frame);          /* EMPTY */
    (void)cam_frame_pool_reclaim_oldest_ready(&pool, NULL);     /* EMPTY */
    (void)cam_frame_pool_commit_dma(&pool, 0u, &m);             /* INVALID_STATE */
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_alloc_for_dma(&pool, &idx, NULL));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_commit_dma(&pool, idx, &m));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_acquire_ready(&pool, &frame));
    TEST_ASSERT_EQUAL_INT(CAM_OK, cam_frame_pool_release(&pool, &frame));
    (void)cam_frame_pool_release(&pool, &frame);                /* Double-release. */
    TEST_ASSERT_EQUAL_UINT8(0u, cam_frame_pool_ready_count(&pool));
    TEST_ASSERT_EQUAL_UINT8(2u, cam_frame_pool_count_in_state(&pool, CAM_BUF_STATE_FREE));
    TEST_ASSERT_EQUAL_UINT32(0u, cam_frame_pool_get_dropped(&pool));

    TEST_ASSERT_TRUE(mosal.crit_enter_count > 0u);
    TEST_ASSERT_EQUAL_UINT32(mosal.crit_enter_count, mosal.crit_exit_count);
    TEST_ASSERT_EQUAL_INT32(0, mosal.crit_depth);
}

/** @brief Verify all pool operations fail safely when invoked on an uninitialized instance. */
static void test_pool_calls_before_init_fail_safely(void)
{
    cam_frame_pool_t pool;
    (void)memset(&pool, 0, sizeof(pool));

    uint8_t idx = 0u;
    cam_frame_t frame;
    cam_frame_meta_t m = make_meta(1u, 16u);

    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_STATE, cam_frame_pool_reset(&pool));
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_STATE, cam_frame_pool_alloc_for_dma(&pool, &idx, NULL));
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_STATE, cam_frame_pool_reclaim_oldest_ready(&pool, NULL));
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_STATE, cam_frame_pool_commit_dma(&pool, 0u, &m));
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_STATE, cam_frame_pool_abort_dma(&pool, 0u));
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_STATE, cam_frame_pool_acquire_ready(&pool, &frame));
    TEST_ASSERT_EQUAL_INT(CAM_ERR_INVALID_STATE, cam_frame_pool_release(&pool, &frame));
    TEST_ASSERT_NULL(cam_frame_pool_get_ptr(&pool, 0u));
    TEST_ASSERT_EQUAL_UINT8(0u, cam_frame_pool_ready_count(&pool));
    TEST_ASSERT_EQUAL_UINT8(0u, cam_frame_pool_count_in_state(&pool, CAM_BUF_STATE_FREE));
    TEST_ASSERT_EQUAL_UINT32(0u, cam_frame_pool_get_dropped(&pool));
}

/** @brief Execute the cam_frame_pool Unity test suite. */
void run_test_cam_frame_pool(void)
{
    RUN_TEST(test_pool_init_valid_multi_buffers);
    RUN_TEST(test_pool_init_rejects_null_and_bad_count);
    RUN_TEST(test_pool_init_rejects_bad_alignment);
    RUN_TEST(test_pool_init_rejects_duplicate_and_overlapping_buffers);
    RUN_TEST(test_pool_init_allows_zero_align_and_null_osal);
    RUN_TEST(test_pool_lifecycle_alloc_commit_acquire_release);
    RUN_TEST(test_pool_fifo_ordering_with_three_buffers);
    RUN_TEST(test_pool_fifo_wraparound_across_cycles);
    RUN_TEST(test_pool_alloc_returns_no_mem_when_exhausted);
    RUN_TEST(test_pool_acquire_returns_empty_when_no_ready);
    RUN_TEST(test_pool_reclaim_oldest_ready_drops_oldest_and_counts);
    RUN_TEST(test_pool_reclaim_empty_returns_empty_without_counting);
    RUN_TEST(test_pool_abort_dma_returns_slot_to_free);
    RUN_TEST(test_pool_rejects_invalid_commit_and_release);
    RUN_TEST(test_pool_reset_clears_states_fifo_and_dropped);
    RUN_TEST(test_pool_crit_section_always_balanced);
    RUN_TEST(test_pool_calls_before_init_fail_safely);
}