/**
 * @file    test_mocks.h
 * @brief   Hardware and RTOS interface mocks for camera driver Unity unit tests.
 */

#ifndef TEST_MOCKS_H
#define TEST_MOCKS_H

#include "cam_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Maximum number of register write entries recorded by the bus mock. */
#define MOCK_BUS_LOG_MAX            (128u)
/** @brief Maximum number of buffer history entries recorded by the capture mock. */
#define MOCK_CAP_HIST_MAX           (16u)

/* -------------------------------------------------------------------------- */
/* SCCB/I2C bus mock (cam_bus_ops_t)                                          */
/* -------------------------------------------------------------------------- */

/** @brief Single logged register write transaction. */
typedef struct {
    uint8_t reg;
    uint8_t val;
} mock_bus_write_t;

/** @brief State and fault-injection controls for the SCCB/I2C bus mock. */
typedef struct {
    uint8_t          regs[256];
    mock_bus_write_t log[MOCK_BUS_LOG_MAX];
    uint32_t         log_count;
    uint8_t          last_addr7;

    uint32_t         write_count;
    uint32_t         read_count;
    uint32_t         pwdn_calls;
    bool             last_pwdn;
    uint32_t         reset_calls;
    bool             last_reset;
    bool             reset_high_seen;
    bool             reset_low_seen;
    uint32_t         recover_calls;

    /* Fault injection (1-based call index; 0 disables injection). */
    uint32_t         fail_write_on_call;
    uint32_t         fail_read_on_call;
    cam_status_t     fail_status;
} mock_bus_t;

/**
 * @brief Initialize the SCCB/I2C bus mock and populate its cam_bus_ops_t vtable.
 * @param[out] m                      Pointer to mock_bus_t state to initialize.
 * @param[out] ops                    Pointer to bus operations table to populate.
 * @param[in]  provide_optional_pins  True to bind optional PWDN, RESET, and recovery callbacks.
 */
void mock_bus_init(mock_bus_t *m,
                   cam_bus_ops_t *ops,
                   bool provide_optional_pins);

/**
 * @brief  Count logged writes targeting a specific register address.
 * @param[in] m    Pointer to mock_bus_t state.
 * @param[in] reg  Register address to match.
 * @return Number of recorded writes to the specified register.
 */
uint32_t mock_bus_count_writes_to(const mock_bus_t *m, uint8_t reg);

/**
 * @brief  Retrieve the last logged value written to a specific register address.
 * @param[in]  m        Pointer to mock_bus_t state.
 * @param[in]  reg      Register address to search.
 * @param[out] out_val  Optional destination pointer for the last written value.
 * @return true if at least one write to the register was logged, false otherwise.
 */
bool mock_bus_last_write_to(const mock_bus_t *m, uint8_t reg, uint8_t *out_val);

/**
 * @brief  Check whether any write to the specified register has been logged.
 * @param[in] m    Pointer to mock_bus_t state.
 * @param[in] reg  Register address to check.
 * @return true if at least one write was recorded, false otherwise.
 */
bool mock_bus_any_write_to(const mock_bus_t *m, uint8_t reg);

/* -------------------------------------------------------------------------- */
/* OSAL mock (cam_osal_ops_t)                                                 */
/* -------------------------------------------------------------------------- */

struct mock_osal_s;
/**
 * @brief Optional hook invoked during mock event_wait calls.
 * @param[in,out] m           Pointer to mock_osal_t instance.
 * @param[in]     timeout_ms  Requested wait timeout in milliseconds.
 */
typedef void (*mock_osal_wait_hook_t)(struct mock_osal_s *m, uint32_t timeout_ms);

/** @brief State and behavior controls for the OSAL mock. */
typedef struct mock_osal_s {
    uint32_t              tick_ms;
    uint32_t              delay_calls;
    uint32_t              total_delay_ms;
    uint32_t              last_delay_ms;

    int32_t               crit_depth;
    uint32_t              crit_enter_count;
    uint32_t              crit_exit_count;

    uint32_t              pending_events;
    uint32_t              event_set_calls;
    uint32_t              event_wait_calls;
    uint32_t              event_clear_calls;
    uint32_t              last_wait_timeout_ms;

    uint32_t              spurious_wakeups;
    bool                  auto_advance_delay;
    bool                  auto_timeout_on_wait;

    mock_osal_wait_hook_t on_wait_hook;
    void                 *on_wait_ctx;
} mock_osal_t;

/**
 * @brief Initialize the OSAL mock and populate its cam_osal_ops_t vtable.
 * @param[out] m    Pointer to mock_osal_t state to initialize.
 * @param[out] ops  Pointer to OSAL operations table to populate.
 */
void mock_osal_init(mock_osal_t *m, cam_osal_ops_t *ops);

/* -------------------------------------------------------------------------- */
/* DCMI/DMA capture pipeline mock (cam_capture_ops_t)                         */
/* -------------------------------------------------------------------------- */

/** @brief State, call history, and return-status overrides for the capture pipeline mock. */
typedef struct {
    cam_capture_event_cb_t isr_cb;
    void                  *cb_ctx;

    uint32_t               init_calls;
    uint32_t               deinit_calls;
    uint32_t               configure_calls;
    uint32_t               start_single_calls;
    uint32_t               start_double_calls;
    uint32_t               set_next_buf_calls;
    uint32_t               stop_calls;
    uint32_t               invalidate_calls;

    cam_capture_cfg_t      last_cfg;
    uint8_t               *last_single_buf;
    uint32_t               last_single_bytes;
    uint8_t               *single_hist[MOCK_CAP_HIST_MAX];
    uint32_t               single_hist_count;

    uint8_t               *last_dbuf0;
    uint8_t               *last_dbuf1;
    uint32_t               last_dbuf_bytes;
    uint8_t                last_next_slot;
    uint8_t               *last_next_buf;
    uint8_t               *next_buf_hist[MOCK_CAP_HIST_MAX];
    uint8_t                next_slot_hist[MOCK_CAP_HIST_MAX];
    uint32_t               next_hist_count;

    void                  *last_inv_addr;
    uint32_t               last_inv_size;

    cam_status_t           ret_init;
    cam_status_t           ret_deinit;
    cam_status_t           ret_configure;
    cam_status_t           ret_start_single;
    cam_status_t           ret_start_double;
    cam_status_t           ret_set_next_buf;
    cam_status_t           ret_stop;
} mock_capture_t;

/**
 * @brief Initialize the capture pipeline mock and populate its cam_capture_ops_t vtable.
 * @param[out] m                   Pointer to mock_capture_t state to initialize.
 * @param[out] ops                 Pointer to capture operations table to populate.
 * @param[in]  enable_double_buf   True to expose start_double and set_next_buf callbacks.
 * @param[in]  enable_dcache_hook  True to expose the invalidate_dcache callback.
 */
void mock_capture_init(mock_capture_t *m,
                       cam_capture_ops_t *ops,
                       bool enable_double_buf,
                       bool enable_dcache_hook);

/**
 * @brief Invoke the registered capture ISR callback with synthetic event parameters.
 * @param[in] m         Pointer to mock_capture_t state.
 * @param[in] evt_mask  Bitmask of CAM_EVT_* event flags.
 * @param[in] buf_slot  Completed DMA slot index or CAM_BUF_SLOT_UNKNOWN.
 * @param[in] bytes_rx  Received byte count reported for the event.
 */
void mock_capture_fire_isr(mock_capture_t *m,
                           uint32_t evt_mask,
                           uint32_t buf_slot,
                           uint32_t bytes_rx);

/* -------------------------------------------------------------------------- */
/* Image sensor mock (cam_sensor_ops_t)                                       */
/* -------------------------------------------------------------------------- */

/** @brief State and return-status overrides for the image sensor mock. */
typedef struct {
    uint32_t       probe_calls;
    uint32_t       reset_calls;
    uint32_t       apply_config_calls;
    uint32_t       mirror_flip_calls;
    uint32_t       test_pattern_calls;
    uint32_t       standby_calls;

    uint16_t       manuf_id;
    uint16_t       dev_id;
    cam_sync_cfg_t out_sync;

    cam_config_t   last_cfg;
    bool           last_hmirror;
    bool           last_vflip;
    bool           last_test_pattern;
    bool           last_standby;

    cam_status_t   ret_probe;
    cam_status_t   ret_reset;
    cam_status_t   ret_apply_config;
    cam_status_t   ret_mirror_flip;
    cam_status_t   ret_test_pattern;
    cam_status_t   ret_standby;
} mock_sensor_t;

/**
 * @brief Initialize the image sensor mock and populate its cam_sensor_ops_t vtable.
 * @param[out] m    Pointer to mock_sensor_t state to initialize.
 * @param[out] ops  Pointer to sensor operations table to populate.
 */
void mock_sensor_init(mock_sensor_t *m, cam_sensor_ops_t *ops);

#ifdef __cplusplus
}
#endif

#endif /* TEST_MOCKS_H */