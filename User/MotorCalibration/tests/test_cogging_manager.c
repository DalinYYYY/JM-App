#include "calib_mgr.h"
#include "calib_config.h"
#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
static unsigned starts, aborted, polls;
static calib_state_e poll_result = CALIB_STATE_RUNNING;
static bool start(uint8_t sub, motor_param_t *p, float dt)
{ (void)p; (void)dt; starts++; return sub >= 1u && sub <= 6u; }
static calib_state_e poll(void) { polls++; return poll_result; }
static void abort_op(void) { aborted++; }
#define LEVEL(n) const calib_level_ops_t calib_level##n##_ops = { start, poll, abort_op }
LEVEL(1); LEVEL(2); LEVEL(3); LEVEL(4); LEVEL(5); LEVEL(6); LEVEL(7);
int main(void)
{
    motor_param_t param = {0};
    unsigned expected_aborts = 0u;
    calib_mgr_init((struct dev_motor *)&param, &param, 0.001f);
    for (unsigned method=1u; method<=3u; method++) {
        unsigned before=starts;
#if !CALIB_CFG_L5_COG_STATIC_ENABLE
        if (method == CALIB_COG_STATIC_POINT) {
            uint8_t previous = calib_mgr_get_io()->method;
            assert(!calib_mgr_start_method(5u, 1u, (uint8_t)method));
            assert(starts == before && calib_mgr_get_io()->method == previous);
            continue;
        }
#endif
        assert(calib_mgr_start_method(5u,1u,(uint8_t)method));
        assert(calib_mgr_get_io()->method == method && starts == before + 1u);
        assert(!calib_mgr_start_method(5u,1u,1u) && calib_mgr_get_io()->method == method);
        unsigned expected = method == 1u ? 300000u : method == 2u ? 900000u : 120000u;
        calib_mgr_set_progress(37u);
        polls=0;
        while(calib_mgr_poll() == CALIB_STATE_RUNNING) assert(polls <= expected);
        assert(polls >= expected-2u && polls <= expected);
        expected_aborts++;
        assert(calib_mgr_get_status().fail_reason == CALIB_FAIL_TIMEOUT && aborted == expected_aborts);
        assert(calib_mgr_get_status().progress == 37u);
    }
    unsigned before=starts;
    assert(!calib_mgr_start_method(5u,1u,0u));
    assert(!calib_mgr_start_method(5u,1u,4u));
    assert(!calib_mgr_start_method(5u,2u,2u));
    assert(!calib_mgr_start_method(0u,1u,0u));
    assert(starts == before);
    assert(calib_mgr_start(5u,1u) && calib_mgr_get_io()->method == 3u);
    calib_mgr_set_progress(48u); assert(calib_mgr_get_status().progress == 48u);
    calib_mgr_set_progress(12u); assert(calib_mgr_get_status().progress == 48u);
    calib_mgr_set_progress(255u); assert(calib_mgr_get_status().progress == 99u);
    poll_result = CALIB_STATE_DONE;
    assert(calib_mgr_poll() == CALIB_STATE_DONE && calib_mgr_get_status().progress == 100u);
    calib_mgr_set_progress(1u); assert(calib_mgr_get_status().progress == 100u);
    calib_mgr_abort();
    assert(calib_mgr_get_status().progress == 0u);
    poll_result = CALIB_STATE_RUNNING;
    assert(calib_mgr_start(2u,1u));
    for (unsigned p=0u; p<=100u; p++) {
        calib_mgr_set_progress_ratio((float)p, 100.0f);
        assert(calib_mgr_get_status().progress == (p < 100u ? p : 99u));
    }
    calib_mgr_abort();
    assert(calib_mgr_start(2u,1u));
    calib_mgr_set_progress_ratio(NAN, 100.0f);
    calib_mgr_set_progress_ratio(1.0f, 0.0f);
    calib_mgr_set_progress_ratio(-1.0f, 100.0f);
    calib_mgr_set_progress_ratio(INFINITY, 100.0f);
    calib_mgr_set_progress_ratio(1.0f, INFINITY);
    assert(calib_mgr_get_status().progress == 0u);
    calib_mgr_set_progress_ratio(FLT_MAX / 2.0f, FLT_MAX);
    assert(calib_mgr_get_status().progress == 50u);
    poll_result = CALIB_STATE_FAILED;
    assert(calib_mgr_poll() == CALIB_STATE_FAILED && calib_mgr_get_status().progress == 50u);
    calib_mgr_set_progress(99u); assert(calib_mgr_get_status().progress == 50u);
    poll_result = CALIB_STATE_RUNNING;
    assert(calib_mgr_start(7u,1u));
    calib_mgr_set_progress(55u); assert(calib_mgr_get_status().progress == 0u);
    calib_mgr_set_l7_progress(0u,4u);
    calib_mgr_set_progress(40u); assert(calib_mgr_get_status().progress == 10u);
    calib_mgr_set_step(3u); assert(calib_mgr_get_status().step == 0u);
    calib_mgr_set_l7_progress(0u,4u); assert(calib_mgr_get_status().progress == 10u);
    calib_mgr_set_progress(20u); assert(calib_mgr_get_status().progress == 10u);
    calib_mgr_set_l7_progress(1u,4u); assert(calib_mgr_get_status().progress == 25u);
    calib_mgr_set_progress(60u); assert(calib_mgr_get_status().progress == 40u);
    calib_mgr_set_l7_progress(3u,4u);
    calib_mgr_set_progress(255u); assert(calib_mgr_get_status().progress == 99u);
    calib_mgr_set_l7_progress(4u,4u); assert(calib_mgr_get_status().progress == 99u);
    poll_result = CALIB_STATE_DONE;
    assert(calib_mgr_poll() == CALIB_STATE_DONE && calib_mgr_get_status().progress == 100u);
    assert(calib_mgr_start(5u,1u));
    assert(calib_mgr_get_status().progress == 0u && calib_mgr_get_status().step_total == 0u);
    calib_mgr_abort();
    puts("PASS method dispatch, timeouts, 1% quantization, monotonic progress, terminal states and L7 aggregation/isolation");
    return 0;
}
