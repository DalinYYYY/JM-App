/* Execute the production 0x99 callback extracted by the host runner. Only the
 * motor state, configuration snapshot and calibration status are simulated. */
#include "jm_proto.h"
#include "state_define.h"
static struct { motor_param_t motor_param[1]; } fixture_usr;
static struct { struct { top_fsm_e top_state; } sys; } fixture_loop;
static calib_status_t fixture_calibration;
calib_status_t calib_mgr_get_status(void) { return fixture_calibration; }
#define usr fixture_usr
#define M1 0
#define motor_loop_get() (&fixture_loop)
#include "cogging_protocol_callback.inc"
#undef motor_loop_get
#undef M1
#undef usr

static void test_cogging_review_protocol(void)
{
    uint8_t out[211], request[9] = {0}; uint16_t len = 0;
    int16_t table[COGGING_TABLE_N];
    for (unsigned i = 0; i < COGGING_TABLE_N; ++i) table[i] = (int16_t)((int)(i % 17u) - 8);
    fixture_usr.motor_param[0].position_loop.cogging_comp_enable = 0u;
    fixture_usr.motor_param[0].position_loop.cogging_comp_gain = -0.5f;
    assert(app_cogging_result(NULL, 0, out, &len) == JM_ERR_LENGTH);
    assert(app_cogging_result(request, 1, out, &len) == JM_ERR_LENGTH);
    assert(app_cogging_result(request, 2, out, &len) == JM_ERR_OK && len == 40u);
    assert(out[0] == 0x80u && out[1] == 1u && out[11] == 2u && jm_rd_u16(out + 8) == COGGING_TABLE_N);
    assert(jm_rd_u32(out + 32) == 0u && jm_rd_f32(out + 36) == -0.5f);
    uint32_t old_token = jm_rd_u32(out + 4), old_crc = jm_rd_u32(out + 20);
    unsigned writes = flash_writes;
#if !CALIB_CFG_L5_COG_STATIC_ENABLE
    request[0] = 2u; request[1] = CALIB_COG_STATIC_POINT;
    assert(app_cogging_result(request, 6, out, &len) == JM_ERR_NOT_SUPPORTED);
    assert(!cogging_comp_review_pending() && flash_writes == writes);
#endif
    request[0] = 2u; request[1] = 3u; jm_wr_u32(request + 2, 0x12345678u);
    fixture_calibration.state = CALIB_STATE_RUNNING;
    assert(app_cogging_result(request, 6, out, &len) == JM_ERR_STATE_DENY);
    fixture_calibration.state = CALIB_STATE_IDLE;
    assert(app_cogging_result(request, 6, out, &len) == JM_ERR_OK && len == 8u);
    assert(out[0] == 0x82u && jm_rd_u32(out + 4) == 0x12345678u);
    cogging_comp_request_write_ex(table, 3u, 48u);
    request[0] = 0u; request[1] = 1u;
    assert(app_cogging_result(request, 2, out, &len) == JM_ERR_OK);
    uint32_t candidate = jm_rd_u32(out + 4), candidate_crc = jm_rd_u32(out + 20);
    assert(out[3] == 4u && (jm_rd_u32(out + 28) & 0x41u) == 0x41u);
    assert(candidate_crc == utils_crc32c((uint8_t *)table, sizeof(table)));
    request[0] = 1u; request[1] = 1u; jm_wr_u32(request + 2, candidate);
    jm_wr_u16(request + 6, 400u); request[8] = 100u;
    assert(app_cogging_result(request, 9, out, &len) == JM_ERR_OK && len == 211u);
    assert(out[0] == 0x81u && jm_rd_u32(out + 4) == candidate && jm_rd_u16(out + 8) == 400u);
    for (unsigned i = 0; i < 100; ++i) assert((int16_t)jm_rd_u16(out + 11 + 2 * i) == table[400 + i]);
    jm_wr_u32(request + 2, old_token);
    assert(app_cogging_result(request, 9, out, &len) == JM_ERR_STATE_DENY);
    jm_wr_u32(request + 2, candidate); jm_wr_u16(request + 6, 1000u);
    assert(app_cogging_result(request, 9, out, &len) == JM_ERR_STATE_DENY);
    request[0] = 3u; jm_wr_u32(request + 1, candidate);
    fixture_loop.sys.top_state = TOP_FSM_RUN;
    assert(app_cogging_result(request, 5, out, &len) == JM_ERR_STATE_DENY);
    fixture_loop.sys.top_state = TOP_FSM_CALIB;
    assert(app_cogging_result(request, 5, out, &len) == JM_ERR_STATE_DENY);
    assert(flash_writes == writes && !cogging_comp_flush());
    fixture_loop.sys.top_state = TOP_FSM_IDLE;
    assert(app_cogging_result(request, 5, out, &len) == JM_ERR_OK && out[0] == 0x83u);
    assert(jm_rd_u32(out + 4) == candidate);
    assert(cogging_comp_flush()); cogging_comp_clear_write_state();
    request[0] = request[1] = 0u;
    assert(app_cogging_result(request, 2, out, &len) == JM_ERR_OK);
    assert(jm_rd_u32(out + 4) != old_token && jm_rd_u32(out + 20) == candidate_crc);
    assert(jm_rd_u32(out + 20) != old_crc);
    assert(cogging_comp_review_prepare(1u));
    cogging_comp_request_write_ex(table, 1u, 1u);
    request[1] = 1u; assert(app_cogging_result(request, 2, out, &len) == JM_ERR_OK);
    candidate = jm_rd_u32(out + 4); writes = flash_writes;
    request[0] = 4u; jm_wr_u32(request + 1, candidate);
    assert(app_cogging_result(request, 5, out, &len) == JM_ERR_OK && out[0] == 0x84u);
    assert(!cogging_comp_flush() && flash_writes == writes);
    puts("PASS production 0x99 wire metadata, signed pages, nonce, stale/bounds rejection, IDLE-only commit and discard");
}
