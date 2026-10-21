/* Real observer/communication bodies; only hardware scheduling is simulated. */
#include "motor_loop.h"
#include "motor_observer.h"
#include "motor_mode.h"
#include "runtime_param.h"
#include "calib_mgr.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

#define __DMB() ((void)0)
sys_data_t usr;
float jm_dbg[JM_DBG_CH];
static motor_observer_snapshot_t s_live[2];
static volatile uint8_t s_live_index;
static volatile uint32_t s_live_sequence;
static uint32_t s_control_tick;
static int fail_read;
static calib_status_t calib_status;
calib_status_t calib_mgr_get_status(void) { return calib_status; }

#define motor_observer_snapshot_read snapshot_read_actual
#include "observer_under_test.inc"
#undef motor_observer_snapshot_read
int motor_observer_snapshot_read(motor_observer_snapshot_t *out)
{
    return fail_read ? -1 : snapshot_read_actual(out);
}
#include "debug_mapping_under_test.inc"

int main(void)
{
    motor_loop_t m = {0};
    m.sys.top_state = TOP_FSM_RUN;
    m.sys.motor.ref.ctrl_type = REF_CTRL_CURRENT;
    m.sys.motor.ref.torque = .02f;
    m.out.id_ref = 0.0f;
    m.out.iq_ref = .1f;
    m.motor.foc.i_dq.d = .12f;
    m.motor.foc.i_dq.q = .34f;
    m.motor.motor_param.ele_radian = 1.23f;
    m.motor.motor_param.mechanical_angle = 123.f;
    usr.motor_param[M1].encoder_param.enc_offset = 143.512f;
    m.current.diag_ud_pi = .2f;
    m.current.diag_uq_pi = .3f;
    m.current.diag_ud_cross = -.01f;
    m.current.diag_uq_bemf = .25f;
    m.current.diag_ud = .19f;
    m.current.diag_uq = .55f;
    m.current.diag_omega_mech = 4.29f;
    m.current.diag_config = 1013.f;
    ++s_control_tick;
    observer_publish_runtime(&m);

    /* The control ISR advances after publication and before UART consumes it. */
    m.motor.foc.i_dq.q = 100.f;
    m.current.diag_uq_pi = 99.f;
    m.current.diag_uq = 199.f;
    usr.motor_state[M1].electrical.iq_meas = 100.f;
    usr.motor_state[M1].motion.elec_angle_rad = 50.f;
    usr.motor_state[M1].motion.mech_angle_rad = 3.f;
    usr.motor_param[M1].encoder_param.enc_offset = 222.f;
    jm_host_commun_update_debug();
    const float expected[16] = {0.f,.1f,.02f,.12f,.34f,1.23f,123.f,143.512f,
        .2f,.3f,-.01f,.25f,.19f,.55f,4.29f,1013.f};
    assert(memcmp(jm_dbg,expected,sizeof(expected)) == 0);

    /* Even without a reset call, READY must never publish stale RUN voltage. */
    m.sys.top_state = TOP_FSM_READY;
    m.out.iq_ref = 0.f;
    m.motor.foc.i_dq.q = .01f;
    ++s_control_tick;
    observer_publish_runtime(&m);
    jm_host_commun_update_debug();
    assert(jm_dbg[1] == 0.f && jm_dbg[4] == .01f);
    for (unsigned i=8; i<16; ++i) assert(jm_dbg[i] == 0.f);

    m.sys.top_state = TOP_FSM_CALIB;
    calib_status.state = CALIB_STATE_RUNNING;
    calib_status.level = CALIB_LEVEL5_NONLINEAR;
    calib_status.submode = CALIB_L5_COGGING;
    m.motor.target.current_target = .123f;
    m.motor.target.velocity_target = .5f;
    m.position.inv_ratio = .25f;
    observer_publish_runtime(&m);
    motor_observer_snapshot_t snap;
    assert(motor_observer_snapshot_read(&snap) == 0);
    assert(snap.iq_ref == .123f && snap.vel_ref == .125f);
    assert(usr.motor_state[M1].setpoint.current_iq == .123f);
    assert(usr.motor_state[M1].setpoint.velocity_rad_s == .125f);
    calib_status.state = CALIB_STATE_FAILED;
    observer_publish_runtime(&m);
    assert(motor_observer_snapshot_read(&snap) == 0 && snap.iq_ref == 0.f);
    jm_host_commun_update_debug();
    puts("PASS L5 live references use local targets, joint velocity units and running-state gating");

    float previous[16];
    memcpy(previous,jm_dbg,sizeof(previous));
    fail_read = 1;
    memset(&usr,0,sizeof(usr));
    jm_host_commun_update_debug();
    assert(memcmp(previous,jm_dbg,sizeof(previous)) == 0);
    puts("PASS same-tick current/voltage/angle snapshot; READY clears voltages; failed reads preserve the last complete frame");
    return 0;
}
