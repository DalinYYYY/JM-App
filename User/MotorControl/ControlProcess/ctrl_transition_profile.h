#ifndef CTRL_TRANSITION_PROFILE_H
#define CTRL_TRANSITION_PROFILE_H

#include "motor_control.h"

/* 过渡管理器持有的 JOG/PV/PT 参考变化状态。 */
typedef struct
{
	run_state_e mode;
	uint8_t active;
	float vel;
	float torque;
} transition_profile_state_t;

void transition_profile_reset(transition_profile_state_t *state);
void transition_profile_step(transition_profile_state_t *state,
	                            const motor_ctrl_t *ctrl, run_state_e mode,
	                            motor_ref_t *ref);

#endif
