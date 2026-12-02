/**
 * @file        motor_observer.c
 * @brief       电机运行快照发布和连续 TRACE 采样记录
 */

#include "motor_observer.h"
#include "jm_cmd_def.h" /* 与控制入口共用扫频裁剪开关。 */

#include <string.h>

#include "motor_loop.h"
#include "motor_mode.h"
#include "motor_loop_config.h"
#include "runtime_param.h"
#include "calib_mgr.h"
#if defined(JM_ENABLE_PHASE_CURRENT_CAPTURE) && JM_ENABLE_PHASE_CURRENT_CAPTURE
#include "dev_power_monitor.h"
#include <math.h>
#endif

#define MOTOR_OBSERVER_DEG_TO_RAD (0.01745329252f)
#define MOTOR_OBSERVER_CHANNELS_MAX 8u

/* 大缓冲 RAM 放置: 见 motor_observer.h 的 MOTOR_OBSERVER_USE_CCM_RAM。
 * AC5 自定义段 ZI 必须显式 zero_init, 否则生成 RW 初始化数据;
 * AC6 以 .bss. 前缀段名保证 ZI。 */
#if MOTOR_OBSERVER_USE_CCM_RAM
#if defined(__ARMCC_VERSION) && (__ARMCC_VERSION >= 6010050u)
#define MOTOR_OBS_CCM_BSS __attribute__((section(".bss.ccm_observer")))
#elif defined(__ARMCC_VERSION)
#define MOTOR_OBS_CCM_BSS __attribute__((section(".ccm_observer"), zero_init))
#elif defined(__GNUC__)
#define MOTOR_OBS_CCM_BSS __attribute__((section(".ccm_observer")))
#else
#define MOTOR_OBS_CCM_BSS
#endif
#else
#define MOTOR_OBS_CCM_BSS
#endif

#define TRACE_STATE_STOPPED  0u
#define TRACE_STATE_RUNNING  1u
#define TRACE_STATE_DRAINING 2u
/* TRACE 包头尺寸: session(2)+seq(4)+first(4)+rate(4)+mask(4)+count(1)
 * +channels(1)+flags(1)+overflow(4)=25B; sweep 包追加
 * point(2)+phase_inc(4)+freq_mhz(4)=10B。 */
#define TRACE_PKT_HDR_BASE        25u
#define TRACE_PKT_HDR_SWEEP_EXTRA 10u
#define TRACE_PKT_HDR_MAX         (TRACE_PKT_HDR_BASE + TRACE_PKT_HDR_SWEEP_EXTRA)
#define TRACE_BUFFER_WORDS \
	(MOTOR_OBSERVER_TRACE_BUFFER_SAMPLES * MOTOR_OBSERVER_CHANNELS_MAX)

typedef struct
{
	uint16_t point;
	uint8_t flags;
	uint8_t reserved;
} observer_trace_meta_t;

/* 单包发送信息: 临界区内决策填充, 临界区外用于组包 */
typedef struct
{
	uint16_t session;
	uint32_t seq;
	uint32_t first;
	uint32_t rate;
	uint32_t mask;
	uint32_t overflow;
	uint8_t count;
	uint8_t channels;
	uint8_t flags;
	uint8_t sweep_packet;
	uint16_t sweep_point;
	uint32_t phase_inc;
	uint32_t freq_mhz;
} observer_trace_pkt_t;

/* 以下大缓冲(约28KB)按 MOTOR_OBSERVER_USE_CCM_RAM 放入 CCM-SRAM 或主 SRAM */
/* ISR 写双缓冲，消费方用 index+sequence 有限重试读取一致快照。 */
static motor_observer_snapshot_t s_live[2] MOTOR_OBS_CCM_BSS;
static volatile uint8_t s_live_index;
static volatile uint32_t s_live_sequence;
static uint16_t s_live_div_count;
static uint32_t s_control_tick;

/* TRACE 环形缓冲由控制 ISR 生产、通信路径消费；索引和计数由短临界区保护。
 * volatile 仅保证共享状态可见，不能替代这些临界区。 */
static float s_trace[TRACE_BUFFER_WORDS] MOTOR_OBS_CCM_BSS;
#if (JM_ENABLE_BODE_SWEEP == 1)
static observer_trace_meta_t s_trace_meta[MOTOR_OBSERVER_TRACE_BUFFER_SAMPLES] MOTOR_OBS_CCM_BSS;
#endif

#if (JM_ENABLE_BODE_SWEEP == 1)
/* 通信线程预填，扫频控制和 TRACE 打包按频点读取。 */
static motor_sweep_point_t s_sweep_points[MOTOR_SWEEP_MAX_POINTS] MOTOR_OBS_CCM_BSS;
/* 各频点实际 TRACE 采样率(采样率随频点切换时, 包头 rate 必须与
 * 该频点缓冲样本的写入速率一致, 不能读全局当前值)。 */
static uint16_t s_sweep_rate_hz[MOTOR_SWEEP_MAX_POINTS] MOTOR_OBS_CCM_BSS;
static volatile uint8_t s_trace_is_sweep;
#endif

static volatile uint16_t s_trace_read;
static volatile uint16_t s_trace_write;
static volatile uint16_t s_trace_count;
static volatile uint16_t s_trace_decim;
static volatile uint16_t s_trace_decim_count;
static volatile uint32_t s_trace_mask;
static volatile uint32_t s_trace_rate;
static volatile uint16_t s_trace_session;
static volatile uint32_t s_trace_sequence;
static volatile uint32_t s_trace_first_index;
static volatile uint32_t s_trace_overflow;
static volatile uint8_t s_trace_channels;
static volatile uint8_t s_trace_packet_samples;
static volatile uint8_t s_trace_flags;
static volatile uint8_t s_trace_state;
static uint8_t s_live_publish_pending;

/** @brief 统计 TRACE 通道掩码中的置位数量。 */
static uint8_t observer_popcount(uint32_t mask)
{
	uint8_t count = 0u;
	while (mask != 0u)
	{
		count = (uint8_t)(count + (uint8_t)(mask & 1u));
		mask >>= 1;
	}
	return count;
}

/** @brief 位置模式取位置环输出的速度设定，其余模式取系统参考速度 */
static float observer_velocity_ref(const motor_loop_t *m)
{
	return (m->sys.motor.ref.ctrl_type == REF_CTRL_POSITION) ?
		m->cascade.vel_setpoint * m->position.inv_ratio : m->sys.motor.ref.vel;
}

#if MOTOR_LOOP_ENABLE_DEV_DRIVER && defined(PHASE_CURRENT_RECONSTRUCT_EN) && PHASE_CURRENT_RECONSTRUCT_EN
static uint16_t observer_current_sample_flags(const dev_phase_current_t *pc)
{
	return (uint16_t)((uint32_t)pc->valid_mask |
		((uint32_t)pc->reconstructed_mask << 3u) | ((uint32_t)pc->sample_usable << 6u) |
		((uint32_t)pc->pwm_sample_known << 7u) | ((uint32_t)pc->reconstruction_active << 8u) |
		((uint32_t)pc->phase_sum_rejected << 9u));
}
#endif

#if defined(JM_ENABLE_PHASE_CURRENT_CAPTURE) && JM_ENABLE_PHASE_CURRENT_CAPTURE
#define PHASE_CAPTURE_POINTS 128u
#define PHASE_CAPTURE_PRE_POINTS 64u
#define PHASE_CAPTURE_POST_POINTS (PHASE_CAPTURE_POINTS - PHASE_CAPTURE_PRE_POINTS - 1u)
#define PHASE_CAPTURE_IQ_REF_MIN_A (28.5f)
#define PHASE_CAPTURE_IQ_ERROR_A (15.0f)
#define PHASE_CAPTURE_VELOCITY_ERROR_RAD_S (5.0f)

/* ISR 独占写入；通讯任务在短临界区内修改布防状态或读取冻结的一拍。 */
static motor_phase_capture_row_t s_phase_rows[PHASE_CAPTURE_POINTS];
static volatile uint8_t s_phase_state;
static uint8_t s_phase_next, s_phase_pre, s_phase_post, s_phase_first;
static uint16_t s_phase_token, s_phase_period_us;

static void observer_phase_capture_freeze(void)
{
	__DMB();
	s_phase_state = MOTOR_PHASE_CAPTURE_READY;
}

static void observer_phase_capture_write(const motor_loop_t *m)
{
	const dev_phase_current_t *pc = &m->motor.phase_current;
	const foc_t *foc = &m->motor.foc;
	motor_phase_capture_row_t *row;
	uint8_t state = s_phase_state;
	unsigned i;

	if (state != MOTOR_PHASE_CAPTURE_ARMED && state != MOTOR_PHASE_CAPTURE_POST)
		return;
	if (m->sys.top_state != TOP_FSM_RUN || m->sys.motor.ref.ctrl_type != REF_CTRL_VELOCITY ||
	    !pc->reconstruction_active || pc->captured_adc_ready)
	{
		/* 退出该工况时只冻结已连续记录的拍，避免使用未更新的闭环量。 */
		if (state == MOTOR_PHASE_CAPTURE_POST)
			observer_phase_capture_freeze();
		else
			s_phase_pre = 0u;
		return;
	}

	row = &s_phase_rows[s_phase_next];
	row->control_tick = s_control_tick;
	row->sample_flags = observer_current_sample_flags(pc);
	row->adc_read_tick = pc->capture_adc_read_tick;
	row->adc[0] = (uint16_t)pc->adc.a;
	row->adc[1] = (uint16_t)pc->adc.b;
	row->adc[2] = (uint16_t)pc->adc.c;
	row->offset[0] = (uint16_t)pc->offset.a;
	row->offset[1] = (uint16_t)pc->offset.b;
	row->offset[2] = (uint16_t)pc->offset.c;
	for (i = 0u; i < 3u; ++i)
	{
		row->ccr_before[i] = pc->pwm_sample_known ? (uint16_t)pc->sampled_ccr[i] : 0u;
		row->ccr_after[i] = pc->pwm_sample_known ? (uint16_t)pc->sampled_ccr_after[i] : 0u;
		row->ccr_required[i] = pc->pwm_sample_known ? (uint16_t)pc->required_ccr[i] : 0u;
		row->ccr_submitted[i] = (uint16_t)m->motor.half_bridge.ccr[i];
	}
	row->id_ref = m->out.id_ref;
	row->id = foc->i_dq.d;
	row->iq_ref = m->out.iq_ref;
	row->iq = foc->i_dq.q;
	row->electrical_angle_rad = m->motor.motor_param.ele_radian;
	row->vel_ref = observer_velocity_ref(m);
	row->vel = m->motor.motor_param.rad_s * m->position.inv_ratio;
	row->ud = m->current.diag_ud;
	row->uq = m->current.diag_uq;
	row->vbus = dev_power_monitor.vbus;
	s_phase_next = (uint8_t)((s_phase_next + 1u) % PHASE_CAPTURE_POINTS);

	if (state == MOTOR_PHASE_CAPTURE_POST)
	{
		if (++s_phase_post == PHASE_CAPTURE_POST_POINTS)
			observer_phase_capture_freeze();
		return;
	}
	if (s_phase_pre < PHASE_CAPTURE_PRE_POINTS)
	{
		++s_phase_pre;
		return;
	}
	if (pc->sample_usable && pc->valid_mask == 7u &&
	    fabsf(row->vel - row->vel_ref) <= PHASE_CAPTURE_VELOCITY_ERROR_RAD_S &&
	    fabsf(row->iq_ref) >= PHASE_CAPTURE_IQ_REF_MIN_A &&
	    fabsf(row->iq - row->iq_ref) > PHASE_CAPTURE_IQ_ERROR_A)
	{
		s_phase_first = (uint8_t)((s_phase_next + PHASE_CAPTURE_POINTS -
			PHASE_CAPTURE_PRE_POINTS - 1u) % PHASE_CAPTURE_POINTS);
		s_phase_post = 0u;
		s_phase_state = MOTOR_PHASE_CAPTURE_POST;
	}
}

int motor_observer_phase_capture(uint8_t op, uint16_t token, uint8_t index, uint16_t period_us,
		motor_phase_capture_status_t *status, motor_phase_capture_row_t *row)
{
	int result = MOTOR_PHASE_CAPTURE_OK;
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	if (op == MOTOR_PHASE_CAPTURE_ARM)
	{
		if (token == 0u || period_us == 0u)
			result = MOTOR_PHASE_CAPTURE_RANGE;
		else if (s_phase_state == MOTOR_PHASE_CAPTURE_IDLE || token != s_phase_token)
		{
			if (s_phase_state == MOTOR_PHASE_CAPTURE_ARMED || s_phase_state == MOTOR_PHASE_CAPTURE_POST)
				result = MOTOR_PHASE_CAPTURE_BUSY;
			else
			{
				s_phase_token = token;
				s_phase_period_us = period_us;
				s_phase_next = s_phase_pre = s_phase_post = 0u;
				s_phase_state = MOTOR_PHASE_CAPTURE_ARMED;
			}
		}
	}
	else if (op == MOTOR_PHASE_CAPTURE_CANCEL)
	{
		if (token != s_phase_token || token == 0u)
			result = MOTOR_PHASE_CAPTURE_STATE;
		else if (s_phase_state == MOTOR_PHASE_CAPTURE_ARMED)
			s_phase_state = MOTOR_PHASE_CAPTURE_IDLE;
		else if (s_phase_state == MOTOR_PHASE_CAPTURE_POST)
			observer_phase_capture_freeze();
	}
	status->state = s_phase_state;
	status->token = s_phase_token;
	status->period_us = s_phase_period_us;
	status->count = 0u;
	status->trigger_index = UINT8_MAX;
	if (s_phase_state == MOTOR_PHASE_CAPTURE_READY)
	{
		status->count = (uint8_t)(PHASE_CAPTURE_PRE_POINTS + 1u + s_phase_post);
		status->trigger_index = PHASE_CAPTURE_PRE_POINTS;
	}
	if (op == MOTOR_PHASE_CAPTURE_READ)
	{
		if (s_phase_state != MOTOR_PHASE_CAPTURE_READY || token != s_phase_token)
			result = MOTOR_PHASE_CAPTURE_STATE;
		else if (index >= status->count)
			result = MOTOR_PHASE_CAPTURE_RANGE;
		else
			*row = s_phase_rows[(s_phase_first + index) % PHASE_CAPTURE_POINTS];
	}
	__set_PRIMASK(primask);
	return result;
}
#endif

/** @brief 将 16 位整数按小端写入波形载荷。 */
static void observer_wr_u16(uint8_t *p, uint16_t value)
{
	p[0] = (uint8_t)value;
	p[1] = (uint8_t)(value >> 8);
}

/** @brief 将 32 位整数按小端写入波形载荷。 */
static void observer_wr_u32(uint8_t *p, uint32_t value)
{
	p[0] = (uint8_t)value;
	p[1] = (uint8_t)(value >> 8);
	p[2] = (uint8_t)(value >> 16);
	p[3] = (uint8_t)(value >> 24);
}

/** @brief 将控制环实时量打包进双缓冲快照，供上位机无锁读取 */
static void observer_publish_runtime(const motor_loop_t *m)
{
	motor_state_t *st = &usr.motor_state[M1];
	const foc_t *foc = &m->motor.foc;
	const motion_param_t *motion = &m->motor.motor_param;
	const multiturn_t *multiturn = &m->motor.multiturn;
	const motor_param_t *param = &usr.motor_param[M1];
	const motor_ref_t *ref = &m->sys.motor.ref;
	bool cogging = false;
	if (m->sys.top_state == TOP_FSM_CALIB)
	{
		calib_status_t status = calib_mgr_get_status();
		cogging = status.state == CALIB_STATE_RUNNING &&
			status.level == CALIB_LEVEL5_NONLINEAR && status.submode == CALIB_L5_COGGING;
	}
	/* L5 有独立控制器，正常级联参考为 IDLE；目标曲线必须使用本次标定
	 * 实际施加的电流/电机轴速度，并沿用遥测的输出轴速度单位。 */
	float iq_ref = cogging ? m->motor.target.current_target : m->out.iq_ref;
	float vel_ref = cogging ? m->motor.target.velocity_target * m->position.inv_ratio : observer_velocity_ref(m);
	motor_observer_snapshot_t *snap;
	uint8_t next_index = (uint8_t)(s_live_index ^ 1u);
	uint32_t next_sequence = s_live_sequence + 1u;
	if (next_sequence == 0u)
		next_sequence = 1u;

	st->electrical.ia = foc->current.ia;
	st->electrical.ib = foc->current.ib;
	st->electrical.ic = foc->current.ic;
	st->electrical.i_alpha = foc->i_alphaBeta.alpha;
	st->electrical.i_beta = foc->i_alphaBeta.beta;
	st->electrical.id_meas = foc->i_dq.d;
	st->electrical.iq_meas = foc->i_dq.q;
	st->electrical.ud = foc->u_dq.d;
	st->electrical.uq = foc->u_dq.q;
	st->electrical.u_alpha = foc->u_alphaBeta.alpha;
	st->electrical.u_beta = foc->u_alphaBeta.beta;
	st->electrical.duty_a = foc->svpwm.ta;
	st->electrical.duty_b = foc->svpwm.tb;
	st->electrical.duty_c = foc->svpwm.tc;
	st->motion.mech_angle_rad = motion->mechanical_angle * MOTOR_OBSERVER_DEG_TO_RAD;
	st->motion.elec_angle_rad = motion->ele_radian;
	st->motion.single_turn_rad = multiturn->last_single_rad;
	st->motion.multiturn = multiturn->turns;
	st->motion.position_rad = m->position.pos;
	st->motion.velocity_rad_s = motion->rad_s * m->position.inv_ratio;
	st->motion.velocity_filt = m->position.vel;
	st->motion.accel_rad_s2 = motion->acceleration * m->position.inv_ratio;
	st->power.torque_est = foc->i_dq.q * param->motor_base.kt *
		motor_mode_torque_ratio(param);
	st->power.power_mech_w = st->power.torque_est * st->motion.velocity_filt;
	st->setpoint.pos_rad = ref->pos;
	st->setpoint.velocity_rad_s = vel_ref;
	st->setpoint.torque_nm = ref->torque;
	st->setpoint.current_id = m->out.id_ref;
	st->setpoint.current_iq = iq_ref;
	st->setpoint.voltage_ud = ref->ud;
	st->setpoint.voltage_uq = ref->voltage;
	st->setpoint.duty = ref->duty;
	st->setpoint.mit_kp = ref->kp;
	st->setpoint.mit_kd = ref->kd;
	/* MIT 的前馈已合入 ref->torque，ref->torque_ff 必须为 0，
	 * 但参数遥测仍应显示协议下发的原始前馈值。 */
	st->setpoint.mit_tff = (m->sys.motor.run_state == RUN_STATE_MIT) ?
		m->sys.motor.cmd.torque_ff : ref->torque_ff;

	snap = &s_live[next_index];
	snap->sequence = next_sequence;
	snap->control_tick = s_control_tick;
	snap->valid_mask = MOTOR_OBS_ALL;
	snap->top_state = (uint8_t)m->sys.top_state;
	snap->ctrl_type = (uint8_t)ref->ctrl_type;
	snap->reserved[0] = 0u;
	snap->reserved[1] = 0u;
	snap->id_ref = m->out.id_ref;
	snap->id = foc->i_dq.d;
	snap->iq_ref = iq_ref;
	snap->iq = foc->i_dq.q;
	snap->ia = foc->current.ia;
	snap->ib = foc->current.ib;
	snap->ic = foc->current.ic;
	snap->vel_ref = vel_ref;
	snap->vel = st->motion.velocity_rad_s;
	snap->pos_ref = ref->pos;
	snap->pos = m->sys.motor.fb.pos;
	snap->torque_ref = ref->torque;
	snap->electrical_angle_rad = motion->ele_radian;
	snap->mechanical_angle_deg = motion->mechanical_angle;
	snap->encoder_offset_deg = param->encoder_param.enc_offset;
#if MOTOR_LOOP_ENABLE_DEV_DRIVER && defined(PHASE_CURRENT_RECONSTRUCT_EN) && PHASE_CURRENT_RECONSTRUCT_EN
	{
		const dev_phase_current_t *pc = &m->motor.phase_current;
		unsigned i;
		snap->sample_diag[0] = pc->raw_current.a;
		snap->sample_diag[1] = pc->raw_current.b;
		snap->sample_diag[2] = pc->raw_current.c;
		snap->sample_diag[3] = (float)observer_current_sample_flags(pc);
		for (i = 0u; i < 3u; ++i)
		{
			snap->sample_diag[4u + i] = (float)pc->sampled_ccr[i];
			snap->sample_diag[7u + i] = (float)pc->sampled_ccr_after[i];
		}
		snap->sample_diag[10] = (float)pc->sample_count;
		snap->sample_diag[11] = (float)pc->reconstructed_count;
		snap->sample_diag[12] = (float)pc->invalid_count;
		snap->sample_diag[13] = m->current.pid_id.integral;
		snap->sample_diag[14] = m->current.pid_iq.integral;
		snap->sample_diag[15] = pc->minimum_duty;
	}
#else
	memset(snap->sample_diag, 0, sizeof(snap->sample_diag));
#endif
	if (m->sys.top_state == TOP_FSM_RUN)
	{
		snap->foc_diag[0] = m->current.diag_ud_pi;
		snap->foc_diag[1] = m->current.diag_uq_pi;
		snap->foc_diag[2] = m->current.diag_ud_cross;
		snap->foc_diag[3] = m->current.diag_uq_bemf;
		snap->foc_diag[4] = m->current.diag_ud;
		snap->foc_diag[5] = m->current.diag_uq;
		snap->foc_diag[6] = m->current.diag_omega_mech;
		snap->foc_diag[7] = m->current.diag_config;
	}
	else
	{
		/* READY/CALIB/IDLE 没有这拍的闭环 PI 输出，不发布旧 RUN 值。 */
		memset(snap->foc_diag, 0, sizeof(snap->foc_diag));
	}
	__DMB();
	s_live_index = next_index;
	s_live_sequence = next_sequence;
}

/** @brief 标记扫频样本边界并记录该频点的实际采样率。 */
#if (JM_ENABLE_BODE_SWEEP == 1)
static void trace_meta_mark_sweep(const motor_ctrl_t *ctrl, uint16_t write_index,
	observer_trace_meta_t *meta)
{
	uint16_t point = ctrl->sweep_trace_point;
	meta->point = point;
	meta->flags = MOTOR_OBSERVER_TRACE_FLAG_SWEEP;
	if (point < MOTOR_SWEEP_MAX_POINTS)
		s_sweep_rate_hz[point] = (uint16_t)s_trace_rate;
	if (s_trace_count == 0u)
	{
		meta->flags |= MOTOR_OBSERVER_TRACE_FLAG_POINT_START;
		return;
	}
	{
		uint16_t prev = (uint16_t)((write_index +
			MOTOR_OBSERVER_TRACE_BUFFER_SAMPLES - 1u) %
			MOTOR_OBSERVER_TRACE_BUFFER_SAMPLES);
		if ((s_trace_meta[prev].flags & MOTOR_OBSERVER_TRACE_FLAG_SWEEP) == 0u ||
			s_trace_meta[prev].point != point)
		{
			s_trace_meta[prev].flags |= MOTOR_OBSERVER_TRACE_FLAG_POINT_END;
			meta->flags |= MOTOR_OBSERVER_TRACE_FLAG_POINT_START;
		}
	}
}
#endif


/** @brief 按通道掩码写入一拍示波 trace 数据(环形缓冲，溢出时丢弃最旧) */
static void observer_trace_write(const motor_loop_t *m)
{
	uint16_t write_index;
	float *dst;
	uint32_t mask;
#if (JM_ENABLE_BODE_SWEEP == 1)
	const motor_ctrl_t *ctrl = &m->sys.motor;
	observer_trace_meta_t *meta;
#endif


	if (s_trace_state != TRACE_STATE_RUNNING || m->sys.top_state != TOP_FSM_RUN)
		return;
	/* Bode 会话只采集 MEASURE 段；普通 TRACE 不受影响。 */
#if (JM_ENABLE_BODE_SWEEP == 1)
	if (s_trace_is_sweep && (ctrl->sweep_session_id != s_trace_session ||
		ctrl->run_state != RUN_STATE_TEST_SWEEP_FREQ || ctrl->sweep_trace_sample_enable == 0u))
		return;
#endif

	if (++s_trace_decim_count < s_trace_decim)
		return;
	s_trace_decim_count = 0u;
	write_index = s_trace_write;
	mask = s_trace_mask;
	if (s_trace_count >= MOTOR_OBSERVER_TRACE_BUFFER_SAMPLES)
	{
		s_trace_read = (uint16_t)((s_trace_read + 1u) % MOTOR_OBSERVER_TRACE_BUFFER_SAMPLES);
		s_trace_count = MOTOR_OBSERVER_TRACE_BUFFER_SAMPLES - 1u;
		s_trace_overflow++;
		s_trace_first_index++;
		s_trace_flags |= MOTOR_OBSERVER_TRACE_FLAG_OVERFLOW |
			MOTOR_OBSERVER_TRACE_FLAG_DISCONTINUITY;
	}
	dst = &s_trace[(uint32_t)write_index * s_trace_channels];
#if (JM_ENABLE_BODE_SWEEP == 1)
	meta = &s_trace_meta[write_index];
	meta->point = 0u;
	meta->flags = 0u;
	meta->reserved = 0u;
	if (s_trace_is_sweep)
		trace_meta_mark_sweep(ctrl, write_index, meta);
#endif

	if ((mask & MOTOR_OBS_ID_REF) != 0u)  *dst++ = m->out.id_ref;
	if ((mask & MOTOR_OBS_ID) != 0u)      *dst++ = m->motor.foc.i_dq.d;
	if ((mask & MOTOR_OBS_IQ_REF) != 0u)  *dst++ = m->out.iq_ref;
	if ((mask & MOTOR_OBS_IQ) != 0u)      *dst++ = m->motor.foc.i_dq.q;
	if ((mask & MOTOR_OBS_VEL_REF) != 0u) *dst++ = observer_velocity_ref(m);
	if ((mask & MOTOR_OBS_VEL) != 0u)     *dst++ = m->sys.motor.fb.vel;
	if ((mask & MOTOR_OBS_POS_REF) != 0u) *dst++ = m->sys.motor.ref.pos;
	if ((mask & MOTOR_OBS_POS) != 0u)     *dst++ = m->sys.motor.fb.pos;
	__DMB();
	s_trace_write = (uint16_t)((write_index + 1u) % MOTOR_OBSERVER_TRACE_BUFFER_SAMPLES);
	s_trace_count++;
}

/** @brief 控制环 ISR 入口：每拍写 trace，按分频发布实时快照 */
void motor_observer_on_control_isr(const struct motor_loop_s *loop)
{
	const motor_loop_t *m = (const motor_loop_t *)loop;
	if (m == NULL)
		return;
	s_control_tick++;
#if defined(JM_ENABLE_PHASE_CURRENT_CAPTURE) && JM_ENABLE_PHASE_CURRENT_CAPTURE
	observer_phase_capture_write(m);
#endif
	observer_trace_write(m);
#if (JM_ENABLE_BODE_SWEEP == 1)
	if (m->sys.motor.sweep_finish_pending != 0u)
	{
		if (s_trace_is_sweep && s_trace_session == m->sys.motor.sweep_session_id)
			motor_observer_trace_finish();
		((motor_loop_t *)m)->sys.motor.sweep_finish_pending = 0u;
	}
#endif

	if (s_live_publish_pending)
	{
		s_live_publish_pending = 0u;
		observer_publish_runtime(m);
	}
	if (++s_live_div_count >= MOTOR_LOOP_POS_DIV)
	{
		s_live_div_count = 0u;
		s_live_publish_pending = 1u;
	}
}

/** @brief 立即发布新坐标快照；调用方保护与控制 ISR 的并发访问。 */
void motor_observer_position_resync(const struct motor_loop_s *loop)
{
	observer_publish_runtime((const motor_loop_t *)loop);
}

/** @brief 读取最新快照：用序列号校验避免读写竞争读到不一致的半帧数据 */
int motor_observer_snapshot_read(motor_observer_snapshot_t *out)
{
	uint8_t retry;
	if (out == NULL || s_live_sequence == 0u)
		return -1;
	for (retry = 0u; retry < 3u; retry++)
	{
		uint32_t sequence_before = s_live_sequence;
		uint8_t index = s_live_index;
		__DMB();
		memcpy(out, &s_live[index], sizeof(*out));
		__DMB();
		if (sequence_before == s_live_sequence && out->sequence == sequence_before)
			return 0;
	}
	return -1;
}

/** @brief 启动示波采集：校验参数后在关中断临界区内配置环形缓冲并置采集态 */
int motor_observer_trace_start(uint32_t channel_mask, uint32_t rate_hz,
	uint8_t packet_samples, float control_hz, uint16_t session_id,
	motor_observer_trace_status_t *status, struct motor_sweep_point_s **sweep_points)
{
	uint8_t channels;
	uint16_t div;
	uint16_t bytes_per_sample;
	uint16_t max_packet_samples;
	uint32_t primask;
#if (JM_ENABLE_BODE_SWEEP != 1)
	if (sweep_points != NULL)
		return -1;
#endif
	if (rate_hz == 0u || packet_samples == 0u ||
		packet_samples > MOTOR_OBSERVER_TRACE_MAX_PACKET_SAMPLES ||
		control_hz <= 0.0f || (channel_mask & ~MOTOR_OBS_ALL) != 0u)
		return -1;
	channels = observer_popcount(channel_mask);
	if (channels == 0u || (float)rate_hz > control_hz || channels > MOTOR_OBSERVER_CHANNELS_MAX)
		return -1;
	/* 载荷上限防御: 高通道数 × 大包长组合会使组包时帧体超过
	 * PAYLOAD_MAX, pop 永久拒绝而 RUNNING 又要求凑满包 → 缓冲涨满
	 * 溢出、会话僵死。按通道数把包长钳到上限内(按最坏 sweep 包头
	 * 预留), 钳制值回传 status。 */
	bytes_per_sample = (uint16_t)channels * 4u;
	max_packet_samples = (uint16_t)((MOTOR_OBSERVER_TRACE_PAYLOAD_MAX -
		TRACE_PKT_HDR_MAX) / bytes_per_sample);
	if (max_packet_samples == 0u)
		return -1;
	if (packet_samples > max_packet_samples)
		packet_samples = (uint8_t)max_packet_samples;
	if (s_trace_state != TRACE_STATE_STOPPED)
		return -2;
	div = (uint16_t)(control_hz / (float)rate_hz + 0.5f);
	if (div == 0u)
		div = 1u;
	primask = __get_PRIMASK();
	__disable_irq();
	s_trace_state = TRACE_STATE_STOPPED;
	s_trace_read = 0u;
	s_trace_write = 0u;
	s_trace_count = 0u;
	s_trace_decim = div;
	s_trace_decim_count = 0u;
	s_trace_mask = channel_mask;
	s_trace_rate = (uint32_t)(control_hz / (float)div + 0.5f);
	s_trace_session = session_id;
	s_trace_sequence = 0u;
	s_trace_first_index = 0u;
	s_trace_overflow = 0u;
	s_trace_channels = channels;
	s_trace_packet_samples = packet_samples;
	s_trace_flags = 0u;
#if (JM_ENABLE_BODE_SWEEP == 1)
	/* 仅 STOPPED 会进入这里，旧会话的尾包已经取出或丢弃。 */
	s_trace_is_sweep = (sweep_points != NULL);
	if (sweep_points != NULL)
		*sweep_points = s_sweep_points;
	memset(s_trace_meta, 0, sizeof(s_trace_meta));
	memset(s_sweep_rate_hz, 0, sizeof(s_sweep_rate_hz));
#endif

	__DMB();
	s_trace_state = TRACE_STATE_RUNNING;
	__set_PRIMASK(primask);
	if (status != NULL)
	{
		status->session_id = session_id;
		status->channel_mask = channel_mask;
		status->actual_rate_hz = s_trace_rate;
		status->packet_samples = packet_samples;
		status->channels = channels;
		status->buffer_capacity = MOTOR_OBSERVER_TRACE_BUFFER_SAMPLES;
		status->overflow_count = 0u;
		status->running = 1u;
	}
	return 0;
}

/** @brief 运行中动态调整采样率(扫频逐频点钳制写入速率, 防缓冲溢出)。 */
int motor_observer_trace_set_rate(uint32_t rate_hz, float control_hz)
{
	uint16_t div;
	uint32_t primask;
	if (rate_hz == 0u || control_hz <= 0.0f)
		return -1;
	primask = __get_PRIMASK();
	__disable_irq();
	if (s_trace_state != TRACE_STATE_RUNNING)
	{
		__set_PRIMASK(primask);
		return -1;
	}
	if ((float)rate_hz > control_hz)
		rate_hz = (uint32_t)control_hz;
	div = (uint16_t)(control_hz / (float)rate_hz + 0.5f);
	if (div == 0u)
		div = 1u;
	s_trace_decim = div;
	s_trace_decim_count = 0u;
	s_trace_rate = (uint32_t)(control_hz / (float)div + 0.5f);
	__DMB();
	__set_PRIMASK(primask);
	return 0;
}

/** @brief 停止 TRACE 写入并丢弃未发送缓存。 */
int motor_observer_trace_stop(void)
{
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	s_trace_state = TRACE_STATE_STOPPED;
	s_trace_count = 0u;
	s_trace_read = 0u;
	s_trace_write = 0u;
	__DMB();
	__set_PRIMASK(primask);
	return 0;
}

/** @brief 停止写入但保留缓存，最后一包置 LAST 后自动转 STOPPED。 */
int motor_observer_trace_finish(void)
{
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	if (s_trace_state == TRACE_STATE_RUNNING)
	{
		if (s_trace_count > 0u)
		{
#if (JM_ENABLE_BODE_SWEEP == 1)
			uint16_t last = (uint16_t)((s_trace_write +
				MOTOR_OBSERVER_TRACE_BUFFER_SAMPLES - 1u) %
				MOTOR_OBSERVER_TRACE_BUFFER_SAMPLES);
			if ((s_trace_meta[last].flags & MOTOR_OBSERVER_TRACE_FLAG_SWEEP) != 0u)
				s_trace_meta[last].flags |= MOTOR_OBSERVER_TRACE_FLAG_POINT_END;
#endif

			s_trace_state = TRACE_STATE_DRAINING;
		}
		else
			s_trace_state = TRACE_STATE_STOPPED;
	}
	__DMB();
	__set_PRIMASK(primask);
	return 0;
}

/** @brief 查询 TRACE 是否仍在采样或等待排空。 */
int motor_observer_trace_is_busy(void)
{
	return (s_trace_state != TRACE_STATE_STOPPED) ? 1 : 0;
}

/**
 * @brief 决策一个可发包: 确定样本数并填充 sweep 元数据。
 * 规则: Bode 包不跨频点(边界不足固定包长发部分包); RUNNING 态非 sweep
 * 须凑满整包、sweep 须见到频点结束标记; 帧长不得超出载荷上限。
 * 须在关中断临界区内调用。返回 0 成功, -1 本次无包可发。
 */
static int trace_pick_packet(uint16_t read_index, uint16_t bytes_per_sample,
	observer_trace_pkt_t *pkt)
{
	uint16_t max_count = s_trace_packet_samples;
	uint16_t count;

	if (max_count == 0u || (uint16_t)(TRACE_PKT_HDR_MAX +
			max_count * bytes_per_sample) > MOTOR_OBSERVER_TRACE_PAYLOAD_MAX)
		max_count = MOTOR_OBSERVER_TRACE_MAX_PACKET_SAMPLES;
	count = (s_trace_count < max_count) ? (uint16_t)s_trace_count : max_count;

	pkt->sweep_packet = 0u;
	pkt->sweep_point = 0u;
	pkt->phase_inc = 0u;
	pkt->freq_mhz = 0u;
#if (JM_ENABLE_BODE_SWEEP == 1)
	if ((s_trace_meta[read_index].flags & MOTOR_OBSERVER_TRACE_FLAG_SWEEP) != 0u)
	{
		uint16_t i;
		pkt->sweep_packet = 1u;
		pkt->sweep_point = s_trace_meta[read_index].point;
		if (pkt->sweep_point < MOTOR_SWEEP_MAX_POINTS)
		{
			pkt->phase_inc = s_sweep_points[pkt->sweep_point].phase_inc;
			pkt->freq_mhz = s_sweep_points[pkt->sweep_point].freq_mhz;
		}
		/* Bode 包不得跨越频点，边界不足固定包长时发送部分包。 */
		for (i = 1u; i < count; i++)
		{
			uint16_t idx = (uint16_t)((read_index + i) %
				MOTOR_OBSERVER_TRACE_BUFFER_SAMPLES);
			if ((s_trace_meta[idx].flags & MOTOR_OBSERVER_TRACE_FLAG_SWEEP) == 0u ||
				s_trace_meta[idx].point != pkt->sweep_point)
			{
				count = i;
				break;
			}
		}
	}
#endif

	if (s_trace_state == TRACE_STATE_RUNNING && !pkt->sweep_packet &&
		count < s_trace_packet_samples)
		return -1;
#if (JM_ENABLE_BODE_SWEEP == 1)
	if (s_trace_state == TRACE_STATE_RUNNING && pkt->sweep_packet &&
		count < max_count)
	{
		uint16_t last = (uint16_t)((read_index + count - 1u) %
			MOTOR_OBSERVER_TRACE_BUFFER_SAMPLES);
		if ((s_trace_meta[last].flags & MOTOR_OBSERVER_TRACE_FLAG_POINT_END) == 0u)
			return -1;
	}
#endif

	if ((uint16_t)(TRACE_PKT_HDR_BASE +
			(pkt->sweep_packet ? TRACE_PKT_HDR_SWEEP_EXTRA : 0u) +
			count * bytes_per_sample) > MOTOR_OBSERVER_TRACE_PAYLOAD_MAX)
		return -1;

	pkt->count = (uint8_t)count;
	return 0;
}

/** @brief 打包协议包头(尺寸见 TRACE_PKT_HDR_*), 返回包头长度 */
static uint16_t trace_pack_header(uint8_t *out, const observer_trace_pkt_t *pkt)
{
	uint16_t n = 0u;
	observer_wr_u16(&out[n], pkt->session); n += 2u;
	observer_wr_u32(&out[n], pkt->seq); n += 4u;
	observer_wr_u32(&out[n], pkt->first); n += 4u;
	observer_wr_u32(&out[n], pkt->rate); n += 4u;
	observer_wr_u32(&out[n], pkt->mask); n += 4u;
	out[n++] = pkt->count;
	out[n++] = pkt->channels;
	out[n++] = pkt->flags;
	observer_wr_u32(&out[n], pkt->overflow); n += 4u;
#if (JM_ENABLE_BODE_SWEEP == 1)
	if (pkt->sweep_packet)
	{
		observer_wr_u16(&out[n], pkt->sweep_point); n += 2u;
		observer_wr_u32(&out[n], pkt->phase_inc); n += 4u;
		observer_wr_u32(&out[n], pkt->freq_mhz); n += 4u;
	}
#endif

	return n;
}

/**
 * @brief 从环形缓冲取出一包采集数据并打包成协议帧(含包头元数据)。
 * 临界区内完成边界决策与读指针推进; 组包拷贝在临界区外执行,
 * 读区间已出队, ISR 溢出覆盖前有充足时间差。
 */
int motor_observer_trace_pop(uint8_t *out, uint16_t *out_len)
{
	observer_trace_pkt_t pkt;
	uint16_t read_index;
	uint16_t bytes_per_sample;
	uint16_t n;
	uint8_t i;
	uint32_t primask;
	if (out == NULL || out_len == NULL)
		return -1;

	primask = __get_PRIMASK();
	__disable_irq();
	if ((s_trace_state != TRACE_STATE_RUNNING && s_trace_state != TRACE_STATE_DRAINING) ||
		s_trace_count == 0u)
	{
		if (s_trace_state == TRACE_STATE_DRAINING && s_trace_count == 0u)
			s_trace_state = TRACE_STATE_STOPPED;
		__set_PRIMASK(primask);
		return -1;
	}

	read_index = s_trace_read;
	pkt.channels = s_trace_channels;
	bytes_per_sample = (uint16_t)pkt.channels * 4u;
	if (trace_pick_packet(read_index, bytes_per_sample, &pkt) != 0)
	{
		__set_PRIMASK(primask);
		return -1;
	}

	/* 快照包头元数据(含 sweep 边界与 DRAINING 末包标记), 再推进读指针 */
	pkt.session = s_trace_session;
	pkt.seq = s_trace_sequence++;
	pkt.first = s_trace_first_index;
	pkt.rate = s_trace_rate;
	/* sweep 包采样率取该频点样本写入时的记录值, 与样本严格对应 */
#if (JM_ENABLE_BODE_SWEEP == 1)
	if (pkt.sweep_packet && pkt.sweep_point < MOTOR_SWEEP_MAX_POINTS &&
		s_sweep_rate_hz[pkt.sweep_point] != 0u)
		pkt.rate = s_sweep_rate_hz[pkt.sweep_point];
#endif

	pkt.mask = s_trace_mask;
	pkt.flags = s_trace_flags;
	pkt.overflow = s_trace_overflow;
#if (JM_ENABLE_BODE_SWEEP == 1)
	if (pkt.sweep_packet)
	{
		uint16_t last = (uint16_t)((read_index + pkt.count - 1u) %
			MOTOR_OBSERVER_TRACE_BUFFER_SAMPLES);
		pkt.flags |= (uint8_t)(s_trace_meta[read_index].flags &
			(MOTOR_OBSERVER_TRACE_FLAG_SWEEP | MOTOR_OBSERVER_TRACE_FLAG_POINT_START));
		pkt.flags |= (uint8_t)(s_trace_meta[last].flags &
			MOTOR_OBSERVER_TRACE_FLAG_POINT_END);
	}
#endif

	if (s_trace_state == TRACE_STATE_DRAINING && pkt.count == s_trace_count)
		pkt.flags |= MOTOR_OBSERVER_TRACE_FLAG_LAST;
	s_trace_flags = 0u;
	s_trace_read = (uint16_t)((read_index + pkt.count) %
		MOTOR_OBSERVER_TRACE_BUFFER_SAMPLES);
	s_trace_count = (uint16_t)(s_trace_count - pkt.count);
	s_trace_first_index += pkt.count;
	if (s_trace_state == TRACE_STATE_DRAINING && s_trace_count == 0u)
		s_trace_state = TRACE_STATE_STOPPED;
	__DMB();
	__set_PRIMASK(primask);

	n = trace_pack_header(out, &pkt);
	for (i = 0u; i < pkt.count; i++)
	{
		memcpy(&out[n], &s_trace[(uint32_t)read_index * pkt.channels],
			bytes_per_sample);
		n = (uint16_t)(n + bytes_per_sample);
		read_index = (uint16_t)((read_index + 1u) % MOTOR_OBSERVER_TRACE_BUFFER_SAMPLES);
	}
	*out_len = n;
	return 0;
}
