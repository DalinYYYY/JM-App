<!-- 由 generate.py 生成。请维护 features.csv。 -->
# 关节电机模组产品看板

产品清单共 **291** 项。其中 **98** 项待补齐、**110** 项已实现、**2** 项部分实现、**55** 项预留、**26** 项候选。已实现按各条目的适用范围和证据登记。

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="coverage-dark.svg">
  <img alt="关节电机模块覆盖图" src="coverage.svg">
</picture>

[功能清单 CSV](features.csv)

下方表格可直接跳到对应模块的功能明细。交互版可在本地双击同目录的 `dashboard.html` 打开。

## 模块汇总

| 模块 | 子类数 | 已实现 | 部分实现 | 待补齐 | 预留 | 候选 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| [硬件与反馈](#feature-module-hw-phase-current) | 4 | 9 | 0 | 0 | 0 | 4 |
| [运动控制](#feature-module-motion-state) | 8 | 23 | 0 | 0 | 29 | 5 |
| [标定与补偿](#feature-module-cal-l1) | 8 | 18 | 0 | 0 | 12 | 3 |
| [故障与保护](#feature-module-fault-driver) | 5 | 12 | 1 | 0 | 4 | 4 |
| [通信与配置](#feature-module-comm-uart) | 4 | 17 | 1 | 0 | 4 | 3 |
| [观测与调试](#feature-module-diag-telemetry) | 4 | 8 | 0 | 0 | 6 | 3 |
| [JM Studio 上位机](#feature-module-studio-connection) | 7 | 20 | 0 | 0 | 0 | 3 |
| [测试与交付](#feature-module-test-board-build) | 2 | 3 | 0 | 0 | 0 | 1 |
| [产品规格与集成](#feature-module-product-spec-model) | 3 | 0 | 0 | 12 | 0 | 0 |
| [电机本体与机械](#feature-module-product-mech-winding) | 4 | 0 | 0 | 13 | 0 | 0 |
| [驱动硬件与热设计](#feature-module-product-electronics-revision) | 4 | 0 | 0 | 12 | 0 | 0 |
| [产品控制与故障恢复](#feature-module-product-runtime-first-power-on) | 4 | 0 | 0 | 10 | 0 | 0 |
| [安全与合规](#feature-module-product-safety-hazards) | 4 | 0 | 0 | 10 | 0 | 0 |
| [型式与可靠性验证](#feature-module-product-qual-continuous-load) | 5 | 0 | 0 | 16 | 0 | 0 |
| [量产与质量](#feature-module-product-production-bom) | 4 | 0 | 0 | 14 | 0 | 0 |
| [交付与售后](#feature-module-product-service-datasheet) | 4 | 0 | 0 | 11 | 0 | 0 |

## 源码统计

| 统计项 | 条目数 | 来源 |
| --- | ---: | --- |
| 协议目录条目（含预留及反馈） | 134 | [joint_motor_command_list.csv](../../User/Protocol/docs/joint_motor_command_list.csv) |
| 故障码表条目 | 110 | [fault_param.csv](../../User/Tools/fault_param_gen/fault_param.csv) |
| 故障码表中实现期非零的条目 | 19 | [fault_param.csv](../../User/Tools/fault_param_gen/fault_param.csv) |
| MotorInfo 字段索引条目 | 114 | [motor_info.csv](../../User/Tools/motor_info_gen/motor_info.csv) |

## 统计口径

- **已实现** 在列出的适用范围内具有可用流程。可选编译功能按其配置条件登记。
- **部分实现** 已接入部分流程，条目说明记录具体边界。
- **待补齐** 产品侧还需落实能力、确认适用条件，或补齐产品级验收证据。已有方案、样机或试验资料的条目，需对应到具体型号、版本和判据再关闭。
- **预留** 有协议定义、占位或默认关闭的代码路径。
- **候选** 后续可评估的方向，条目说明包含拟验证的目标。候选日期和版本待立项确定。
- **验证** 单独记录。源码核对、已有离线用例、台架通过和产品验收通过用于区分证据层级。台架及产品验收通过都需要对应记录。
- **产品放行** 依据各型号的适用指标、测试覆盖和签核结果。清单图按条目数统计。
- **适用范围** 按产品模组、固件、JM Studio 和系统集成归类。固件的构建开关或依赖条件写在条目说明内。
- **产品验证范围** 按型号和应用确认电气、热安全及电磁兼容的适用要求。 [电气、热与能量安全标准范围](https://webstore.iec.ch/en/publication/62103) · [电磁兼容标准范围](https://webstore.iec.ch/en/publication/65056)
- **统计单位** 一条可独立核对的功能。协议目录和故障码表条目数用于查询，独立于功能数量。
- **功能层级** 模块下按能力子类归档，具体功能作为第三级条目，状态和证据记录在功能项上。
- **上位机证据** 路径相对 `User/Tools/pyqt_gui`，初版按主仓库记录的子模块提交 `27c611485381` 核对。

<a name="feature-module-hw-phase-current"></a>

## 硬件与反馈

### 功率驱动与相电流

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| hw-phase-current | 相电流采样与重构 | 已实现 | 固件 | 源码核对 | 采集相电流并按 PWM 窗口重构三相反馈。 | [dev_motor_phase_current.c](../../User/Devices/dev_motor_phase_current.c)、[current_loop.c](../../User/MotorControl/CascadeControl/current_loop.c) |
| hw-pwm | 三相互补 PWM | 已实现 | 固件 | 源码核对 | 三相半桥支持互补 PWM 输出与 PWM/ADC 时序配合。 | [dev_half_bridge.c](../../User/Devices/dev_half_bridge.c)、[dev_config_board.h](../../Board/V2/Config/dev_config_board.h) |
| hw-adc-sync | ADC 注入同步采样 | 已实现 | 固件 | 源码核对 | 相电流 ADC 注入采样由 PWM 时序触发。 | [dev_half_bridge.c](../../User/Devices/dev_half_bridge.c)、[dev_motor_phase_current.c](../../User/Devices/dev_motor_phase_current.c) |

### 编码器与位置反馈

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| hw-encoders | MT6835 主编码器 | 已实现 | 固件 | 有离线用例 | SPI 读角与方向处理，离线方向用例单列链接。 | [dev_encoder_mt6835.c](../../User/Devices/dev_encoder_mt6835.c)、[test_mt6835_direction.c](../../User/Devices/tests/test_mt6835_direction.c) |
| hw-secondary-encoder | MT6701 副编码器 | 已实现 | 固件 | 源码核对 | 板卡配置启用副编码器接口。 | [dev_encoder_mt6701.c](../../User/Devices/dev_encoder_mt6701.c)、[dev_config_board.h](../../Board/V2/Config/dev_config_board.h) |
| hw-position | 电机与输出轴位置 | 已实现 | 固件 | 源码核对 | 计算电机侧位置、输出轴位置及坐标映射。 | [motor_position.c](../../User/MotorControl/ControlProcess/motor_position.c) |
| hw-multiturn | 连续多圈计数 | 已实现 | 固件 | 源码核对 | 连续位置解算支持跨单圈边界。 | [multiturn_counter.c](../../User/MotorAlgorithms/multiturn_counter.c) |
| hw-redundant-feedback | 双编码器交叉诊断 | 候选 | 固件 | 待验证 | 定义两路反馈失配阈值、持续时间与诊断恢复条件。 | — |
| hw-turn-retention | 跨掉电多圈位置保留 | 候选 | 待定板卡 | 待验证 | 明确供电和传感器约束，验证掉电后圈数可信度。 | — |

### 电源与温度检测

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| hw-power-monitor | 直流母线电压与电流 | 已实现 | 固件 | 有离线用例 | 提供母线电压检测与电流监测路径。 | [dev_power_monitor.c](../../User/Devices/dev_power_monitor.c)、[test_power_monitor.c](../../User/Devices/tests/test_power_monitor.c) |
| hw-ntc | 驱动器与绕组温度 | 已实现 | 固件 | 源码核对 | 电源监控路径输出驱动器及绕组温度。 | [dev_power_monitor.c](../../User/Devices/dev_power_monitor.c)、[fault_detect_slow.c](../../User/AppServices/FaultManager/fault_detect_slow.c) |

### 力矩与抱闸接口

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| hw-torque-sensor | 输出侧力矩传感器 | 候选 | 待定板卡 | 待验证 | 评估传感器接线与零漂补偿，验收时与模型估计交叉校验。 | — |
| hw-brake-feedback | 抱闸与反馈输入 | 候选 | 待定板卡 | 待验证 | 评估抱闸驱动及反馈检测，验收失电行为和反馈一致性。 | — |

<a name="feature-module-motion-state"></a>

## 运动控制

### 使能、停机与回零

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| motion-state | 使能与下使能 | 已实现 | 固件 | 源码核对 | 协议使能入口与状态机联动，驱动许可受故障状态约束。 | [jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c)、[system_state.c](../../User/AppServices/StateMachine/system_state.c) |
| motion-idle-hold | 待机、保持与正常停止 | 已实现 | 固件 | 源码核对 | 提供 IDLE、HOLD、STOP 操作。 | [jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c)、[motor_control.c](../../User/MotorControl/ControlProcess/motor_control.c) |
| motion-brake-hold | 软件刹车保持 | 已实现 | 固件 | 源码核对 | 0x02 映射到位置保持状态。后续抱闸硬件与反馈另列候选。 | [jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c)、[system_state.c](../../User/AppServices/StateMachine/system_state.c) |
| motion-homing | 配置零位回零 | 已实现 | 固件 | 源码核对 | Homing method 0 运动到已配置零点，保留后续寻零方法。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-home-index | 索引与限位寻零 | 候选 | 固件 | 待验证 | 评估索引、限位或机械端点寻零，定义方向、停止条件和失败处理。 | — |

### 基础闭环与限幅

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| motion-torque | 力矩控制 | 已实现 | 固件 | 源码核对 | 支持 `0x12` 力矩给定和控制限幅。 | [motor_mode_torque.c](../../User/MotorControl/Modes/motor_mode_torque.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-foc | FOC 电流环 | 已实现 | 固件 | 源码核对 | dq 电流闭环并通过 Clarke、Park 与 SVPWM 输出。 | [current_loop.c](../../User/MotorControl/CascadeControl/current_loop.c)、[foc_core.c](../../User/MotorAlgorithms/foc_core.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-velocity | 直接速度控制 | 已实现 | 固件 | 源码核对 | 支持速度目标及速度叠加力矩限制命令。 | [motor_mode_velocity.c](../../User/MotorControl/Modes/motor_mode_velocity.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-position | 直接位置控制 | 已实现 | 固件 | 源码核对 | 支持位置目标、速度前馈和力矩限幅。 | [motor_mode_position.c](../../User/MotorControl/Modes/motor_mode_position.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-gain-schedule | 按负载切换控制增益 | 候选 | 固件 | 待验证 | 在空载与典型载荷下验证切换连续性和稳定性。 | — |
| motion-speed-limits | 位置、速度、力矩联合限幅 | 候选 | 固件 | 待验证 | 统一电机侧与输出侧的坐标口径，验证典型减速比下的限制值。 | — |
| motion-torque-ripple | 力矩纹波抑制 | 候选 | 固件 | 待验证 | 为代表性速度和负载定义纹波与响应指标。 | — |

### 开环与扩速

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| motion-open-loop | 开环电压 | 已实现 | 固件 | 源码核对 | 支持 0x10 dq 电压给定。 | [motor_mode_open_loop.c](../../User/MotorControl/Modes/motor_mode_open_loop.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-duty | 占空比控制 | 已实现 | 固件 | 源码核对 | 支持 0x19 PWM 占空比给定。 | [motor_mode_duty.c](../../User/MotorControl/Modes/motor_mode_duty.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-voltage-vector | 电压矢量指令 | 预留 | 固件 | 待验证 | 0x1A 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-field-weakening | 弱磁控制 | 预留 | 固件 | 待验证 | 0x1B 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-sensorless | 无感 FOC | 预留 | 固件 | 待验证 | 0x1C 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |

### 轮廓与轨迹

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| motion-profiles | 轮廓位置 PP | 已实现 | 固件 | 源码核对 | 支持位置轨迹与轮廓参数给定。 | [motor_mode_position.c](../../User/MotorControl/Modes/motor_mode_position.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-pv | 轮廓速度 PV | 已实现 | 固件 | 源码核对 | 按轮廓参数改变速度目标。 | [motor_mode_profile_velocity.c](../../User/MotorControl/Modes/motor_mode_profile_velocity.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-pt | 轮廓力矩 PT | 已实现 | 固件 | 源码核对 | 通过轮廓约束改变力矩目标。 | [motor_mode_profile_torque.c](../../User/MotorControl/Modes/motor_mode_profile_torque.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-profile-config | 轮廓参数配置 | 已实现 | 固件 | 源码核对 | 0x5F 支持轮廓参数配置与查询。 | [jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-pvt | PVT 轨迹队列 | 已实现 | 固件 | 源码核对 | `0x50` 支持 8 点队列、预装载、插值及超时处理。 | [motor_cyclic.h](../../User/MotorControl/ControlProcess/motor_cyclic.h)、[motor_cyclic.c](../../User/MotorControl/ControlProcess/motor_cyclic.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-cubic | 三次样条轨迹指令 | 预留 | 固件 | 待验证 | 0x51 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-trapezoid | 梯形轨迹指令 | 预留 | 固件 | 待验证 | 0x52 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-scurve | S 曲线轨迹指令 | 预留 | 固件 | 待验证 | 0x53 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |

### 周期同步与多轴协调

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| motion-cyclic | 周期同步位置 CSP | 已实现 | 固件 | 源码核对 | 0x56 支持周期位置目标。 | [motor_mode_cyclic.c](../../User/MotorControl/Modes/motor_mode_cyclic.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-csv | 周期同步速度 CSV | 已实现 | 固件 | 源码核对 | 0x57 支持周期速度目标。 | [motor_mode_cyclic.c](../../User/MotorControl/Modes/motor_mode_cyclic.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-cst | 周期同步力矩 CST | 已实现 | 固件 | 源码核对 | 0x58 支持周期力矩目标。 | [motor_mode_cyclic.c](../../User/MotorControl/Modes/motor_mode_cyclic.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-sync-frame | 周期与广播同步帧 | 已实现 | 固件 | 源码核对 | 0x80 和 0xF2 进入同步处理路径。 | [jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c)、[motor_cyclic.c](../../User/MotorControl/ControlProcess/motor_cyclic.c) |
| motion-canopen-sync | CANopen 同步命令 | 预留 | 固件 | 待验证 | 0x55 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-gear | 电子齿轮 | 预留 | 固件 | 待验证 | 0x5C 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-cam | 电子凸轮 | 预留 | 固件 | 待验证 | 0x5D 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-multi-joint | 多关节同步轨迹协调 | 候选 | 系统级 | 待验证 | 定义时间基准、丢帧策略及跨节点同步误差指标。 | — |

### 柔顺与力控

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| motion-mit | MIT 控制 | 已实现 | 固件 | 源码核对 | 支持位置、速度、刚度、阻尼和前馈力矩给定。 | [motor_mode_mit.c](../../User/MotorControl/Modes/motor_mode_mit.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-zero-force | 零力模式 | 已实现 | 固件 | 源码核对 | `0x36` 可进入零力模式，走专用的补偿控制路径。 | [motor_mode_zero_force.c](../../User/MotorControl/Modes/motor_mode_zero_force.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-advanced-force | 独立阻抗控制 | 预留 | 固件 | 待验证 | 0x30 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-admittance | 导纳控制 | 预留 | 固件 | 待验证 | 0x31 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-force | 力控制 | 预留 | 固件 | 待验证 | 0x32 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-hybrid | 力位混合 | 预留 | 固件 | 待验证 | 0x33 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-gravity | 重力补偿 | 预留 | 固件 | 待验证 | 0x34 / 0x39 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-collision | 碰撞检测 | 预留 | 固件 | 待验证 | 0x35 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-constant-force | 恒力控制 | 预留 | 固件 | 待验证 | 0x37 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-variable-impedance | 变阻抗 | 预留 | 固件 | 待验证 | 0x38 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-landing | 落地缓冲 | 预留 | 固件 | 待验证 | 0x3A 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |

### 负载模拟

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| motion-load | 被动恒转矩负载 | 已实现 | 固件 | 源码核对 | 0x60 对拖恒转矩模式已接入。 | [motor_mode_load_sim.c](../../User/MotorControl/Modes/motor_mode_load_sim.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-dynamic-load | 动态转矩负载 | 预留 | 固件 | 待验证 | 0x61 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-quadratic-load | 平方转矩负载 | 预留 | 固件 | 待验证 | 0x62 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-power-load | 恒功率负载 | 预留 | 固件 | 待验证 | 0x63 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-friction-load | 摩擦负载 | 预留 | 固件 | 待验证 | 0x64 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-inertia-load | 惯量模拟 | 预留 | 固件 | 待验证 | 0x65 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-duty-profile | 工况谱复现 | 预留 | 固件 | 待验证 | 0x66 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-impact-load | 冲击负载 | 预留 | 固件 | 待验证 | 0x67 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |

### 点动、示教与外部输入

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| motion-jog | 点动 JOG | 已实现 | 固件 | 源码核对 | `0x73` 可按速度点动并处理退出。 | [motor_mode_jog.c](../../User/MotorControl/Modes/motor_mode_jog.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-step-dir | 脉冲方向输入 | 预留 | 固件 | 待验证 | 0x70 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-analog-input | 模拟量速度输入 | 预留 | 固件 | 待验证 | 0x71 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-pwm-input | PWM 输入 | 预留 | 固件 | 待验证 | 0x72 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| motion-safe-teach | 示教模式 | 预留 | 固件 | 待验证 | 0x74 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |

<a name="feature-module-cal-l1"></a>

## 标定与补偿

### L1 驱动底层

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| cal-l1 | L1 ADC 零偏标定 | 已实现 | 固件 | 源码核对 | 读取并校验相电流 ADC 偏置。 | [calib_level1_driver.c](../../User/MotorCalibration/calib_level1_driver.c) |
| cal-adc-gain | L1 ADC 增益标定 | 预留 | 固件 | 待验证 | L1 已定义子项，当前落在占位分支。 | [calib_level1_driver.c](../../User/MotorCalibration/calib_level1_driver.c) |
| cal-current-sensor | L1 电流传感器标定 | 预留 | 固件 | 待验证 | L1 已定义子项，当前落在占位分支。 | [calib_level1_driver.c](../../User/MotorCalibration/calib_level1_driver.c) |
| cal-temp-sensor | L1 温度传感器标定 | 预留 | 固件 | 待验证 | L1 已定义子项，当前落在占位分支。 | [calib_level1_driver.c](../../User/MotorCalibration/calib_level1_driver.c) |
| cal-vbus | L1 母线电压标定 | 预留 | 固件 | 待验证 | L1 已定义子项，当前落在占位分支。 | [calib_level1_driver.c](../../User/MotorCalibration/calib_level1_driver.c) |
| cal-l1-deadtime | L1 驱动死区标定 | 预留 | 固件 | 待验证 | L1 已定义子项，当前落在占位分支。 | [calib_level1_driver.c](../../User/MotorCalibration/calib_level1_driver.c) |

### L2 电机电气参数

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| cal-l2 | L2 相序识别 | 已实现 | 固件 | 源码核对 | 识别电机相序及方向相关信息。 | [calib_level2_motor.c](../../User/MotorCalibration/calib_level2_motor.c) |
| cal-pole-pairs | L2 极对数辨识 | 已实现 | 固件 | 源码核对 | 按电角运动与机械反馈估计极对数。 | [calib_level2_motor.c](../../User/MotorCalibration/calib_level2_motor.c) |
| cal-resistance | L2 相电阻辨识 | 已实现 | 固件 | 源码核对 | 计算电机电阻参数。 | [calib_level2_motor.c](../../User/MotorCalibration/calib_level2_motor.c) |
| cal-inductance-d | L2 d 轴电感辨识 | 已实现 | 固件 | 源码核对 | 测量 d 轴电感。 | [calib_level2_motor.c](../../User/MotorCalibration/calib_level2_motor.c) |
| cal-inductance-q | L2 q 轴电感辨识 | 已实现 | 固件 | 源码核对 | 测量 q 轴电感。 | [calib_level2_motor.c](../../User/MotorCalibration/calib_level2_motor.c) |
| cal-flux | L2 磁链辨识 | 已实现 | 固件 | 源码核对 | 按运行测量估算电机磁链。 | [calib_level2_motor.c](../../User/MotorCalibration/calib_level2_motor.c) |

### L3 编码器校准

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| cal-l3 | L3 编码器零偏标定 | 已实现 | 固件 | 源码核对 | 计算校准零偏并经标定流程提交。 | [calib_level3_encoder.c](../../User/MotorCalibration/calib_level3_encoder.c) |
| cal-encoder-direction | L3 编码器方向标定 | 已实现 | 固件 | 源码核对 | 识别编码器方向。 | [calib_level3_encoder.c](../../User/MotorCalibration/calib_level3_encoder.c) |
| cal-linearity | L3 线性度标定 | 预留 | 固件 | 待验证 | L3 已定义子项，当前落在占位分支。 | [calib_level3_encoder.c](../../User/MotorCalibration/calib_level3_encoder.c) |
| cal-sincos | L3 正余弦标定 | 预留 | 固件 | 待验证 | L3 已定义子项，当前落在占位分支。 | [calib_level3_encoder.c](../../User/MotorCalibration/calib_level3_encoder.c) |
| cal-multiturn-zero | L3 多圈零位标定 | 预留 | 固件 | 待验证 | L3 已定义子项，当前落在占位分支。 | [calib_level3_encoder.c](../../User/MotorCalibration/calib_level3_encoder.c) |

### L4 力矩系数

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| cal-l4 | L4 力矩常数 Kt | 已实现 | 固件 | 源码核对 | 依据极对数和磁链计算 Kt 并提交 MotorInfo。 | [calib_level4_torque.c](../../User/MotorCalibration/calib_level4_torque.c)、[motor_info_calib.c](../../User/AppServices/ParamService/motor_info_calib.c) |

### L5 非线性补偿

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| cal-cogging | L5.1 齿槽转矩补偿 | 已实现 | 固件 | 源码核对 | 支持爬行、匀速标定及补偿表，静态点位法需要额外开启编译选项。 | [calib_level5_nonlinear.c](../../User/MotorCalibration/calib_level5_nonlinear.c)、[calib_config.h](../../User/MotorCalibration/calib_config.h) |
| cal-deadtime | L5.3 死区补偿标定 | 已实现 | 固件 | 源码核对 | 支持三点标定并写入死区补偿参数。 | [calib_level5_nonlinear.c](../../User/MotorCalibration/calib_level5_nonlinear.c) |
| cal-friction | 运行时摩擦补偿 | 已实现 | 固件 | 源码核对 | 控制路径已有运行时摩擦补偿。 | [friction_comp.c](../../User/MotorAlgorithms/friction_comp.c) |
| cal-cogging-result | 齿槽曲线读回与确认 | 已实现 | 固件 | 源码核对 | 0x99 支持候选曲线读回、确认和放弃。 | [jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| cal-saturation | 磁饱和辨识 | 预留 | 固件 | 待验证 | 磁饱和辨识的子模式已经定义，当前没有完整执行过程。 | [calib_level5_nonlinear.c](../../User/MotorCalibration/calib_level5_nonlinear.c) |
| cal-friction-ident | L5 摩擦系数自动辨识 | 预留 | 固件 | 待验证 | 自动辨识子项已定义，执行路径仍为占位。 | [calib_level5_nonlinear.c](../../User/MotorCalibration/calib_level5_nonlinear.c) |

### L6 机械辨识与整定

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| cal-pid | L6.4 PID 自整定 | 已实现 | 固件 | 源码核对 | 提供 PID 整定计算及结果提交路径。 | [calib_level6_system.c](../../User/MotorCalibration/calib_level6_system.c)、[motor_pid_autotune.c](../../User/MotorControl/PidManager/motor_pid_autotune.c) |
| cal-l6 | L6 惯量辨识 | 已实现 | 固件 | 源码核对 | 已有惯量辨识与结果回填。 | [calib_level6_system.c](../../User/MotorCalibration/calib_level6_system.c) |
| cal-damping | L6 阻尼辨识 | 预留 | 固件 | 待验证 | 已定义子项，执行过程尚未接入。 | [calib_level6_system.c](../../User/MotorCalibration/calib_level6_system.c) |
| cal-backlash | L6 回程间隙辨识 | 预留 | 固件 | 待验证 | 已定义子项，执行过程尚未接入。 | [calib_level6_system.c](../../User/MotorCalibration/calib_level6_system.c) |

### L7 自动标定与流程管理

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| cal-l7 | L7 自动标定流程 | 已实现 | 固件 | 源码核对 | 按配置编排标定子项，支持失败停止、跳过或重试。 | [calib_level7_auto.c](../../User/MotorCalibration/calib_level7_auto.c)、[calib_mgr.c](../../User/MotorCalibration/calib_mgr.c) |
| cal-progress | 标定进度与中止 | 已实现 | 固件 | 源码核对 | 通过 0x97 / 0x98 查询标定进度或中止。 | [jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c)、[calib_mgr.c](../../User/MotorCalibration/calib_mgr.c) |

### 标定扩展与验收

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| cal-multi-temp | 跨温度校准 | 候选 | 固件 | 待验证 | 记录冷机与热机参数重复性，评估是否要保留两套标定映射。 | — |
| cal-factory | 产线标定模板与追溯 | 候选 | 系统级 | 待验证 | 按电机型号配置标定流程，并留存结果、异常及工位信息。 | — |
| cal-regression | 标定前后效果对比 | 候选 | 系统级 | 待验证 | 按空载电流、转矩纹波或跟踪误差建立可重复的验收记录。 | — |

<a name="feature-module-fault-driver"></a>

## 故障与保护

### 功率级与电气保护

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| fault-driver | 驱动 nFAULT 检测 | 已实现 | 固件 | 源码核对 | 快速检测路径接入驱动硬件故障。 | [fault_detect_fast.c](../../User/AppServices/FaultManager/fault_detect_fast.c) |
| fault-peak | 峰值相电流保护 | 已实现 | 固件 | 源码核对 | 检测峰值过流，动作按故障码表配置。 | [fault_detect_fast.c](../../User/AppServices/FaultManager/fault_detect_fast.c)、[fault_param.csv](../../User/Tools/fault_param_gen/fault_param.csv) |
| fault-bus | 母线过压与欠压保护 | 已实现 | 固件 | 有离线用例 | 快速检测母线电压越限。 | [fault_detect_fast.c](../../User/AppServices/FaultManager/fault_detect_fast.c)、[test_protection_hysteresis.c](../../User/AppServices/FaultManager/tests/test_protection_hysteresis.c) |
| fault-log | 持续过流记录 | 已实现 | 固件 | 源码核对 | 0x2203 采用默认记录动作，检测含恢复回差。 | [fault_detect_slow.c](../../User/AppServices/FaultManager/fault_detect_slow.c)、[fault_param.csv](../../User/Tools/fault_param_gen/fault_param.csv) |

### 温度保护与降额

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| fault-winding-stop | 绕组过热停机 | 已实现 | 固件 | 有离线用例 | 绕组过热故障 `0x4101` 按默认码表执行斜坡停机。 | [fault_param.csv](../../User/Tools/fault_param_gen/fault_param.csv)、[fault_manager.c](../../User/AppServices/FaultManager/fault_manager.c)、[test_drive_stop_reporting.c](../../User/AppServices/FaultManager/tests/test_drive_stop_reporting.c) |
| fault-thermal-log | 驱动器和绕组温度告警 | 已实现 | 固件 | 源码核对 | 0x3201 与 0x4204 默认记录上报。 | [fault_detect_slow.c](../../User/AppServices/FaultManager/fault_detect_slow.c)、[fault_param.csv](../../User/Tools/fault_param_gen/fault_param.csv) |
| fault-thermal-model | 热模型与主动降额 | 候选 | 固件 | 待验证 | 把告警和降额策略显式配置，验收长时负载与温度恢复。 | — |

### 运动与反馈保护

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| fault-speed | 电机超速保护 | 已实现 | 固件 | 源码核对 | 按快速检测阈值识别超速。 | [fault_detect_fast.c](../../User/AppServices/FaultManager/fault_detect_fast.c) |
| fault-follow | CSP / PVT 跟随误差 | 已实现 | 固件 | 有离线用例 | 周期位置和 PVT 位置模式检测跟随误差。 | [fault_detect_fast.c](../../User/AppServices/FaultManager/fault_detect_fast.c)、[test_protection_hysteresis.c](../../User/AppServices/FaultManager/tests/test_protection_hysteresis.c) |
| fault-general-follow | 通用跟随误差 | 预留 | 固件 | 待验证 | 通用模式检测分支保留，默认开关关闭。 | [fault_manager.h](../../User/AppServices/FaultManager/fault_manager.h)、[fault_detect_fast.c](../../User/AppServices/FaultManager/fault_detect_fast.c) |
| fault-optional | 编码器健康与跳变告警 | 预留 | 固件 | 待验证 | 位置丢失、消磁、通信中断与跳变检测默认关闭。 | [fault_manager.h](../../User/AppServices/FaultManager/fault_manager.h)、[fault_detect_fast.c](../../User/AppServices/FaultManager/fault_detect_fast.c) |
| fault-soft-limit | 软限位检测 | 预留 | 固件 | 待验证 | 软限位检测分支默认关闭。 | [fault_manager.h](../../User/AppServices/FaultManager/fault_manager.h)、[fault_detect_fast.c](../../User/AppServices/FaultManager/fault_detect_fast.c) |

### 急停与通信失联

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| fault-estop | 紧急停止 | 已实现 | 固件 | 源码核对 | 0x03 接入紧急停止状态处理。 | [jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c)、[system_state.c](../../User/AppServices/StateMachine/system_state.c) |
| fault-can-loss | CAN 通信失联检测 | 已实现 | 固件 | 源码核对 | CAN 通信层接入失联检查及故障上报。 | [dev_commun_can.c](../../User/Devices/dev_commun_can.c)、[jm_host_commun.c](../../User/AppServices/ParamService/jm_host_commun.c) |
| fault-safe-input | 独立硬件安全输入 | 候选 | 待定板卡 | 待验证 | 与硬件设计一起评估安全输入和使能反馈。 | — |
| fault-supervision | 双端通信看门狗策略 | 候选 | 系统级 | 待验证 | 分别验证 CAN 和 UART 中断后的停机、重连及再使能边界。 | — |

### 故障记录、恢复与配置

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| fault-report | 故障摘要与详情 | 已实现 | 固件 | 源码核对 | 0xAA / 0xAB 可读摘要、活动详情或历史详情。 | [jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c)、[fault_manager.c](../../User/AppServices/FaultManager/fault_manager.c) |
| fault-clear | 故障锁存与历史清除 | 已实现 | 固件 | 源码核对 | 0xB0 支持清除对应锁存或历史。 | [jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c)、[fault_manager.c](../../User/AppServices/FaultManager/fault_manager.c) |
| fault-live-config | 保护阈值在线应用 | 部分实现 | 固件 | 源码核对 | 部分 FaultParam 阈值可在线刷新，映射到运行参数的部分阈值仍在初始化时加载。 | [jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c)、[motor_profile.c](../../User/Config/motor_profile.c)、[motor_loop.c](../../User/MotorControl/CascadeControl/motor_loop.c) |
| fault-event | 故障主动推送 | 预留 | 固件 | 待验证 | 0xAC 已预留，当前协议路径返回未支持。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c) |
| fault-postmortem | 故障快照持久化 | 候选 | 固件 | 待验证 | 保存有限条触发前后关键量，验收掉电恢复和存储寿命。 | — |

<a name="feature-module-comm-uart"></a>

## 通信与配置

### 传输与节点管理

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| comm-uart | 串口通信与恢复 | 已实现 | 固件 | 有离线用例 | 统一命令协议经 UART 帧收发，USART 恢复路径有离线用例。 | [jm_proto_uart.c](../../User/Protocol/joint_proto/jm_proto_uart.c)、[test_usart_recovery.c](../../User/Driver/tests/test_usart_recovery.c) |
| comm-can | CAN / CAN FD 帧传输 | 已实现 | 固件 | 源码核对 | 标准功能包括扩展标识、分帧及 0xF3 模式配置。 | [jm_proto_can.c](../../User/Protocol/joint_proto/jm_proto_can.c)、[jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c) |
| comm-can-discovery | CAN 节点发现与辨识 | 已实现 | 固件 | 源码核对 | 支持 0xF4 发现、0xF5 改址及 0xF6 辨识。 | [jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c)、[jm_proto_can.c](../../User/Protocol/joint_proto/jm_proto_can.c) |
| comm-device-info | 设备信息与心跳 | 已实现 | 固件 | 源码核对 | 0xD0–0xD2 提供设备身份、名称与心跳。 | [jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c) |
| comm-set-can-id | CAN 节点 ID 持久配置 | 已实现 | 固件 | 源码核对 | 0xF0 写入设备地址并在重启后加载。 | [jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| comm-can-baud | CAN 波特率配置 | 已实现 | 固件 | 源码核对 | 0xF1 提供波特率选择，重启生效。 | [jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| comm-preset-trigger | 预存指令与广播触发 | 预留 | 固件 | 待验证 | `0x81` / `0x82` 返回 `NOT_SUPPORTED`。 | [jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c) |
| comm-standard-bridge | 标准总线适配 | 候选 | 系统级 | 待验证 | 评估 CANopen CiA 402、EtherCAT 或 ROS 2 接入的具体边界。 | — |

### 运行参数与控制配置

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| comm-zero | 输出轴零位配置 | 已实现 | 固件 | 有离线用例 | `0x08` 读取、设置及恢复零位或坐标配置。配置命令本身保持电机静止。 | [jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c)、[test_position_config.c](../../User/AppServices/ParamService/tests/test_position_config.c) |
| comm-softstart | 缓启动参数选择 | 已实现 | 固件 | 源码核对 | `softstart_valid` 可写，0 使用固件默认参数，1 使用 MotorInfo 中的缓启动参数。 | [motor_info.csv](../../User/Tools/motor_info_gen/motor_info.csv)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| comm-runtime-access | 运行参数在线操作 | 已实现 | 固件 | 源码核对 | 0xE0–0xE3 和 0xE5 支持运行参数访问或恢复。 | [jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| comm-softstart-params | 缓启动配置读写 | 已实现 | 固件 | 源码核对 | 0xA3 / 0xA4 管理运行时渐变参数。 | [jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| comm-pid-source | PID 来源与实时参数 | 已实现 | 固件 | 源码核对 | 0xA1/0xA2 和 0xA5/0xA6 支持来源、参数读写及调试模式约束。 | [jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| comm-runtime-params | 运行参数独立保存 | 部分实现 | 固件 | 源码核对 | `0xE0`–`0xE5` 提供运行参数访问，`0xE4` 保存回调缺少独立持久化实现。 | [jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c)、[jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c) |
| comm-save-alias | 旧版通用配置保存命令 | 预留 | 固件 | 待验证 | 0xB3 有处理分支但模式入口当前未开放。MotorInfo 固化使用 0xEA。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |

### MotorInfo 与整机配置

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| comm-persist | MotorInfo 掉电保存 | 已实现 | 固件 | 源码核对 | `0xEA` 默认写入板载 EEPROM 接口存储，含 CRC 校验及写后读回，片内 Flash 备份默认关闭。 | [motor_info_storage.c](../../User/AppServices/ParamService/motor_info_storage.c)、[motor_info_storage.h](../../User/AppServices/ParamService/motor_info_storage.h)、[jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c) |
| comm-motor-info | MotorInfo 单项读写 | 已实现 | 固件 | 有离线用例 | 0xE6 / 0xE7 提供读写并遵守字段权限。 | [jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c)、[test_motor_info_readonly.c](../../User/AppServices/ParamService/tests/test_motor_info_readonly.c) |
| comm-motor-info-bulk | MotorInfo 批量读写 | 已实现 | 固件 | 源码核对 | 0xE8 / 0xE9 提供批量读写并遵守权限。 | [jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| comm-motor-info-reset | MotorInfo 默认恢复、清标定与擦除 | 已实现 | 固件 | 源码核对 | 0xEB–0xED 提供不同恢复及擦除入口。 | [jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| comm-factory-command | 通用恢复出厂命令 | 预留 | 固件 | 待验证 | 0xB4 有协议定义。MotorInfo 的恢复默认与擦除入口另列。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| comm-profile-migration | 配置版本迁移 | 候选 | 系统级 | 待验证 | 保留可兼容参数并输出校验结果，验证旧参数备份和恢复。 | — |

### 复位与固件升级

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| comm-reset | 受控软件复位 | 已实现 | 固件 | 源码核对 | 0x07 校验请求并延时复位。 | [jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| comm-bootloader | 进入 Bootloader 入口 | 已实现 | 固件 | 源码核对 | 0xB2 接入模式切换和 Bootloader 请求处理。 | [jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| comm-ota | 在线固件升级 | 预留 | 固件 | 待验证 | OTA `0xCC`–`0xCF` 已保留命令号，当前返回 `NOT_SUPPORTED`。 | [jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c) |
| comm-upgrade-auth | 固件升级完整性与回滚 | 候选 | 固件 | 待验证 | 评估镜像校验、版本兼容和断电恢复，定义失败时的恢复验证。 | — |

<a name="feature-module-diag-telemetry"></a>

## 观测与调试

### 反馈、遥测与录波

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| diag-telemetry | 周期遥测订阅 | 已实现 | 固件 | 源码核对 | `0xCB` 配置数据组选项及周期，`0xCA` 发送合并后的订阅数据。 | [jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c)、[jm_host_commun.c](../../User/AppServices/ParamService/jm_host_commun.c) |
| diag-trace | TRACE 波形采样 | 已实现 | 固件 | 源码核对 | `0xB9` 配置采样，`0xBA` 回传批量数据，固件缓冲为 512 点。 | [motor_observer.c](../../User/MotorControl/CascadeControl/motor_observer.c)、[motor_observer.h](../../User/MotorControl/CascadeControl/motor_observer.h)、[jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c) |
| diag-current-capture | 异常相电流录波 | 已实现 | 固件可选编译 | 源码核对 | 启用相电流录波的固件构建支持 0xBB 控制录波及读取冻结结果，缓冲为 128 点。 | [dev_config_board.h](../../Board/V2/Config/dev_config_board.h)、[motor_observer.c](../../User/MotorControl/CascadeControl/motor_observer.c)、[jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c) |
| diag-feedback | 按需反馈与状态 | 已实现 | 固件 | 源码核对 | 0xC0–0xC7 提供实时反馈、状态及专项读数。 | [jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c) |
| diag-time-alignment | 全链路时间对齐 | 候选 | 系统级 | 待验证 | 对齐固件采样、上位机到达时间与多节点日志，验收时间戳误差。 | — |

### 性能与专项测试

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| diag-bode | 扫频与 Bode 数据 | 已实现 | 固件 | 源码核对 | `0x76` 逐频点扫频，测量结果可供上位机绘制频响。 | [motor_mode_test_sweep.c](../../User/MotorControl/Modes/motor_mode_test_sweep.c)、[motor_observer.c](../../User/MotorControl/CascadeControl/motor_observer.c)、[jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c) |
| diag-aging | 独立老化测试模式 | 预留 | 固件 | 待验证 | 0x75 有协议定义，当前执行入口未接入。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| diag-ctrl-test | 专项环路测试指令 | 预留 | 固件 | 待验证 | 0x7A / 0x7B 有独立指令定义，日常 PID 调试走现有 PID 路径。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| diag-cogging-test | 独立齿槽转矩测试 | 预留 | 固件 | 待验证 | 0x77 尚未接通，已有 L5 标定和曲线读回见标定模块。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| diag-friction-test | 独立摩擦测试 | 预留 | 固件 | 待验证 | 0x78 有独立测试命令定义，尚未接通。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| diag-inertia-test | 独立惯量测试 | 预留 | 固件 | 待验证 | 0x79 有独立测试命令定义，L6 惯量标定另列。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |

### 固件调试与资源观测

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| diag-timing | DWT 耗时观测 | 已实现 | 固件 | 源码核对 | 提供 OFF / TOTAL / FULL 打点编译档位，遥测按板级和调试开关配置。 | [debug_config.h](../../User/Config/debug_config.h)、[dev_dwt_counter.c](../../User/Devices/dev_dwt_counter.c) |
| diag-debug-channel | 通用调试通道 | 已实现 | 固件 | 源码核对 | 0xC9 可读下位机挂接的调试量。 | [jm_proto.c](../../User/Protocol/joint_proto/jm_proto.c)、[motor_observer.c](../../User/MotorControl/CascadeControl/motor_observer.c) |
| diag-single-step | 单步调试命令 | 预留 | 固件 | 待验证 | 0xB8 有协议定义，当前模式入口未开放。 | [jm_cmd_def.h](../../User/Protocol/joint_proto/jm_cmd_def.h)、[jm_proto_ops.c](../../User/Protocol/joint_proto/jm_proto_ops.c) |
| diag-budget | RAM / Flash 与控制拍预算看板 | 候选 | 系统级 | 待验证 | 按板卡汇总链接报告、采样缓冲和 ISR 耗时，记录变更前后差异。 | — |

### 仿真与诊断回放

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| diag-virtual | 固件虚拟电机 | 已实现 | 固件可选编译 | 源码核对 | 可切换 `MOTOR_LOOP_ENABLE_DEV_DRIVER` 编译虚拟电机，复用 FOC 控制路径。 | [motor_loop_config.h](../../User/MotorControl/CascadeControl/motor_loop_config.h)、[dev_motor_virtual.c](../../User/MotorControl/CascadeControl/dev_motor_virtual.c) |
| diag-session-replay | 诊断会话导入与回放 | 候选 | 系统级 | 待验证 | 将波形、故障、参数快照关联成可重复打开的诊断记录。 | — |

<a name="feature-module-studio-connection"></a>

## JM Studio 上位机

### 连接、节点与报文

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| studio-connection | 连接与链路选择 | 已实现 | Windows | 源码核对 | 支持串口、CAN 和虚拟传输入口。 | `ui/panels/connection_panel.py`、`transport/serial_transport.py`、`transport/can_transport.py` |
| studio-can-tools | CAN 设备管理与调试发送 | 已实现 | Windows | 源码核对 | 包含设备查找、配置和 CAN 帧发送工具。 | `ui/can_device_manager.py`、`ui/panels/can_send_dialog.py` |
| studio-fleet | 多关节设备工作区 | 候选 | Windows | 待验证 | 按节点查看状态并隔离控制目标，验证切换和连接恢复。 | — |

### 操作面板与运动模式

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| studio-control | 运动控制面板 | 已实现 | Windows | 源码核对 | 日常控制模式、状态按钮与目标参数操作。 | `ui/panels/control_panel.py`、`ui/panels/motion_panel.py` |
| studio-cyclic | 周期同步界面 | 已实现 | Windows | 源码核对 | JM Studio 已接入 CSP、CSV 和 CST 控制界面。 | `ui/panels/motion_mode_config.py`、`ui/panels/control_panel.py` |
| studio-zero | 坐标和关节零位 | 已实现 | Windows | 源码核对 | 提供关节零位读写界面。 | `ui/panels/position_zero.py` |

### 实时监控与波形

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| studio-monitor | 实时反馈与遥测 | 已实现 | Windows | 源码核对 | 显示反馈和订阅数据。 | `ui/panels/feedback_panel.py`、`ui/panels/telemetry_panel.py` |
| studio-power | 功率与温度监控 | 已实现 | Windows | 源码核对 | 显示母线功率及温度等观测数据。 | `ui/panels/power_panel.py` |
| studio-state | 状态机查看 | 已实现 | Windows | 源码核对 | 显示固件的实时状态机信息。 | `ui/panels/state_machine_panel.py` |
| studio-waveform | 调试波形 | 已实现 | Windows | 源码核对 | 提供实时曲线窗口和波形配置。 | `ui/panels/debug_plot_window.py`、`ui/panels/plot_panel.py` |
| studio-export | 曲线历史与导出 | 已实现 | Windows | 源码核对 | 管理波形历史记录并提供导出接口。 | `ui/curve_export.py`、`ui/plot_history.py` |

### 标定、PID 与扫频

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| studio-calibration | 电机标定与结果查看 | 已实现 | Windows | 源码核对 | 提供标定执行入口、进度及结果显示。 | `ui/panels/calibration_panel.py`、`ui/main_window.py` |
| studio-pid | PID 调试与整定 | 已实现 | Windows | 源码核对 | 提供 PID 参数编辑、调试和整定结果处理。 | `ui/panels/pid_panel.py`、`ui/panels/pid_waveform_window.py` |
| studio-bode | 扫频与频响视图 | 已实现 | Windows | 源码核对 | 调用扫频并绘制 Bode 曲线。 | `ui/panels/bode_sweep_panel.py`、`core/bode_analysis.py` |

### 参数与预设管理

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| studio-config | MotorInfo 配置管理 | 已实现 | Windows | 源码核对 | 支持参数访问和权限约束。 | `ui/panels/param_panel.py` |
| studio-softstart | 缓启动设置面板 | 已实现 | Windows | 源码核对 | 通过缓启动页调整参数和状态。 | `ui/panels/softstart_panel.py` |
| studio-presets | 参数预设管理 | 已实现 | Windows | 源码核对 | 本地管理参数预设与编辑。 | `ui/preset_store.py`、`ui/preset_manage_dialog.py` |
| studio-csv | CSV 资源选择与重载 | 已实现 | Windows | 源码核对 | 支持选择参数资源文件及重新加载。 | `ui/csv_load_dialog.py`、`ui/main_window.py` |
| studio-config-diff | 写入前参数差异预览 | 候选 | Windows | 待验证 | 对比目标配置和当前读回值，明确可写字段及批量失败结果。 | — |

### 故障与固件维护

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| studio-fault | 故障诊断与记录 | 已实现 | Windows | 源码核对 | 提供故障摘要、详情、掩码配置及会话记录。 | `ui/panels/fault_info_panel.py`、`core/fault_session.py` |
| studio-update-wizard | 固件升级与恢复向导 | 候选 | Windows | 待验证 | 依赖固件升级接入，涵盖版本校验、进度和恢复入口。 | — |

### 数字孪生与三维显示

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| studio-twin | 虚拟传输与电机数字孪生 | 已实现 | Windows | 源码核对 | 虚拟引擎承接仿真的控制与反馈。 | `transport/virtual_engine/digital_twin.py`、`transport/virtual_engine/virtual_transport.py` |
| studio-3d | 三维关节可视化 | 已实现 | Windows | 源码核对 | 在上位机内查看关节运动姿态。 | `ui/panels/motor3d_panel.py` |

<a name="feature-module-test-board-build"></a>

## 测试与交付

### 构建与发布

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| test-board-build | 固件构建工程 | 已实现 | 固件 | 源码核对 | 仓库包含 Keil 固件构建工程和板级配置选择入口。 | [JointMotorApp.uvprojx](../../Board/V2/MDK-ARM/JointMotorApp.uvprojx)、[board_select.h](../../User/Config/board_select.h) |
| test-studio-release | JM Studio Windows 发布入口 | 已实现 | Windows | 源码核对 | 当前上位机版本有 Windows 打包入口。 | `packaging/build_release.ps1` |

### 固件验证

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| test-offline | 固件关键能力离线用例 | 已实现 | 固件 | 有离线用例 | 覆盖故障回差、斜坡停机、零位、参数权限及串口恢复。 | [test_protection_hysteresis.c](../../User/AppServices/FaultManager/tests/test_protection_hysteresis.c)、[test_position_config.c](../../User/AppServices/ParamService/tests/test_position_config.c)、[test_usart_recovery.c](../../User/Driver/tests/test_usart_recovery.c) |
| test-hil | 硬件在环与故障注入 | 候选 | 系统级 | 待验证 | 以低风险台架复现超时、反馈异常与保护状态，记录可重复结果。 | — |

<a name="feature-module-product-spec-model"></a>

## 产品规格与集成

### 型号、配置与验收追溯

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-spec-model | 型号与选型基线 | 待补齐 | 产品模组 | 待验证 | 确认产品型号、驱动板、绕组、减速比、编码器及可选件的组合，建立可追溯的型号表。 | — |
| product-spec-trace | 需求到验收的追溯 | 待补齐 | 产品模组 | 待验证 | 给关键指标分配需求编号，关联设计版本、测试用例、样品与判定规则。 | — |
| product-spec-limit | 限值与配置清单 | 待补齐 | 产品模组 | 待验证 | 明确可写参数、出厂默认值、允许范围和不同型号的配置差异。 | — |

### 性能规格与任务循环

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-spec-continuous-torque | 连续输出能力 | 待补齐 | 产品模组 | 待验证 | 定义连续输出转矩和速度包络，标注供电、环境温度、散热和安装条件。 | — |
| product-spec-peak-rating | 峰值转矩与峰值持续时间 | 待补齐 | 产品模组 | 待验证 | 按型号定义峰值、持续时间、重复周期、恢复条件及过热保护边界。 | — |
| product-spec-speed | 额定转速与最高转速 | 待补齐 | 产品模组 | 待验证 | 明确输出轴与电机侧速度口径，记录轻载和带载边界。 | — |
| product-spec-accuracy | 定位与力矩精度规格 | 待补齐 | 产品模组 | 待验证 | 规定定位精度、重复定位、最低稳定速度、力矩精度和对应测量条件。 | — |
| product-spec-duty | 代表性任务循环定义 | 待补齐 | 产品模组 | 待验证 | 用实际运动、载荷、停留与冲击工况定义典型工作循环，关联能耗及寿命验证。 | — |

### 整机接口与环境边界

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-spec-supply | 供电与总线兼容规格 | 待补齐 | 产品模组 | 待验证 | 规定供电范围、瞬态、反接约束、额定及峰值母线电流和供电接入方式。 | — |
| product-spec-mechanical | 整机尺寸、质量与惯量 | 待补齐 | 产品模组 | 待验证 | 冻结外形、安装孔、干涉包络、质量及负载建模需用的惯量数据。 | — |
| product-spec-environment | 工作与存储环境规格 | 待补齐 | 产品模组 | 待验证 | 按产品用途定义温度、湿度、海拔、污染和防护边界，给出降额条件。 | — |
| product-spec-interface | 机械、电气与通信接口定义 | 待补齐 | 产品模组 | 待验证 | 冻结机械基准、连接器引脚、线束、协议版本、坐标方向及输出轴单位。 | — |

<a name="feature-module-product-mech-winding"></a>

## 电机本体与机械

### 电机本体与转动件

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-mech-winding | 绕组与磁路设计基线 | 待补齐 | 产品模组 | 待验证 | 固化绕组规格、绝缘、磁材与批次替代规则，关联电磁和温升验收。 | — |
| product-mech-balance | 转动件动平衡与紧固 | 待补齐 | 产品模组 | 待验证 | 核对转子及高速转动件的动平衡、磁体保持和紧固件防松验收。 | — |

### 减速器、轴承与传动精度

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-mech-gearbox | 减速器型号与装配条件 | 待补齐 | 产品模组 | 待验证 | 核对减速比、输入与输出承载、额定寿命及润滑和装配限制。 | — |
| product-mech-bearing | 输出轴承与负载包络 | 待补齐 | 产品模组 | 待验证 | 定义允许径向力、轴向力、倾覆力矩和组合负载，并记录对应寿命工况。 | — |
| product-mech-lash | 回程间隙与迟滞 | 待补齐 | 产品模组 | 待验证 | 在双向载荷工况下分离回差、迟滞和编码器误差，给出各型号判据。 | — |
| product-mech-stiffness | 扭转刚度与传动精度 | 待补齐 | 产品模组 | 待验证 | 测定载荷与变形关系及周期性传动误差，记录磨合前后的变化。 | — |
| product-mech-lubrication | 润滑、密封与维护 | 待补齐 | 产品模组 | 待验证 | 定义润滑剂、填充、密封设计与维护周期，核对高低温及寿命后状态。 | — |

### 结构接口与装配

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-mech-mount | 安装与输出法兰配合 | 待补齐 | 产品模组 | 待验证 | 给出安装基准、螺纹、紧固、定位公差和承载测试方法。 | — |
| product-mech-travel | 有效行程与机械止挡 | 待补齐 | 产品模组 | 待验证 | 明确可转范围、干涉与机械止挡适用性，记录过行程损伤和复位条件。 | — |
| product-mech-assembly | 机械装配与紧固验证 | 待补齐 | 产品模组 | 待验证 | 把现有 CAD 和装配件关联到冻结图纸、关键公差、紧固规程及检验记录。 | — |

### 传感、线束与抱闸

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-mech-encoder-mount | 编码器安装与零位基准 | 待补齐 | 产品模组 | 待验证 | 验证间隙、同轴度、磁体固定和更换后零位一致性。 | — |
| product-mech-harness | 线束、连接器与防呆 | 待补齐 | 产品模组 | 待验证 | 核对穿线、应力释放、防反插、插拔寿命以及转动过程中线束的应力。 | — |
| product-mech-brake | 抱闸选型与机械验收 | 待补齐 | 产品模组 | 待验证 | 若应用选用抱闸，定义静态保持、断电动作、磨损及释放行为的验收条件。 | — |

<a name="feature-module-product-electronics-revision"></a>

## 驱动硬件与热设计

### 板卡与器件管理

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-electronics-revision | 板卡版本与原理图基线 | 待补齐 | 产品模组 | 待验证 | 将现有原理图与实际 PCB、关键 BOM、驱动版本及适配型号绑定。 | — |
| product-electronics-power-margin | 功率器件电热余量 | 待补齐 | 产品模组 | 待验证 | 验证批次、公差、最高母线电压、转矩峰值和散热条件下的器件余量。 | — |
| product-electronics-hardware-screen | 关键器件替换准入 | 待补齐 | 产品模组 | 待验证 | 确认 MOS、编码器、磁体和连接器替代品的等效性及验证范围。 | — |

### 母线与电源完整性

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-electronics-inrush | 上电浪涌与预充电 | 待补齐 | 产品模组 | 待验证 | 记录直流母线上电浪涌、电容充电行为及电源和线束允许条件。 | — |
| product-electronics-regen | 再生能量与制动工况 | 待补齐 | 产品模组 | 待验证 | 验证急减速及外部拖动下母线回灌，明确系统电源吸收能力和保护接口。 | — |
| product-electronics-reverse | 反极性与供电瞬态 | 待补齐 | 产品模组 | 待验证 | 确认反接、供电跌落、瞬态和恢复对电气状态与配置的影响。 | — |
| product-electronics-power-integrity | 电源完整性与复位 | 待补齐 | 产品模组 | 待验证 | 核对欠压、重复掉电和复位后的输出、通信及参数一致性。 | — |

### 散热与温升验证

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-electronics-temperature-sensors | 温度传感器布置与标定 | 待补齐 | 产品模组 | 待验证 | 核对绕组、功率级及热敏器件的代表性位置、容差和传感故障响应。 | — |
| product-electronics-heat-flow | 整机热阻路径与装配 | 待补齐 | 产品模组 | 待验证 | 记录绕组到外壳、板卡到外壳及外壳到安装面的传热边界和装配一致性。 | — |
| product-electronics-thermal-derating | 产品温升与降额曲线 | 待补齐 | 产品模组 | 待验证 | 建立环境、安装与载荷的降额曲线，明确保护触发及温度恢复条件。 | — |

### 布线、接地与总线

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-electronics-electrical-reference | 信号接地与屏蔽 | 待补齐 | 产品模组 | 待验证 | 核对动力、编码器和通信的参考地、屏蔽接法及环流风险。 | — |
| product-electronics-bus-physical | 多节点总线物理层 | 待补齐 | 产品模组 | 待验证 | 核对终端、拓扑、分支长度、连接器和布线约束，记录代表性线束测试。 | — |

<a name="feature-module-product-runtime-first-power-on"></a>

## 产品控制与故障恢复

### 上电、使能与再启动

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-runtime-first-power-on | 首次上电与未标定状态 | 待补齐 | 产品模组 | 待验证 | 按出厂配置验证上电、自检、未标定提示和使能条件。 | — |
| product-runtime-safe-enable | 上电使能与重连行为 | 待补齐 | 产品模组 | 待验证 | 按产品需求验证上电和通信重连时的缺省状态及驱动许可。 | — |
| product-runtime-fault-rearm | 故障后的解除与再使能 | 待补齐 | 产品模组 | 待验证 | 建立断电、过温、母线保护与通信失联的恢复条件及整机流程。 | — |

### 坐标、限位与模式切换

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-runtime-coordinate | 关节坐标和方向端到端核对 | 待补齐 | 产品模组 | 待验证 | 统一电机、电气角、输出轴、上位机及整机应用的坐标与减速比。 | — |
| product-runtime-limits | 联合限位与输出轴单位 | 待补齐 | 产品模组 | 待验证 | 补齐位置、速度、转矩的组合限制与各模式限幅行为的整机验证。 | — |
| product-runtime-mode-transition | 各模式切换验证 | 待补齐 | 产品模组 | 待验证 | 覆盖带载时的速度、位置、力矩及同步模式切换，记录连续性和允许过渡条件。 | — |

### 配置固化与安装标定

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-runtime-config-atomic | 参数固化与中断恢复 | 待补齐 | 产品模组 | 待验证 | 验证保存和恢复过程中遇到掉电、存储错误及版本不匹配时的配置状态。 | — |
| product-runtime-commissioning | 型号识别与出厂标定记录 | 待补齐 | 产品模组 | 待验证 | 验证产品型号、硬件序列号及出厂标定结果在固件和上位机中的一致性。 | — |
| product-runtime-installation | 安装后校验与零位恢复 | 待补齐 | 产品模组 | 待验证 | 形成单模块更换、整机坐标校验及历史标定无法使用时的恢复流程。 | — |

### 多模组通信联调

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-runtime-multi-node | 多模组网络联调 | 待补齐 | 产品模组 | 待验证 | 验证代表性节点数下的发现、地址管理、同步、监控延迟和带宽余量。 | — |

<a name="feature-module-product-safety-hazards"></a>

## 安全与合规

### 风险分析与功能安全接口

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-safety-hazards | 应用边界与风险分析 | 待补齐 | 产品模组 | 待验证 | 按目标安装和使用方式分析夹伤、坠落、过热、触电及失控运动场景，记录分配给模组的措施。 | — |
| product-safety-interfaces | 功能安全接口评估 | 待补齐 | 产品模组 | 待验证 | 基于应用风险确定是否需要独立的安全输入、扭矩关断或安全反馈，并定义接口责任。 | — |

### 停机、单点失效与电热安全

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-safety-stop | 停机与复位行为验证 | 待补齐 | 产品模组 | 待验证 | 定义整机急停、通信断开、过流和超温时的停止行为及重新使能条件。 | — |
| product-safety-single-fault | 关键单点失效验证 | 待补齐 | 产品模组 | 待验证 | 验证关键反馈、供电和输出级异常后的可检测性及风险控制效果。 | — |
| product-safety-electrical | 电气与热安全验证 | 待补齐 | 产品模组 | 待验证 | 按适用市场和供电条件确认绝缘、可触及温度和故障防护判据。 | — |

### 电磁兼容

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-safety-emc-plan | 电磁兼容验证范围 | 待补齐 | 产品模组 | 待验证 | 确认目标应用、适用标准、线束和接地配置，以及发射和抗扰度验收范围。 | — |
| product-safety-emissions | 传导与辐射发射 | 待补齐 | 产品模组 | 待验证 | 保存与具体样件、线束及工况对应的发射测试记录。 | — |
| product-safety-immunity | 电磁抗扰度与恢复 | 待补齐 | 产品模组 | 待验证 | 按确认范围验证受扰期间的功能状态和恢复，记录风险相关行为。 | — |

### 材料合规与安全放行

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-safety-materials | 材料和供应商合规资料 | 待补齐 | 产品模组 | 待验证 | 按销售市场核对适用的材料限制和供应商证明，维护替代件记录。 | — |
| product-safety-release | 合规与安全放行证据 | 待补齐 | 产品模组 | 待验证 | 明确产品、驱动软件、配置和出厂资料的评审版本，保存签核与应用限制。 | — |

<a name="feature-module-product-qual-continuous-load"></a>

## 型式与可靠性验证

### 负载、转矩与效率

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-qual-continuous-load | 额定连续负载验证 | 待补齐 | 产品模组 | 待验证 | 在代表性安装和散热条件下记录热稳态转矩、速度、母线功率和温升。 | — |
| product-qual-peak-torque | 峰值与堵转试验签核 | 待补齐 | 产品模组 | 待验证 | 已见峰值和堵转曲线，需要关联样件、限制条件、持续时间和判定记录。 | — |
| product-qual-efficiency | 效率、损耗和回馈测量 | 待补齐 | 产品模组 | 待验证 | 在典型转矩转速点测量输入和输出功率，区分供电损耗与机械传动损耗。 | — |
| product-qual-torque-tracking | 转矩精度与纹波验证 | 待补齐 | 产品模组 | 待验证 | 覆盖正反向、静止及低速工况，记录目标转矩与测得转矩的差异。 | — |

### 精度与动态响应

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-qual-positioning | 定位精度和重复性验证 | 待补齐 | 产品模组 | 待验证 | 测量多位置、双方向及冷热状态下的定位误差和重复性。 | — |
| product-qual-response | 动态响应与稳定性验证 | 待补齐 | 产品模组 | 待验证 | 记录阶跃、扫频、跟踪误差及代表性负载变化下的响应边界。 | — |

### 保护与异常复验

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-qual-overload | 过载、过温与恢复验证 | 待补齐 | 产品模组 | 待验证 | 记录保护触发、输出限制、故障反馈以及恢复过程的重复性。 | — |
| product-qual-off-cycle | 反复上下电与带载掉电 | 待补齐 | 产品模组 | 待验证 | 关联已有掉电测试说明，核对偏置、参数保存与输出复位的完整记录。 | — |
| product-qual-failure-replay | 已知故障场景复现 | 待补齐 | 产品模组 | 待验证 | 将历史故障与版本变更关联到可重复试验，记录修复后验证和残余边界。 | — |

### 环境、机械与寿命

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-qual-endurance | 负载循环与寿命验证 | 待补齐 | 产品模组 | 待验证 | 用代表性工况验证轴承、减速器、绕组及装配件，记录寿命后回差和性能变化。 | — |
| product-qual-environment | 环境与存储验证 | 待补齐 | 产品模组 | 待验证 | 按目标使用环境核对高低温、湿度与存储后的运行及绝缘状态。 | — |
| product-qual-shock | 振动与冲击验证 | 待补齐 | 产品模组 | 待验证 | 验证运输与运行振动冲击后的紧固件、连接器及性能保持。 | — |
| product-qual-sealing | 外壳防尘防水验证 | 待补齐 | 产品模组 | 待验证 | 按确定的防护目标验收密封、接插件与维护后的状态。 | — |
| product-qual-nvh | 噪声与振动表征 | 待补齐 | 产品模组 | 待验证 | 在代表性安装、转速与负载下记录噪声和振动，追踪异常频带。 | — |

### 验收矩阵与样品一致性

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-qual-unit-variation | 多批次产品一致性 | 待补齐 | 产品模组 | 待验证 | 验证不同绕组、板卡、传动件批次下关键指标的一致性与离散度。 | — |
| test-bench-matrix | 样机与板卡验收矩阵 | 待补齐 | 产品模组 | 待验证 | 将已有验收总表和测试说明对应到产品型号、固件版本、样本、工况及通过记录。 | — |

<a name="feature-module-product-production-bom"></a>

## 量产与质量

### 受控物料与来料检验

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-production-bom | 受控 BOM 与替代料 | 待补齐 | 产品模组 | 待验证 | 确定料号、供应商、替代料、图纸和产品配置之间的版本映射。 | — |
| product-production-incoming | 关键来料检验 | 待补齐 | 产品模组 | 待验证 | 建立绕组、减速器、轴承、磁体、板卡和连接器的抽检与不合格判据。 | — |

### 装配、工装与工位标定

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-production-process | 装配工艺与关键参数 | 待补齐 | 产品模组 | 待验证 | 固化压装、润滑、紧固、焊接、粘接和目检等关键工序及记录。 | — |
| product-production-fixture | 工装与夹具校验 | 待补齐 | 产品模组 | 待验证 | 验证工装定位、接线防呆、测量设备校准和跨工位测量一致性。 | — |
| product-production-flashing | 产线烧录与版本校验 | 待补齐 | 产品模组 | 待验证 | 记录每台模组程序、配置和校准数据版本，验证烧录失败处理与锁定。 | — |
| product-production-calibration | 产线标定与结果回读 | 待补齐 | 产品模组 | 待验证 | 确认工位一键标定、失败重试边界、关键校准值及原始结果留存。 | — |

### 出厂检查与追溯

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-production-electrical-eol | 出厂电气检查 | 待补齐 | 产品模组 | 待验证 | 按型号检查接线、关键供电、传感器及基本电气状态。 | — |
| product-production-motion-eol | 出厂功能检查 | 待补齐 | 产品模组 | 待验证 | 逐台验证使能、方向、零位、通信和规定工况下的输出。 | — |
| product-production-leak-eol | 密封与装配出厂检查 | 待补齐 | 产品模组 | 待验证 | 对需要密封的配置定义出厂检验方法和异常判退。 | — |
| product-production-identity | 产品标识和序列号管理 | 待补齐 | 产品模组 | 待验证 | 建立唯一编码、铭牌与整机装配记录，追溯到关键件批次。 | — |
| test-production | 出厂检验记录追溯 | 待补齐 | 产品模组 | 待验证 | 将逐台自检、软硬件版本、参数和产线校准记录关联到模组序列号。 | — |

### 试产、质量与变更

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-production-yield | 良率和质量异常闭环 | 待补齐 | 产品模组 | 待验证 | 记录关键工位良率、返工、停线和试产问题，能定位到批次及工艺更改。 | — |
| product-production-change | 变更控制和放行 | 待补齐 | 产品模组 | 待验证 | 建立硬件、固件、工艺及供应商变更的联审与再验证规则。 | — |
| product-production-pilot | 试产及工程样机转量产 | 待补齐 | 产品模组 | 待验证 | 用试产数据验证工位节拍、测试覆盖、物料替代及一致性后签核。 | — |

<a name="feature-module-product-service-datasheet"></a>

## 交付与售后

### 交付资料与包装

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-service-datasheet | 产品规格书与选型资料 | 待补齐 | 产品模组 | 待验证 | 发布匹配销售型号的规格、降额、允许载荷、环境和接口图。 | — |
| product-service-installation | 使用与安装手册 | 待补齐 | 产品模组 | 待验证 | 按产品提供供电接线、安装、首次上电、操作限制及调试步骤。 | — |
| product-service-packaging | 包装、运输与存储 | 待补齐 | 产品模组 | 待验证 | 定义防护包装、标识、附件清单及运输存储要求，关联运输验证。 | — |
| product-service-acceptance | 客户交付验收资料 | 待补齐 | 产品模组 | 待验证 | 按型号汇总产品出厂、型式验证及系统联调材料，明确适用范围。 | — |

### 软件版本与升级

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-service-software-package | 固件与上位机交付版本 | 待补齐 | 产品模组 | 待验证 | 建立可回溯的镜像、上位机、发布说明、配置模板和兼容组合。 | — |
| product-service-upgrade-policy | 升级与恢复交付流程 | 待补齐 | 产品模组 | 待验证 | 明确可用升级方式、参数备份、失败恢复、版本兼容及售后操作边界。 | — |
| test-compat | 固件与上位机兼容矩阵 | 待补齐 | 产品模组 | 待验证 | 登记可联调的协议与版本组合，覆盖新增字段和历史固件。 | — |

### 现场诊断与返修

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-service-diagnostics | 故障排查与日志交接 | 待补齐 | 产品模组 | 待验证 | 将故障码、版本、参数快照及波形关联到售后资料，形成可复现的报障模板。 | — |
| product-service-rma | 返修和失效分析 | 待补齐 | 产品模组 | 待验证 | 建立返修登记、复测、批次追溯、失效模式和整改记录。 | — |

### 备件与周期维护

| ID | 功能 | 状态 | 范围 | 验证 | 说明／后续验收点 | 依据 |
| --- | --- | --- | --- | --- | --- | --- |
| product-service-field | 现场更换与备件 | 待补齐 | 产品模组 | 待验证 | 明确可换零件及替换后应复核的零位、标定、配置和保修边界。 | — |
| product-service-maintenance | 周期检查和维护寿命 | 待补齐 | 产品模组 | 待验证 | 给定适用工作条件下的检查、润滑、维护或更换准则和判废条件。 | — |

## 维护方法

日常编辑本目录的 [features.csv](features.csv)。一行对应一项可独立验收的功能。沿用已有 ID，将状态和验证证据随功能改动提交。

| 字段 | 写法 |
| --- | --- |
| `id` | 稳定的英文小写 ID，可用连字符分隔 |
| `group` / `subgroup` / `name` | 一级模块、二级子类、三级功能项名称 |
| `status` | `implemented`、`partial`、`gap`、`reserved` 或 `candidate` |
| `scope` | `产品模组`、`固件`、`固件可选编译`、`Windows`、`系统级` 或 `待定板卡` |
| `verification` | `source`、`offline`、`pending`、`bench` 或 `acceptance` |
| `summary` | 当前边界或候选的验收点 |
| `sources` | 仓库相对路径，多项使用竖线分隔。候选和待补齐可留空 |

修改清单后，运行以下命令更新首页、图表、明细和本地交互看板。直接双击 `dashboard.html` 即可使用。

```powershell
python "UserRead/feature-dashboard/generate.py"
```

GitHub Actions 会验证变更，并在配置的分支自动提交生成文件。如果默认分支规则禁止机器人推送，可本地生成后把生成结果与清单放在同一个 PR。

### GitHub Pages

交互页使用 GitHub Actions 发布。在仓库 Pages 设置选择 GitHub Actions，确认站点可见性后，设置仓库变量 `FEATURE_STATUS_PAGES_URL` 为站点根地址，再运行默认分支的「功能看板」工作流。首页会加入入口。若需要停止自动部署，清除该变量并重新运行工作流。

Pages 的访问范围根据仓库设置及组织方案确定。 [GitHub Pages 工作流](https://docs.github.com/en/pages/getting-started-with-github-pages/using-custom-workflows-with-github-pages) · [私有发布说明](https://docs.github.com/en/enterprise-cloud@latest/pages/getting-started-with-github-pages/about-privately-published-github-pages-sites)
