# JointMotor

基于 STM32G474 的关节电机控制器固件仓库，包含主控板固件、协议文档与参数生成工具。项目采用分层架构，支持真实硬件与虚拟电机在环仿真两种模式切换。

## 仓库概览

当前仓库不仅包含 MCU 固件，还同时维护了通信协议、参数表生成流程、电机标定体系与故障管理体系：

- **主控板工程**位于 `Board/V1` 和 `Board/V2`，目标芯片为 `STM32G474CETx`
- **用户代码主体**：`User/`，承载控制、算法、设备抽象、协议实现、标定与故障体系
- **协议文档与表格**：`User/Protocol/docs`
- **参数生成工具**：`User/Tools/motor_param_gen`、`User/Tools/motor_info_gen`、`User/Tools/fault_param_gen`

<!-- feature-status:start -->

## 关节电机模组产品看板

产品清单共 **291** 项。其中 **98** 项待补齐、**110** 项已实现、**2** 项部分实现、**55** 项预留、**26** 项候选。已实现按各条目的适用范围和证据登记。

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="UserRead/feature-dashboard/coverage-dark.svg">
  <img alt="关节电机模块覆盖图" src="UserRead/feature-dashboard/coverage.svg">
</picture>

[查看模块与三级功能清单](UserRead/feature-dashboard/README.md#模块汇总) · [维护清单](UserRead/feature-dashboard/features.csv)

<!-- feature-status:end -->

## 硬件平台

| 项目 | 规格 |
| --- | --- |
| MCU | STM32G474CETx（Cortex-M4F，带 FPU / DSP），主频 170 MHz |
| Flash / RAM | 512 KB / 128 KB |
| 编码器 | MT6701（14 bit）/ MT6835（21 bit）磁编码器 |
| 功率级 | 三相半桥，互补 PWM + ADC 注入同步采样 |
| 通信 | FDCAN、USART |

## 软件环境

- **IDE / 工具链**：Keil MDK-ARM
  - 主工程：`Board/V1/MDK-ARM/JointMotorApp.uvprojx`
- **Keil Pack**：`Keil.STM32G4xx_DFP.2.2.0`
- **编译器**：Arm Compiler 5（工程当前配置）
- **配置工具**：STM32CubeMX（`Board/V1/JointMotorApp.ioc`）
- **RTOS**：FreeRTOS（CMSIS-OS V1）
- **代码格式**：项目根目录 `.clang-format`

## 核心特性

- **FOC 电流环**：Clarke / Park / 反 Park / SVPWM，面向 M4F 单精度优化
- **级联控制结构**：位置环、速度环、电流环分层组织，统一中断入口分频执行
- **模式化控制**：运动模式一模式一文件（IDLE/HOLD/OPEN_LOOP/DUTY/CURRENT/TORQUE/MIT/VELOCITY/POSITION/PV/PT/TEST_SWEEP 等），由 `motor_control.c` 模式分发表查表派发
- **电机标定体系**：7 级 27 子模式独立模块，含 `calib_mgr` 调度器、`calib_hw` 硬件会话层、`calib_config.h` 集中可调参数；标定结果经 `calib_validate_*` 校验后写入 `motor_param`
- **分级故障管理**由 CSV 生成故障码及动作定义，支持三级使能掩码和快慢检测错峰调度
- **虚拟电机在环仿真**：dq 物理模型复用真实 FOC 算法，无需硬件即可闭环验证
- **多圈位置解算**：运动参数与绝对多圈计数解耦
- **协议双通道**：统一命令空间，同时覆盖串口与 CAN（`joint_proto`）
- **多板级支持**：`board_select.h` 编译期板级选择，板级设备映射表隔离
- **电机型号档案**：`motor_profile.h` 作为唯一真相源，切换型号仅改一处宏
- **参数表代码生成**：CSV 自动生成 `motor_param.c/h`、`motor_info.c/h`、`fault_def.c/h` 访问层
- **MotorInfo 持久化**默认使用片外 EEPROM 接口存储，1024B 配置支持 CRC 校验及写后读回

## 系统架构与状态机

### 软件框图

整体软件分层架构自顶向下为：用户入口层 -> 系统服务层 -> 控制业务层（含标定模块）-> 算法层 -> 设备抽象层 -> 驱动层，底层由 FreeRTOS 任务调度支撑。

![软件框图](User/Data/picture/软件框图.png)

### 主状态机

系统顶层状态机定义见 `User/DataHub/state_define.h` 中的 `top_fsm_e`。系统从 `INIT` 进入 `IDLE`，经使能进入 `READY` 与 `RUN`；另包含 `CALIB`、`CONFIG`、`BOOTLOADER` 等工作态，以及最高优先级的 `SAFETY` 与 `FAULT`。

![主状态机](User/Data/picture/主状态机.png)

### 运行模式状态机

运行态子模式定义见 `run_state_e` / `ctrl_mode_e`，覆盖开环、电流、力矩、速度、位置、MIT、PV / PT、扫频等模式，由协议命令驱动切换。

![运行模式状态机](User/Data/picture/运行模式状态机.png)

### 过渡模式

模式切换过渡逻辑位于 `User/MotorControl/ControlProcess/ctrl_transition.c/h`。切换前先做合法性检查，合法则进入过渡态执行状态保存、初始化与平滑过渡，完成后切入目标模式；非法切换则维持原状态。

![过渡模式](User/Data/picture/过渡模式.png)

## 目录结构

```text
JointMotor/
├── Board/
│   ├── V1/                         # 主控板工程：CubeMX、HAL、FreeRTOS、Keil 工程
│   │   ├── Core/                   # CubeMX 生成：main / 外设初始化 / IT
│   │   ├── Drivers/                # CMSIS / STM32G4xx HAL
│   │   ├── Middlewares/            # FreeRTOS / ARM DSP
│   │   ├── Config/                 # 板级设备映射：dev_config_board.h/.inc + motor_config_board.h
│   │   ├── MDK-ARM/                # JointMotorApp.uvprojx
│   │   └── JointMotorApp.ioc
│   └── README.md                   # 板级目录管理规则
├── User/                           # 用户代码主体
│   ├── AppEntry/                   # 入口层：初始化、调度、中断转发
│   ├── AppServices/                # 系统服务：状态机、线程管理、故障管理、上位机通信接入
│   │   ├── StateMachine/
│   │   ├── FaultManager/           # 分级故障管理（fault_def 码表 + fault_mgr + fault_detect）
│   │   ├── ThreadManager/
│   │   └── ParamService/           # jm_host_commun / serialstudio_commun
│   ├── Common/                     # 通用工具：PID、CRC16、CRC32C、断言、VOFA
│   ├── Config/                     # 编译期配置：system/control/protocol/debug_config
│   │                               # + motor_profile（电机型号档案）+ board_select（板级选择器）
│   ├── Data/                       # 图片、PDF、计划文档
│   ├── DataHub/                    # 全局数据中心：motor_param / motor_info / runtime / state_define / version
│   ├── Devices/                    # 设备抽象：电机、编码器、半桥、采样、电源监控、通信设备
│   ├── Driver/                     # HAL 之上的驱动封装
│   ├── MotorAlgorithms/            # 纯算法：FOC、运动解算、多圈计数、齿槽补偿
│   ├── MotorCalibration/           # 电机标定：calib_mgr + 7 级模块 + calib_hw + calib_config
│   ├── MotorControl/               # 控制业务
│   │   ├── CascadeControl/         # 三环级联 + 虚拟电机
│   │   ├── ControlProcess/         # 控制流程 + 过渡引擎 + 模式分发表
│   │   └── Modes/                  # 运动模式一模式一文件
│   ├── Protocol/                   # joint_proto / packer_parser
│   └── Tools/
│       ├── motor_param_gen/        # motor_param.c/h 代码生成器
│       ├── motor_info_gen/         # motor_info.c/h 代码生成器
│       ├── fault_param_gen/        # fault_def.c/h 代码生成器
│       └── scripts/                # gen_can_dbc（DBC 生成）/ incr_build（版本自增）/ verify_dbc
├── README.md
├── buildclean.bat                  # 清理 Keil 编译中间产物
├── .clang-format
├── .gitignore
└── .gitmodules
```

## 克隆仓库

本仓库包含子模块，首次拉取请使用递归方式：

```bash
git clone --recursive <repo-url>
```

如果已经完成普通克隆，请执行：

```bash
git submodule update --init --recursive
```

子模块为 `Board/` 下的参考板工程。

## 板级切换

通过 `User/Config/board_select.h` 实现编译期板级选择：

| Keil 目标宏 | 板级工程 | 引入配置 |
| --- | --- | --- |
| `JM_BOARD_V1` | `Board/V1` | `dev_config_board.h` + `motor_config_board.h` |

其余参考板级宏见 `board_select.h` 头部说明。切换方式：

1. 在 Keil 工程的「目标选项 -> C/C++ -> Define」中设置板级宏（如 `JM_BOARD_V1`）
2. `board_select.h` 自动引入对应板级的 `dev_config_board.h`（板级设备使能宏 `USE_DEV_XXX`）与 `dev_config_board.inc`（硬件资源映射表）
3. 重新编译工程

板级参数（PWM 频率 / 编码器线数 / 死区时间 / 引脚映射）与电机电气身份参数（`motor_profile.h`）分离，互不影响。新增板级流程见 [Board/README.md](Board/README.md)。

## 电机型号档案

`User/Config/motor_profile.h` 是电机电气身份参数的**唯一真相源**，集中存放各型号的 R / Ld / Lq / flux / 极对数 / KT / KE / 额定电流等。三个消费方通过 `#include` 引用：

- `User/DataHub/motor_param.c`（控制环运行时默认值）
- `User/DataHub/motor_info.c`（协议持久化参数默认值）
- `User/MotorCalibration/calib_config.h`（标定结果合理性范围）

切换电机型号：修改 `MOTOR_PROFILE` 宏为对应型号编号即可，新增型号追加 `#elif` 分支填写参数。板级出厂电机选型通过板级目录下的 `motor_config_board.h` 声明。

## 真实电机 / 虚拟电机切换

设备接入层采用编译期二选一，对上层保持统一的 `dev_motor_*` 接口：

| 宏 `MOTOR_LOOP_ENABLE_DEV_DRIVER` | 编译实现 | 用途 |
| --- | --- | --- |
| `1` | `User/Devices/dev_motor.c` | 真实硬件运行 |
| `0` | `User/MotorControl/CascadeControl/dev_motor_virtual.c` | 虚拟电机在环仿真 |

切换方式：

1. 打开 `User/MotorControl/CascadeControl/motor_loop_config.h`
2. 修改 `MOTOR_LOOP_ENABLE_DEV_DRIVER`
3. 重新编译工程

默认配置为：

```c
#define MOTOR_LOOP_ENABLE_DEV_DRIVER 1u
```

虚拟电机实现复用真实 `foc_core.c` 的 FOC 数学逻辑，从而保证仿真与实机尽量运行同一套控制算法。

## 原始 CSV 数据源管理

仓库以四张原始 CSV 作为固件与上位机共享数据的**唯一人工编辑入口**，所有 C 代码码表与 CAN DBC 均由脚本生成。**直接修改生成产物（`*.c` / `*.h` / `*.dbc`）会在下次生成时被覆盖，禁止手改。**

| 原始 CSV | 位置 | 生成器 | 生成产物 |
| --- | --- | --- | --- |
| `joint_motor_command_list.csv` | `User/Protocol/docs/` | `User/Tools/scripts/gen_can_dbc.py` | `User/Protocol/docs/joint_motor_can.dbc` |
| `motor_info.csv` | `User/Tools/motor_info_gen/` | `motor_info_generate.py` | `User/DataHub/motor_info.c` / `motor_info.h` |
| `fault_param.csv` | `User/Tools/fault_param_gen/` | `fault_param_generate.py` | `User/AppServices/FaultManager/fault_def.c` / `fault_def.h` |
| `motor_param.csv` | `User/Tools/motor_param_gen/` | `motor_param_generate_v9.py` | `User/DataHub/motor_param.c` / `motor_param.h` |

### joint_motor_command_list.csv（协议命令总表）

协议命令总表覆盖串口与 CAN 双通道。命令码分配、载荷格式、应答格式、CAN 数据区排布均以本表为准。当前条目数见[源码统计](UserRead/feature-dashboard/README.md#源码统计)。

- **多端同步**：修改本表后需同步三处，缺一不可
  1. 固件命令枚举 `User/Protocol/joint_proto/jm_cmd_def.h`（手工对照更新）
  2. DBC 生成器 `User/Tools/scripts/gen_can_dbc.py` 的 `CMDS` 表（更新后运行脚本重新生成 `joint_motor_can.dbc`）
  3. 上位机副本 `User/Tools/pyqt_gui/resources/joint_motor_command_list.csv`（UI 由 CSV 数据驱动渲染）
- **码位管理**：已废弃命令不复用码位，保留枚举并由固件返回 NOT_SUPPORTED（先例：0xB5~0xB7 旧日志命令、0xAD/0xAE 调试屏蔽命令）
- **版本规则**：协议不兼容变更做次版本升级；新增功能做下位版本变更，按功能记录
- **CAN 帧约束**：单帧数据区 8 字节内；超长载荷在表中标记需分包（multi），生成器据此定义 DLC 与多帧策略

### motor_info.csv（持久化配置参数）

电机配置参数表生成带 get/set 接口与越界校验的 `motor_info.c/h`。1024B 整块布局含 ParamHeader 和 6 个配置子块，经 0xE6/0xE7/0xEA 协议命令读写与固化，V1 / V2 默认使用片外 EEPROM 接口存储。

- **生成命令**：

  ```bash
  cd User/Tools/motor_info_gen
  python motor_info_generate.py
  ```

- **值域约束**：`DefaultValue` 必须落在 `[Min, Max]` 内，否则 0xEA 固化时校验恒失败导致 EEPROM 无法更新（生成后需审计一遍）
- **布局约束**：各块偏移/块大小由生成器断言合计 1024B；尾部预留由最后一个固定块结束地址自动派生；含 u64 成员的子块需 `__ALIGNED_8`
- **版本约束**：`config_version` 升级会使 EEPROM 中旧版本数据判定失效并**全量重建**，编码器零位、PID 等关键配置丢失，必须重新下发并固化
- **ID 稳定性**：参数 ID 与上位机显示绑定，新参数追加到所属块尾部，禁止在中间插入改变既有 ID
- 双端同步：修改后同步 `User/Tools/pyqt_gui/resources/motor_info.csv`

### fault_param.csv（故障码表）

分级故障管理的**单一真相源**（12 列：故障码/来源/级别/名称/触发条件/处理方式/异常命名/处理动作/实现期/降功率档/信号源/参数Key），生成 `fault_def.c/h`（故障码枚举、元数据表、`fault_idx_e` 索引枚举）。

- **生成命令**：

  ```bash
  cd User/Tools/fault_param_gen
  python fault_param_generate.py            # 生成并自动 clang-format
  python fault_param_generate.py --validate-only   # 仅校验
  ```

- **码值规则**：故障码 `0xSLNN`（S=来源，L=级别，NN=序号），表按码值升序排列
- **位号绑定**：各级故障位图 bit 位号由行序决定，**中间插入行会使后续故障位号整体移位**，上位机故障位图解析需同步；每级位图 ≤64 位
- **接入规范**：新增故障除维护 CSV 外，还需按 [故障保护模块设计及维护说明](User/AppServices/FaultManager/Doc/故障保护模块设计及维护说明.md) 选择接入路径（ISR 快检测 / 5ms 慢检测 / 事件上报）并使用标准代码模板补写检测器
- **实现期语义**：`实现期=0` 表示预留（硬件缺失/未实现，永不触发）
- 双端同步：修改后同步 `User/Tools/pyqt_gui/resources/fault_param.csv`

### motor_param.csv（控制运行时参数）

控制环运行时参数（`motor_param_t`）的真相源，生成带 get/set 接口、只读字段保护、数组字符串接口与边界校验的 `motor_param.c/h`。

- **生成命令**：

  ```bash
  cd User/Tools/motor_param_gen
  python motor_param_generate_v9.py
  ```

- **ID 规则**：参数 ID 从 1 连续递增，`group` 决定运行时结构体子块归属
- **值域约束**：`default_value` 必须落在 `[min_value, max_value]` 内
- **上位机索引**：上位机参数索引表 `User/Tools/pyqt_gui/resources/joint_motor_param_index.csv` 需与本表同步维护
- 双端同步：修改后同步 `User/Tools/pyqt_gui/resources/motor_param.csv`

### 通用规则

1. **单一入口**：所有表数据只改 CSV，生成产物禁止手改
2. **生成即编译**：每次重新生成后必须编译固件验证（Keil IDE 或命令行），确认 0 Error 再提交
3. **双端同步提交**：主仓库 CSV 与上位机 `pyqt_gui/resources/` 副本属于同一次变更，但按惯例**上位机与下位机分开提交**（子模块内单独 commit）
4. **版本联动**：涉及协议格式/存储布局的变更，同步更新协议文档与 `config_version` / 协议版本号，并评估旧数据兼容性

## 电机标定系统

`User/MotorCalibration/` 提供独立的电机参数标定体系，与 `MotorControl/` 解耦，由主状态机的 `CALIB` 态触发。

### 级别划分（7 级 27 子模式）

| 级别 | 模块 | 子模式数 | 内容 |
| --- | --- | --- | --- |
| L1 | `calib_level1_driver.c` | 6 | 驱动硬件底层（ADC 偏置/增益/电流传感器/温度/母线电压/死区） |
| L2 | `calib_level2_motor.c` | 6 | 电机电气身份（相序/极对数/R/Ld/Lq/flux） |
| L3 | `calib_level3_encoder.c` | 5 | 编码器校准（零位/方向/线性度/正余弦/多圈零点） |
| L4 | `calib_level4_torque.c` | 1 | 转矩基础（力矩常数 KT） |
| L5 | `calib_level5_nonlinear.c` | 4 | 非线性补偿（齿槽/摩擦/死区/磁饱和） |
| L6 | `calib_level6_system.c` | 4 | 负载系统级（惯量/阻尼/回程间隙/PID 自整定） |
| L7 | `calib_level7_auto.c` | 1 | 全自动序列（16 步：L2 段按 R→Ld→Lq→flux 顺序） |

### 核心组件

- `calib_mgr.c/h`：标定管理器，注入 `dev_motor`/`motor_param`/`dt`，提供 `start`/`poll`/`abort`/`get_status`；维护 `done_mask`（uint64 位图）记录各级子模式完成状态，支持前置依赖检查
- `calib_hw.c/h`：标定共享硬件访问层，封装 `calib_hw_session_t` 会话（保存/恢复电角度回调 + 强制电角度），提供 `enter`/`exit`/`apply_voltage`/`apply_zero`/`get_encoder_*`；所有 level 模块复用此层
- `calib_config.h`：标定可调参数集中配置，所有电压/时间/采样数从 `motor_profile.h` 派生（测试电流 = 峰值电流×0.14，时间参数由 `MOTOR_TAU_S=Ld/R` 派生），切换电机型号自动适配
- `calib_types.h`：状态枚举 / 失败原因码 / 级别与子模式常量 / `calib_level_ops_t` ops 函数表 / 前置依赖表 `s_calib_dep_table`
- `calib_validate.h`：标定结果合理性校验工具，结果写入 `motor_param` 前调用

每个 level 模块导出一个 `const calib_level_ops_t` 实例，`calib_mgr` 按 level 索引查表调用 `start`/`poll`/`abort`；模块内文件静态全局变量收敛到单个 `s_lN` 结构体（如 `s_l2`、`s_l3`）。

## 编译与烧录

### 固件构建

1. 使用 Keil MDK-ARM 打开主工程：`Board/V1/MDK-ARM/JointMotorApp.uvprojx`
2. 确认目标选项中已定义正确的板级宏（`JM_BOARD_V1`）
3. 执行编译（工程内置 Before Build 钩子调用 `User/Tools/scripts/incr_build.py` 自动递增构建版本号）
4. 通过 ST-Link 或 J-Link 下载到目标板

### CubeMX 重新生成

当外设配置需要调整时：

1. 打开 `Board/V1/JointMotorApp.ioc`
2. 在 STM32CubeMX 中修改外设
3. 重新生成代码
4. 回到 Keil 重新编译

`Board/<板名>/Core`、`Drivers`、`Middlewares` 为 CubeMX / HAL 生成内容，用户业务代码主要位于 `User/`。

### 清理中间文件

在仓库根目录运行：

```bat
buildclean.bat
```

该脚本会清理 `Board/V1/MDK-ARM` 下的 `Objects`、`Listings`、`DebugConfig`、输出目录及若干临时文件。

## 通信协议

协议实现与文档位于 `User/Protocol/`：

- `docs/joint_motor_protocol_spec.md`：协议规范说明
- `docs/joint_motor_command_list.csv`：命令总表（协议命令单一真相源，管理要求见上文「原始 CSV 数据源管理」）
- `docs/joint_motor_can.dbc`：CAN DBC（由 `gen_can_dbc.py` 生成，禁止手改）
- `joint_proto/`：自研协议核心实现与串口 / CAN 封装（传输无关，业务经 `jm_proto_ops_t` 回调注入）
- `packer_parser/`：串口打包与解析器

协议命令空间统一覆盖串口与 CAN，便于固件、上位机与调试工具共享同一套命令定义。串口帧采用 STX + LEN + 头校验 + CMD/DATA + CRC16 格式，多字节数值小端编码，浮点为 IEEE-754 `f32`。

