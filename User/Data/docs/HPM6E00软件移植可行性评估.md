# HPM6E00 平台软件移植可行性评估报告

| 项目 | 内容 |
|---|---|
| 评估对象 | 关节电机控制器固件由 STM32G474（Cortex-M4F）移植至先楫 HPM6E8YIVM1（双核 RISC-V，4MB 片内 Flash，BGA289） |
| 评估范围 | 固件软件架构、驱动适配、双核分工与核间通信、工具链、实时性、存储与协议兼容性；不含硬件电路设计与工艺实施 |
| 代码基线 | 当前工程工作区版本（2026-09-21），V1 / SFOC_V2 双板配置 |
| 资料依据 | HPM6E00 数据手册 Rev0.10、HPM6E00 勘误表 Rev0.3、先楫官方产品选型资料与 HPM SDK 公开文档 |

---

## 1 评估目的与结论

### 1.1 评估目的

评估现有固件在 HPM6E00 平台上的软件可移植性，明确需要改动的代码范围、工作量、性能收益与软件风险，为是否启动平台切换提供决策依据。

### 1.2 评估结论

移植在软件层面**可行**，主要依据如下：

1. 现有固件已形成"应用层 / 设备对象层 / 驱动层 / 板级层"的分层结构。电机算法、故障管理、状态机、通信协议、参数体系、标定流程等核心业务代码不直接依赖具体 MCU，代码量占 User 层 90% 以上，可原样复用。
2. 与 MCU 强耦合的代码集中在两个可控范围：User/Driver 驱动层（14 个 C 文件共约 3,200 行，其中约 2,500 行需重写底层实现）以及分散的 ARM 专用内联函数（代码中约 45 处实际调用，分布在 7 个 C 文件）。
3. 无操作系统迁移障碍：工程已通过 drv_rtos 抽象层隔离 FreeRTOS，FreeRTOS 官方支持 RISC-V 内核。
4. 通信协议为纯软件字节流，与内核架构无关，上位机与 CAN 协议无需改动。

移植成本主要在驱动层重写和控制链路时序的重新验证，而非业务逻辑改写。按 1 名熟悉现有架构的软件工程师全职投入估算，**单核模式跑通（仅使用 CPU0）的移植与联调周期约 8~10 周**（估算口径见第 9 章）；双核业务拆分作为二期独立工作，约 2~3 周。

目标型号确定为 **HPM6E8YIVM1（双核 600MHz + 4MB 片内 Flash）**。片内 Flash 消除了外挂存储器 XIP 取指抖动对电流环的威胁；双核能力采取分阶段策略：一期移植只使用 CPU0，保持现有单控制流模型不变，待平台基线稳定后二期再启用 CPU1 承担通信与标定任务（双核分析见第 6 章）。这样可避免"平台切换"与"架构拆分"两类变量同时引入。

---

## 2 目标平台软件相关特性

HPM6E00 系列各型号差异及与本项目相关的资源如下：

| 特性 | **HPM6E8Y（选定）** | HPM6E80/E84/E70 | HPM6E60/E50 | HPM6E6Y |
|---|---|---|---|---|
| 内核 | **双核 RISC-V 600MHz** | 双核 600MHz | 单核 600MHz（E50 外设精简） | 单核 600MHz |
| 片内 Flash | **4MB** | 无 | 无 | 4MB |
| 片上 SRAM | **2MB** | 2MB | 2MB / 1MB | 2MB |
| ADC | **4 路 16bit/2MSPS** | 同左 | E60 为 4 路，E50 为 3 路 | 4 路 |
| CAN-FD | **8 路** | 8 路 | 8 路 / 4 路 | 8 路 |
| 运动控制 | **4 组 PWM、4 组编码器接口、2 套硬件环路（VSC/CLC）** | 同左 | 同左（E50 缩减为 2 轴配置） | 同左 |
| 封装 | BGA289（14×14mm，IVM1 尾缀）/ BGA196 | 同左 | 同左 | 同左 |

与软件设计直接相关的平台特性：

- 内核为 RV32-IMAFDCBP，具备单精度与双精度硬件浮点、DSP/SIMD 扩展与原子指令扩展（A 扩展，支持原生多核同步原语）；现有固件以单精度 float 运算为主，浮点能力可直接承接。
- 双核为主从架构：上电 BootROM 只启动 CPU0，CPU0 完成时钟初始化、装载 CPU1 固件并释放其复位；两个核为独立工程、独立链接脚本与独立 FreeRTOS 实例，不支持 SMP 单镜像方式。
- 每核私有资源为 256KB ILM、256KB DLM、FGPIO、PLIC 中断控制器与机器定时器；其余资源（AXI SRAM、外设、片内 Flash）共享。中断响应代码与高频控制代码可定位至本核 ILM。
- 片内具备双核邮箱 MBX：两个方向各含 TX/RX FIFO，接收可触发中断，用于核间消息与事件通知；SDK 提供 drivers/mbx 例程及基于 RPMsg-Lite 的 eRPC 多核例程。
- 内置 Flash 页大小 256B、扇区 64KB，页编程典型 0.5ms，扇区擦除典型 45ms，擦写寿命 10 万次（数据手册表 13）。
- 无 STM32 的 ADC 规则组 / 注入组概念，PWM 与 ADC 之间的同步通过触发管理模块（TRGM）配置。
- 中断控制器为 PLIC（8 级优先级），不含 NVIC；系统节拍由机器定时器（MCHTMR）提供。
- 软件生态为 HPM SDK（BSD 许可，CMake + RISC-V GCC），官方提供 FreeRTOS 例程与 OpenOCD 调试支持，不支持 Keil MDK 工具链。

---

## 3 现有固件的平台耦合现状

### 3.1 代码规模与分层

User 层（应用共用代码）共 210 个 C/H 文件、约 37,150 行（2026-09-21 统计，已排除文档目录）。分层结构如下：

| 层次 | 目录 | 平台耦合程度 |
|---|---|---|
| 应用入口与线程 | User/AppEntry | 低，仅 ISR 入口函数签名依赖 HAL 类型 |
| 业务服务 | User/AppServices（故障、状态机、参数、LED） | 低，存在少量中断开关内联 |
| 电机算法与控制 | User/MotorAlgorithms、User/MotorControl | 低，仅三角函数库与 1 处临界区内联 |
| 通信协议 | User/Protocol | 无内核依赖，含临界区与软件复位调用 |
| 设备对象层 | User/Devices | 低，只调用 drv 层抽象接口 |
| 驱动层 | User/Driver | **高，直接基于 STM32 HAL 实现** |
| 板级层 | Board/V1、Board/SFOC_V2、Board/ODriveMKS | **最高，由 CubeMX 生成，整层替换** |
| 平台判定 | User/Config/mcu_compat.h | 中，需新增平台分支 |

### 3.2 必须适配的耦合点

以下结果均通过对代码的实际检索得到，括号内为文件与位置。

**（1）驱动层：14 个 C 文件基于 STM32 HAL**

| 驱动文件 | 行数 | 移植处理方式 |
|---|---|---|
| drv_adc.c / .h | 221 / 140 | 重写。规则组、注入组、DMA、校准接口均为 STM32 模型 |
| drv_can.c / .h | 599 / 175 | 重写底层，接口保留；FDCAN 与 HPM MCAN 概念相近 |
| drv_usart.c / .h | 402 / 175 | 重写底层，接口保留 |
| drv_flash_g4.c、drv_flash_f4.c | 375 / 193 | 新增 drv_flash_hpm.c，旧文件不参与新平台编译 |
| drv_spi.c、drv_tim.c | 278 / 249 | 重写底层；tim 中 PWM 相关功能改用 PWMV2 |
| drv_gpio.c、drv_i2c.c | 191 / 109 | 重写底层，接口保留 |
| drv_rtos.c | 205 | 更换 FreeRTOS RISC-V 移植层，接口层不变 |
| drv_delay.c、drv_dwt_timer.c | 43 / 33 | 改用机器定时器与 mcycle 计数器，设备层的 DWT 耗时统计机制同步替换 |
| drv_i2c_soft.c、drv_spi_soft.c | 255 / 85 | 平台无关（GPIO 模拟时序），随 gpio 驱动适配后直接复用 |

**（2）ARM 专用内联函数：约 45 处实际调用，分布在 7 个 C 文件**

（对 __disable_irq/__enable_irq/__DMB/NVIC_SystemReset 等的全工程检索命中 48 行，其中 3 行为注释，下表按实际调用统计）

| 文件 | 数量与内容 |
|---|---|
| MotorControl/CascadeControl/motor_observer.c | 14 处：5 处 __disable_irq、9 处 __DMB（快照发布的临界区与内存序） |
| Protocol/joint_proto/jm_proto_ops.c | 11 处：10 处 __disable_irq（参数原子读写）、1 处 NVIC_SystemReset（0x07 软件复位） |
| Driver/drv_flash_g4.c、drv_flash_f4.c | 8 处，擦写期间关中断（随 Flash 驱动重写自然消失） |
| Driver/drv_can.c | 4 处，__disable_irq/__enable_irq（接收缓冲切换） |
| AppServices/FaultManager/fault_manager.c | 3 处，__disable_irq（故障状态更新） |
| Devices/dev_commun_can.c | 2 处，__DMB（中断与线程间标志同步） |
| MotorAlgorithms/cogging_comp.c | 1 处，__disable_irq（补偿表切换） |

这些调用语义明确（关中断、内存屏障、系统复位），可在统一的平台兼容头中替换为 RISC-V 的 CSR 操作，机械性修改，不涉及逻辑变更。

**（3）HAL 直接调用：16 处，5 个文件**

（检索命中 17 行，其中 1 行为注释）除 drv 层外，业务代码中的 HAL 调用已收敛为两类：

- HAL_GetTick()：15 处，分布在 dev_commun_can.c（3）、jm_proto_ops.c（6）、led_manager.c（4）、jm_host_commun.c（2），用于超时判断与软复位计时；
- HAL_Delay()：1 处，motor_loop.c:165，初始化等待。

统一改为 drv_rtos_get_tick_ms() 与 drv_delay 接口即可。

**（4）CMSIS-DSP 依赖：2 个文件**

- foc_core.c:32 设有 DSP_MATH_ENABLE 开关，置 0 后编译为标准 libm 的 sinf/cosf，已具备回退路径；
- calib_ac_injection.c 直接包含 arm_math.h，使用 arm_cos_f32/arm_sin_f32 各 1 处，需做相同切换。

全工程未使用 CMSIS-DSP 的矩阵、滤波、PID 等函数。

**（5）中断入口绑定**

电流环由 ADC 注入转换完成中断驱动：control_irq.c 的入口函数经 system_config.h:12 的宏 CURRENT_LOOP_IRQ_TASK 绑定为 HAL_ADCEx_InjectedConvCpltCallback，函数参数为 ADC_HandleTypeDef*。移植时需改为不带 HAL 类型的平台无关入口（如 control_isr(void)），由 HPM 侧 ADC 转换完成中断注册调用。

板级中断服务表（stm32g4xx_it.c）共承载 ADC、FDCAN、USART、TIM、DMA 等 8 类 ISR，随板级层整体重建。

**（6）STM32 专用外设：无业务依赖**

CORDIC 协处理器仅有 CubeMX 生成的初始化空壳，业务代码未使用；CCM SRAM、HRTIM 等未被业务代码显式依赖。

**（7）固定 Flash 地址与链接布局**

- motor_info 参数区固定为 0x0804F000（motor_info_storage.h:82）；
- 齿槽补偿表固定为 0x0804E000 / 0x0804F800（cogging_comp.h:24 及板级覆盖）；
- Keil scatter 文件（stm32g474xx_flash.sct）定义代码区与数据区边界。

新平台需重新规划线性地址布局并编写 RISC-V 链接脚本。dev_flash 磨损均衡框架以"起始地址 + 总大小 + 页大小"初始化（dev_flash.h:79），不感知具体硬件，可继续复用。

**（8）构建与调试工具链**

Keil 工程文件（.uvprojx）、UV4 命令行编译流程、ST-LINK 烧录方式均不可沿用，需切换至 CMake 工程与 OpenOCD/J-Link 调试。参数表与故障表的生成脚本（fault_param_generate.py、motor_param_generate_v9.py 等）为纯 Python，与 MCU 无关，可继续使用。

### 3.3 可直接复用的部分

以下代码经核查不含平台依赖，可原样参与新平台编译：

- FOC 核心（Clarke/Park/SVPWM）、级联三环控制、观测器、PID、齿槽与摩擦补偿、多圈计数；
- 全部标定流程（电阻电感辨识、交流注入、编码器零位标定）；
- 故障检测、故障管理与状态机（除 3 处临界区内联）；
- CAN 应用协议、VOFA 调视通道、CRC 校验、参数数据模型与存储格式；
- 设备对象层全部模块（编码器、半桥、电流采样、电源监控、DRV8301/8353 接口芯片驱动、LED）；
- drv 层抽象头文件的接口定义与软件模拟 I2C/SPI；
- FreeRTOS 之上的线程划分（控制、通信、显示、周期、空闲 5 个任务）及全部任务业务代码。

代码均为标准 C99，浮点 ABI 从硬浮点单精度切换为 RISC-V ilp32d 后语义一致；小端字节序、32 位整型宽度、结构体打包方式与现有平台相同，存储与协议的二进制格式不受影响。

---

## 4 适配工作内容

### 4.1 工具链与工程组织

- 搭建 hpm_sdk + RISC-V GCC + CMake 构建环境，统一浮点选项（-march=rv32imafdcp -mabi=ilp32d）与 C99 标准；
- 建立 Board/HPM6E00 板级目录，替代 CubeMX 生成物：启动代码、时钟初始化（24MHz 晶振 + PLL 至 600MHz）、引脚复用（由官方 Pinmux 工具生成）、链接脚本（代码段、ILM/DLM、参数区布局）；
- 迁移编译期配置体系：mcu_compat.h 增加 JM_MCU_HPM 判定分支，drv_config.h 增加 HPM 平台的驱动选择，板级 dev_config_board.h 增加新板配置。

### 4.2 驱动层重写

按 3.2（1）的清单实现 HPM 后端，保持 drv 层头文件接口不变，设备对象层与业务层不改动。其中两项是工作重点：

1. ADC 驱动及采样链路：用 TRGM 配置 PWM 事件触发 ADC 序列转换，重建"PWM 中点同步采样三相电流"的时序，注入结果改为转换完成中断或 DMA 读取；规则组 VBUS/IBUS 的 DMA 连续刷新机制同步重建。采样分辨率由 12 位变为 16 位，电流采样设备中的码值换算常量需重新标定。
2. PWM 驱动：TIM1 互补输出、死区插入、占空比更新、故障刹车输入改用 PWMV2 实现，dev_half_bridge 的三相互补配置与限幅逻辑需逐项对照验证。

### 4.3 中断系统与 RTOS

- 8 类板级 ISR 改用 PLIC 中断注册；FreeRTOSConfig 中与 NVIC 相关的优先级位宽、系统调用中断阈值（现配置为 4 位优先级、阈值 5）按 RISC-V 移植层重新配置；
- 将约 45 处 ARM 内联收敛为统一平台接口（建议命名为 jm_irq_enter_critical/exit、jm_mem_barrier、jm_system_reset），在 STM32 与 HPM 两套实现下编译，消除业务代码中的架构相关语句；
- 电流环 ISR 的 FreeRTOS FromISR 调用约束、优先级高于 RTOS 系统调用阈值等实时性规则需重新审查。

### 4.4 参数存储

- 新增 drv_flash_hpm.c（256B 页编程、64KB 扇区擦除），dev_flash 磨损均衡逻辑与 motor_info 双扇区 A/B 机制复用；
- 重新分配 motor_info 区与齿槽补偿表地址，链接脚本预留对应区段；
- 存储版本升级后旧芯片参数判定无效属于既有机制，移植首批样机需重新下发电机参数与编码器零位（工程上已有同类操作流程）；
- 外挂 EEPROM（AT24C16）为独立 I2C 器件，其中数据可保留。

### 4.5 业务层收口修改

改动量小且边界明确：ISR 入口签名改造、16 处 HAL_GetTick/HAL_Delay 替换、CMSIS-DSP 两处切换。完成后 User 层除 drv 目录外应实现零架构相关代码。

### 4.6 协议、上位机与工具

CAN 应用层协议、命令码、遥测格式与 DBC 定义不变，上位机软件无需改动；烧录与产线工具切换为官方 ISP/UART 或 OpenOCD 方式，如存在在线升级（IAP）流程则需按新启动模型重写。

---

## 5 性能与资源收益

### 5.1 算力

| 指标 | STM32G474 | HPM6E8Y（单核算力口径） |
|---|---|---|
| 主频 | 170MHz | 600MHz |
| 架构 | Cortex-M4F，单精度 FPU | RV32，单/双精度 FPU + DSP/SIMD |
| CoreMark | 约 213 | 约 3,390/核；双核合计约 6,780（厂方数据） |

现有 10kHz 电流环中断在 STM32G474 上实测总耗时约 46µs（错峰调度优化后数据）。按主频比与 IPC 差异粗估，同一套 C 代码在 CPU0（600MHz）上可降至 10~15µs 量级，但该数值未经实测，仅用于判断裕度方向。单核算力裕度即可支撑以下目前受限的方向：提高电流环频率、引入计算量更大的状态观测器与在线参数辨识、放开此前因 ROM 不足裁剪的功能（扫频、自整定、负载模拟等共约 7KB 代码）。CPU1 的第二份算力用于隔离通信、标定与人机交互负载，不与电流环竞争总线和中断资源。

### 5.2 存储资源

| 资源 | STM32G474CB（SFOC_V2 现用型号） | HPM6E8Y |
|---|---|---|
| 片内 Flash | 128KB，固件已用约 121KB，剩余约 8KB | 4MB（双核固件 + 双 OTA 分区仍有充足余量） |
| 片内 SRAM | 128KB | 2MB（双核各 256KB 零等待 ILM/DLM，另含 1MB 共享 AXI SRAM） |

当前 Flash 容量已进入逐模块裁剪的状态，移植后容量约束解除，可恢复完整功能集并增加波形缓存、故障记录等数据存储；高频代码与常量可放入 ILM 获得确定的零等待执行时间。

### 5.3 外设能力对软件的价值

- ADC 由 12 位提升至 16 位，在现有 1mΩ 采样电阻信号链上可改善电流采样信噪比，但增益需重新标定；
- 100ps 分辨率 PWM 与 4 组硬件串行编码器接口（SEI）为后续功能预留：MT6701/MT6835 的角度读取未来可由 SEI 硬件完成，但需先核对其自定义帧格式与 SEI 支持格式的兼容性，移植首版不建议纳入；
- VSC/CLC 硬件坐标变换与闭环控制器不建议在移植阶段启用，现有软件 FOC 已经过实机验证，更换执行机构会同时引入算法与平台两类变量。

---

## 6 双核架构适配分析（HPM6E8Y 专项）

### 6.1 双核运行模型

HPM6E8Y 的两个核采用主从启动、独立工程的组织方式（据先楫官方双核技术文档）：

1. 上电后 BootROM 仅启动 CPU0；CPU0 完成时钟与基础外设初始化，将 CPU1 固件镜像装载至其运行区（ILM 或 SRAM），写入启动地址后释放 CPU1 复位；
2. CPU0 与 CPU1 是两个独立工程，各自拥有链接脚本、启动代码与 FreeRTOS 实例，调试时为两个 GDB 连接（默认端口 3333/3334），须先运行 CPU0 至时钟初始化完成后再挂载 CPU1；
3. 固件组织有两种方式：CPU1 镜像以只读数组编入 CPU0 固件（单 bin，官方例程默认，不支持各自独立 OTA），或双核镜像分 Flash 区存放（双 bin，可独立 OTA）。

### 6.2 核间通信机制

| 机制 | 用途 | 本项目适用性 |
|---|---|---|
| MBX 硬件邮箱 | 命令、事件、短消息；双向 FIFO，接收可产生中断；SDK 有 drivers/mbx 例程 | 核间命令通知、参数下发请求、故障事件上报的首选 |
| 共享 AXI SRAM | 大块数据交换；须在两核链接脚本中分配同地址同大小区域，并经 PMP 设为 non-cacheable | 遥测快照、波形缓存、参数块 |
| eRPC（RPMsg-Lite over MBX） | SDK 已移植，远程函数调用语义（samples/multicore/erpc） | 若不想自定义核间协议可直接采用 |
| UART/CAN 等外设绕行 | 占用通信外设 | 不采用 |

推荐组合：**MBX 传递消息与中断通知 + 共享 SRAM 承载数据体**。同步原语可基于 RV32A 原子指令实现自旋锁，或直接借 MBX 实现类信号量/互斥锁。

### 6.3 建议的分核方案（二期）

| 核 | 承载模块（对应现有代码） | 理由 |
|---|---|---|
| CPU0 | PWM/ADC/编码器设备、10kHz 电流环 ISR、三环控制、观测器、故障快检测 | 高实时链路独占一个核，不被通信与存储操作打断 |
| CPU1 | CAN/UART 协议（joint_proto）、上位机交互、标定流程、VOFA、状态机慢任务、通信/显示/周期线程 | 负载突发性强、阻塞操作多，隔离后不影响控制环 |

现有观测器快照发布机制（motor_observer.c 中单写者 + __DMB 的发布模式）与该方案天然契合，改为"写共享 SRAM 快照 + MBX 通知"即可。

### 6.4 双核化必须处理的软件改动

一期单核移植不需要以下改动；二期启用 CPU1 时必须逐项落实：

1. **跨核临界区改写**：协议层对控制参数的原子保护目前依赖本核 __disable_irq()（jm_proto_ops.c 中约 10 处），跨核后无法阻止另一核访问，须改为 MBX 请求/应答或 RV32A 自旋锁；fault_manager.c、cogging_comp.c 中的同类保护同步处理。
2. **Cache 一致性**：共享 SRAM 在两核均设为 non-cacheable（各自初始化 PMP），或按"写方 clean、读方 invalidate + fence"管理；两核链接脚本中共享区基地址与大小必须一致。
3. **Flash 访问互斥**：motor_info 固化与齿槽表写入须经核间互斥锁串行化，禁止两核并发擦写；擦写期间对取指的影响按第 7 章风险 2 处理。
4. **外设归属与中断归属**：每个外设固定由一个核初始化和操作，禁止双核重复初始化；同一外设中断若两核均使能，中断标志只能由一个核清除。本方案中 CAN 归 CPU1、PWM/ADC 归 CPU0，归属清晰。
5. **工程与发布**：建立第二个 CMake 工程与第二份链接脚本；确定单 bin 或双 bin（影响 OTA 设计）；调试与产线烧录流程按双核双端口改造。

### 6.5 结论

双核的硬件通信机制（MBX + 共享内存）成熟且 SDK 已封装，通信实现本身不复杂，工作量集中在临界区语义改写、Cache 策略与工程组织。鉴于现有固件的实时部分与通信部分在线程结构上已经解耦，二期分核的软件条件具备，估算增加 2~3 周。

---

## 7 软件风险与对策

| 序号 | 风险 | 影响 | 对策 |
|---|---|---|---|
| 1 | ADC 同步触发模型与 STM32 注入组完全不同 | 采样点偏移将导致电流采样失真，是移植中最易引入控制异常的环节 | 以 EVK 先行验证 TRGM 触发时序，对照现有《相电流采样 PWM 触发时序说明》逐拍测量；实机先做采样零位与增益回归，再闭环 |
| 2 | 片内 Flash 扇区擦除典型 45ms，擦除期间的总线行为未在数据手册中明确 | 参数固化或补偿表写入期间可能影响中断响应 | 移植前在用户手册/勘误表及《片内 Flash 使用指南》中确认擦除期间取指是否停顿；写入操作限定在停机态执行，必要时采用双区缓存方案；高频控制代码定位 ILM 进一步隔离 |
| 3 | 中断控制器由 NVIC 变为 PLIC，FreeRTOS 优先级模型与临界区语义变化 | 临界区保护失效会引起参数撕裂或通信异常 | 统一临界区接口后逐项审查；以现有协议参数原子读写、故障状态更新为重点回归用例 |
| 4 | 三角函数由 CMSIS-DSP 查表实现改为 libm 或厂方 DSP 库 | 精度与执行时间差异可能影响标定注入和角度计算 | 切换后对 sin/cos 输出做数值比对；若耗时不可接受再评估厂方 DSP 库 |
| 5 | 工具链由 Keil/AC6 切换为 GCC/CMake，编译器诊断、链接语法、调试方式均不同；双核为双 GDB 端口挂载流程 | 初期构建与问题定位效率下降；scatter 经验不可直接套用 | 先完成最小工程（时钟 + 中断 + FreeRTOS 翻转例程）再迁入业务代码；一期仅用 CPU0，双核调试流程在二期适应；锁定 SDK 与工具链版本 |
| 6 | 平台成熟度：数据手册为 Rev0.10，勘误表已至 Rev0.3 | PWM/ADC/中断/双核相关勘误可能影响控制场景 | 移植启动前逐条筛查勘误表，保留与厂方技术支持的沟通通道；关键外设以实测为准 |
| 7 | 新平台中断延迟、总线仲裁、缓存行为缺乏本项目实测数据 | 实时性指标（ISR 46µs 基线）无法直接承诺 | 移植初期即复用现有 DWT 统计机制（改为 mcycle），在各阶段记录 14 个耗时槽位数据，与 STM32 基线对比 |
| 8 | 浮点 ABI 与 double 隐式提升 | RV32 D 扩展虽支持双精度，但混用会增加栈与耗时 | 编译选项统一 ilp32d，开启 double 提升告警，沿用现有 float 代码规范 |
| 9（二期） | 双核共享内存 Cache 一致性、跨核临界区语义、Flash 并发擦写 | 参数撕裂、读到旧数据、擦写异常等偶发且难定位的问题 | 按第 6.4 节落实：共享区双核对齐且 non-cacheable、跨核锁替代本核关中断、Flash 核间互斥、外设单一归属 |

---

## 8 平台切换后的演进空间（非移植范围）

以下事项不属于本次移植的必做内容，仅记录算力与外设解除约束后的可选方向：电流环提频与控制周期重构；EKF 类观测器与在线辨识；SEI 硬件编码器接口；EtherCAT/CAN-FD 高实时总线（E8Y 内置 EtherCAT 从站控制器与 TSN 交换机，为多关节实时总线预留）；VSC/CLC 硬件环路；二期双核分工（见第 6 章）。上述方向均应在移植完成、软件基线稳定后单独立项评估。

---

## 9 工作量估算

估算前提：1 名熟悉现有固件架构的软件工程师全职投入；目标型号为 HPM6E8YIVM1；已有可用的目标硬件样机或官方 HPM6E00EVK；不含硬件设计、制板与上位机改动。

**一期：单核移植（仅使用 CPU0）**

| 阶段 | 内容 | 估算周期 |
|---|---|---|
| 平台预研 | SDK 与工具链搭建、EVK 上跑通 FreeRTOS、PWM 触发 ADC 采样与时序实测、片内 Flash 擦除行为实测、勘误筛查 | 1~1.5 周 |
| 板级与构建 | Board/HPM6E8Y 建立、时钟与引脚配置、链接脚本、编译配置体系 | 1 周 |
| 驱动层 | ADC/PWM 为重点，其余按接口实现 HPM 后端 | 3~4 周 |
| 系统收口 | PLIC 中断、RTOS 移植层、约 45 处内联收敛、存储布局、业务层替换 | 1~1.5 周 |
| 实机联调 | 采样时序回归、编码器与 FOC 闭环、CAN 通信、参数固化、故障保护全流程 | 2~3 周 |
| 小计 | | **8~10 周** |

**二期：双核拆分（启用 CPU1，见第 6 章）**

| 阶段 | 内容 | 估算周期 |
|---|---|---|
| 双核基建 | CPU1 工程与链接脚本、MBX + 共享 SRAM（non-cacheable/PMP）通道、双工程构建与烧录流程 | 1 周 |
| 业务拆分与收口 | 通信/标定/慢任务迁移至 CPU1、跨核临界区改写（约 10 处本核关中断）、Flash 核间互斥、分核联调 | 1~2 周 |
| 小计 | | **2~3 周** |

该估算为工程经验值，一期不确定项主要在风险 1、2（ADC 时序与 Flash 擦除行为），预研阶段结束后可收敛估算偏差；二期不确定项主要在跨核临界区改写的回归覆盖。

---

## 10 建议的决策节点

1. 启动平台预研（对应一期工作量第 1 阶段），以官方 HPM6E00EVK 实测三项内容：PWM 触发 ADC 的时序可达性、片内 Flash 擦除期间取指行为、FreeRTOS 下电流环中断抖动。三项验证通过后再投入驱动层重写。
2. 一期严格限定单核目标：全部业务运行于 CPU0，不引入核间通信，按第 9 章周期推进；双核拆分在一期实机闭环稳定后立项，按第 6 章方案实施。
3. 移植期间保留 STM32 工程继续维护，两套板级配置并存，现有的 board_select 机制支持这一方式。

---

## 11 代码现状核实结论（2026-09-22）

以下结论经对工程代码逐行核实得到，作为移植设计与第 12 章实施指引的输入：

- 第 3.2 节全部统计（45 处内联 / 16 处 HAL 调用 / CMSIS-DSP 2 处 / 驱动行数）经逐行复核**完全吻合**；
- 临界区模式确认：业务代码统一为 `__get_PRIMASK/__set_PRIMASK` 保存恢复型，drv_can 与 drv_flash_g4 为无条件开关型（`__disable_irq/__enable_irq` 配对），即第 7 章风险 3 统一临界区接口的改造清单；
- 设备层核实结论：dev_* 层仅消费"编号枚举 + 按值传递描述结构体（gpioDrv_t/spiDrv_t/i2cDrv_t）+ 函数指针"，无 HAL 类型泄漏，第 3.3 节"设备对象层整体平移"的判断成立。

> 说明：本项目当前处于方案调研阶段，固件代码未做任何针对 HPM 的修改。曾于 2026-09-22 试验性落地的平台兼容层（jm_arch.h 统一临界区/时基/三角函数接口等）已按决策全部回退，相关改造思路保留于第 12 章作为移植启动后的实施输入。

---

## 12 HPM 后端实现指引（移植阶段输入）

以下 API 名称基于 HPM SDK 1.12.x（2026-07）官方文档核实，实施时以锁定版本 SDK 的头文件为准。

### 12.1 drv 层接口 → HPM SDK API 映射表

drv 层头文件接口签名保持不变（设备层零改动），以下为实现后端时的技术对照：

| drv 模块 | HPM SDK 对应 | 实现要点 |
|---|---|---|
| drv_adc（三相电流，对应 STM32 注入组） | ADC16 抢占模式：`hpm_adc_set_preempt_config`（`adc_pmt_config_t`，12 组×4 通道）；SDK ≥1.12 建议用 adc_v2 组件（`hpm_adc_v2_set_preempt_config`） | 官方电机样例 `samples/motor_ctrl/bldc_foc` 即 preempt+DMA+PWM 触发路径；结果经 DMA 写入内存，ISR 读缓冲；ADC16 2MSPS/16bit，码值换算常量需按 16bit 重标定 |
| drv_adc（VBUS/VTEMP，对应规则组 DMA 连续） | 序列模式：`hpm_adc_set_sequence_config`（`adc_seq_config_t` 循环扫描+DMA）或周期模式 | TRGM 配置同源触发可多 ADC 同步；DMA 缓冲按 SDK 惯例放 noncacheable 段 |
| drv_adc_calibration_start | ADC16 无独立软件校准接口（硬件内建） | 实现为空返回成功；`JM_PERIPH_ADC_CALIB_*` 宏对 HPM 不定义 |
| drv_can | MCAN 驱动：`mcan_init`、ID 过滤、`mcan_transmit_via_txfifo_nonblocking`、RXFIFO 中断回调 | MCAN 概念与 FDCAN 相近；滤波/回调经 drv_can 现有映射层转换；Bus-Off 恢复需对照 MCAN 状态机重写（原依赖 HAL CAN 函数） |
| drv_usart | UART 驱动 + DMA：`uart_send_byte`/`uart_receive_byte`、中断 + `dma_mgr` 组件；空闲检测用 RX idle/超时机制 | idleData_t 环形逻辑可在 drv 层内用 DMA 循环模式重建 |
| drv_gpio | GPIO 驱动：`gpio_write_pin`/`gpio_read_pin`/`gpio_toggle_pin` + IOMUX 引脚复用（官方 Pinmux 工具生成） | gpioDrv_t 的"端口+引脚"枚举需映射到 HPM FGPIO 基址+bit |
| drv_i2c | I2C 驱动 `i2c_master_transfer` 或 components/i2c（含 DMA） | AT24C16 页写时序约束在 drv 层保持 |
| drv_spi | SPI 驱动：`spi_send`/`spi_receive`/`spi_transfer`（components/spi 封装 hpm_spi） | **`drv_spi_transfer_fast`（ISR 热路径 6 字节编码器帧）必须绕过组件直接驱动层实现**，保证与 STM32 侧同级的低开销；CS 用 GPIO 手动控制（与现语义一致） |
| drv_tim_pwm（dev_half_bridge） | PWMV2：`pwmv2_set_shadow_val`（reload/compare 影子寄存器）、`pwmv2_select_cmp_source`、`pwmv2_cmp_update_trig_time`、死区高分辨率配置、fault 刹车输入 | 占空比语义转换：现接口 duty=CCR(0~ARR)，HPM 为 24 位定点占空比（`PWM_DUTY_CYCLE_FP_MAX`），换算收在 drv 层内部；周期更新用影子寄存器+reload 时机保证原子性（对应 ARR 更新） |
| drv_tim（fsm_tim 10kHz 控制拍） | GPTMR 驱动（`gptmr_channel_config`+reload 中断） | 或改由 ADC 抢占完成中断直接驱动控制拍（省一路定时器，时序更稳，二选一在预研阶段定） |
| drv_flash_hpm（新增） | ROM API：`rom_xpi_nor_erase`/`program`/`read`（hpm_romapi），擦写后执行 `fence.i`；或 components/eeprom_emulation | 页 256B/扇区 64KB/擦除典型 45ms 语义进 drv 层；`drv_flash_read/write/clear` 上层签名对齐 drv_flash_g4.h；磨损均衡继续用 dev_flash 框架 |
| drv_rtos | FreeRTOS 官方 HPM port（middleware/freertos，RISC-V，vector/nonvector 模式） | drv_rtos.h 接口不变；中断优先级管理按 PLIC/阈值重新配置（风险 3） |
| drv_delay / drv_dwt_timer | mcycle CSR 读周期数；毫秒时基用 MCHTMR 或 `clock_get_core_clock_ticks_per_us()` | dev_dwt_counter 的 14 槽位耗时统计机制换用 mcycle，槽位语义保留以对齐 STM32 基线数据 |
| —（二期核间） | MBX 驱动 + 共享 AXI SRAM（noncacheable/PMP）+ RPMsg-Lite/eRPC | 见第 6 章 |

### 12.2 采样链路重建（对应风险 1）

1. PWMV2 比较通道产生中点触发事件 → TRGM（`TRGM_TRGOCFG_ADCX_PTRGIx`）路由至 ADC16 抢占触发输入；
2. 三相电流配 3 个抢占槽位同序列触发（替代 STM32 三 ADC 注入组），VBUS 走序列模式 DMA 循环；
3. 触发点时刻对照《相电流采样 PWM 触发时序说明》逐拍实测（EVK + 逻辑分析仪），确认采样窗口位于下桥导通中点；
4. 中断路径：ADC16 抢占完成中断 → `SDK_DECLARE_EXT_ISR_M` 注册 → 调用平台无关电流环入口（按 3.2（5）将 control_irq.c 入口改造为 control_isr(void)）。

### 12.3 Flash 与链接布局方案

HPM6E00 为 XIP 片内 Flash（经 XPI0 映射），链接布局基于 SDK flash_xip 模板（soc/HPM6E00 工具链目录下的 launch 链接脚本）扩展：

| 区段 | 内容 | 来源 |
|---|---|---|
| 启动头 | HPM boot header（primary/secondary） | SDK 生成，不可省略 |
| 代码/RO | 固件镜像（XIP 执行） | flash_xip 模板默认 |
| ILM（每核 256KB，零等待） | 电流环热路径：电流环 ISR、motor_loop_isr、foc_core、观测器、故障快检测 | SDK `ATTR_PLACE_AT_FAST_RAM`（.fast_ram 段），对应现 CCM 定位经验 |
| DLM（每核 256KB） | 高频数据：控制状态、trace 环形缓冲（对应现 .ccm_observer 专用段） | .fast_ram.bss |
| AXI SRAM（1MB 共享） | 大缓冲、通信缓冲；二期核间共享区（双核链接脚本同址同大小 + noncacheable/PMP） | SDK noncacheable 段惯例 |
| 参数区 | motor_info 双扇区 A/B（4KB）+ 齿槽补偿表（2KB 单页直写） | 沿用 dev_flash 三参数框架，仅改地址宏（motor_info_storage.h / cogging_comp.h 板级覆盖），新地址选片内 Flash 尾部扇区对齐 64KB 边界，链接脚本留白保护（同现 sct 留白手法） |
| 二期预留 | CPU1 镜像区、双 OTA 分区（双 bin 方案，见 6.1） | 4MB 容量充足，一期链接脚本即预留分区符号 |

注意：HPM6E8Y 片内 Flash 的页/扇区几何与 XIP 基址宏（HPM_FLASH0_XIP_BASE 等）以锁定版本 SDK 的 hpm_soc.h 为准；参数区绝对地址在板级 dev_config_board.h（HPM 板）中集中定义，不在业务代码出现。

### 12.4 工具链与 SDK 版本锁定

- SDK 版本建议锁定 1.12.x（含 HPM6E00/HPM6E80 支持、MCAN 完善、adc_v2 组件、hpm_math 快速三角函数查表——可作为 CMSIS-DSP 的性能对位替代，对应风险 4 对策）；
- 工具链：RISC-V GCC（rv32imafdcp/ilp32d）+ CMake + OpenOCD；IDE 无 Keil 支持（与第 3.2（8）结论一致）；
- 三角函数切换路径：HPM 侧默认走 libm 的 sinf/cosf（foc_core.c 的 DSP_MATH_ENABLE 置 0、calib_ac_injection.c 同步去 arm_math.h，建议收敛为统一 sin/cos 切换点），实测耗时不可接受时评估 hpm_math 查表函数封装（对应风险 4 对策）。
