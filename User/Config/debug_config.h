#ifndef JM_DEBUG_CONFIG_H
#define JM_DEBUG_CONFIG_H

/* 性能打点配置，底层 DWT 计数器仍供 PWM/ADC 时序校验和延时使用。 */
#define JM_DWT_PROBE_OFF   0
#define JM_DWT_PROBE_TOTAL 1
#define JM_DWT_PROBE_FULL  2

/* 测试工程可指定默认档，显式 JM_DWT_PROBE_MODE 用于覆盖。 */
#ifndef JM_DWT_PROBE_MODE
#ifdef JM_DWT_PROBE_DEFAULT
#define JM_DWT_PROBE_MODE JM_DWT_PROBE_DEFAULT
#else
#define JM_DWT_PROBE_MODE JM_DWT_PROBE_FULL
#endif
#endif

#if JM_DWT_PROBE_MODE < JM_DWT_PROBE_OFF || JM_DWT_PROBE_MODE > JM_DWT_PROBE_FULL
#error "Invalid JM_DWT_PROBE_MODE"
#endif

/* OFF 优先于目标原有的遥测选项，正式版只切换一个宏。 */
#if JM_DWT_PROBE_MODE == JM_DWT_PROBE_OFF
#undef JM_DEBUG_DWT_TIMING
#define JM_DEBUG_DWT_TIMING 0
#undef JM_DEBUG_DWT_ISR_TRACE
#define JM_DEBUG_DWT_ISR_TRACE 0
#else

/* 置 1 时调试通道上报 DWT 时间。 */
#ifndef JM_DEBUG_DWT_TIMING
#if JM_DWT_PROBE_MODE == JM_DWT_PROBE_TOTAL || defined(JM_BOARD_V2)
#define JM_DEBUG_DWT_TIMING 1
#else
#define JM_DEBUG_DWT_TIMING 0
#endif
#endif

#ifndef JM_DEBUG_DWT_ISR_TRACE
#define JM_DEBUG_DWT_ISR_TRACE 0
#endif
#endif

#if JM_DEBUG_DWT_ISR_TRACE && !JM_DEBUG_DWT_TIMING
#error "JM_DEBUG_DWT_ISR_TRACE requires JM_DEBUG_DWT_TIMING"
#endif

#endif /* JM_DEBUG_CONFIG_H */
