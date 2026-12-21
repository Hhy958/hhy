/******************************************************************************
 * 文件名 : FreeRTOSConfig.h
 * 模块   : FreeRTOS V9.0.0 应用裁剪配置（STM32F103VET6 / Keil ARMCC）
 * 硬件   : 野火指南者 STM32F103VET6，72MHz，SysTick 1ms 节拍
 *
 * 说明   :
 *   - 时钟节拍用 FreeRTOS 自带的 SysTick 中断（1000Hz），应用层全部用
 *     vTaskDelay/vTaskDelayUntil 计时，不再用空循环 delay。
 *   - 采用 heap_4 动态分配，5 个业务任务 + 1 个空闲任务。
 *   - 中断优先级分组必须在 main() 中设置为 NVIC_PriorityGroup_4，
 *     且调用 FreeRTOS API 的中断优先级数值不得小于 5（数值越大优先级越低）。
 ******************************************************************************/
#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#include "stm32f10x.h"

/* ------------------------- 调度器 / 任务基本配置 ------------------------- */
#define configUSE_PREEMPTION                    1   /* 抢占式调度 */
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 1   /* 使用 Cortex-M3 CLZ 指令选任务 */
#define configUSE_IDLE_HOOK                     0
#define configUSE_TICK_HOOK                     0
#define configCPU_CLOCK_HZ                      (SystemCoreClock)   /* 72MHz */
#define configTICK_RATE_HZ                      ((TickType_t)1000)  /* 1ms 一个节拍 */
#define configMAX_PRIORITIES                    (5)
#define configMINIMAL_STACK_SIZE                ((unsigned short)128)
#define configTOTAL_HEAP_SIZE                   ((size_t)(16 * 1024)) /* heap_4 共 16KB（新增 GUI 任务与 STemWin 互斥锁） */
#define configMAX_TASK_NAME_LEN                 (16)
#define configUSE_TRACE_FACILITY                0
#define configUSE_16_BIT_TICKS                  0
#define configIDLE_SHOULD_YIELD                 1

/* ------------------------- 同步与通信组件 ------------------------- */
#define configUSE_MUTEXES                       1   /* 串口发送互斥锁 */
#define configUSE_RECURSIVE_MUTEXES             0
#define configUSE_COUNTING_SEMAPHORES           0
#define configQUEUE_REGISTRY_SIZE               0
#define configUSE_QUEUE_SETS                    0
#define configUSE_TIME_SLICING                  1   /* 同优先级任务按节拍轮转 */
#define configUSE_NEWLIB_REENTRANT              0
#define configENABLE_BACKWARD_COMPATIBILITY     1
#define configSUPPORT_STATIC_ALLOCATION         0
#define configSUPPORT_DYNAMIC_ALLOCATION        1
#define configUSE_TASK_NOTIFICATIONS            1

/* 本工程不使用软件定时器 / 协程 / 事件组，减少代码体积 */
#define configUSE_TIMERS                        0
#define configUSE_CO_ROUTINES                   0
#define configMAX_CO_ROUTINE_PRIORITIES         (2)
#define configUSE_EVENT_GROUPS                  0

/* 调试辅助（默认关闭） */
#define configCHECK_FOR_STACK_OVERFLOW          0
#define configUSE_MALLOC_FAILED_HOOK            0
#define configUSE_TICKLESS_IDLE                 0
#define configUSE_APPLICATION_TASK_TAG          0

/* ------------------------- 中断优先级（Cortex-M3 4 位优先级） ------------------------- */
#define configPRIO_BITS                         4   /* STM32F103 只用高 4 位 */
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY 15
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5

/* 内核中断（PendSV/SysTick）放到最低优先级 15 */
#define configKERNEL_INTERRUPT_PRIORITY \
        (configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))
/* 可由 FreeRTOS API 屏蔽的最高中断优先级：数值 5（<=5 的中断不受内核临界区影响） */
#define configMAX_SYSCALL_INTERRUPT_PRIORITY \
        (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))

/* ------------------------- 可选 API 裁剪 ------------------------- */
#define INCLUDE_vTaskPrioritySet                1
#define INCLUDE_uxTaskPriorityGet               1
#define INCLUDE_vTaskDelete                     1
#define INCLUDE_vTaskSuspend                    1
#define INCLUDE_vTaskDelayUntil                 1
#define INCLUDE_vTaskDelay                      1
#define INCLUDE_eTaskGetState                   1

/* ------------------------- 异常处理函数映射 ------------------------- */
/* FreeRTOS 的 PendSV/SysTick/SVC 处理函数直接覆盖启动文件里的弱定义符号 */
#define vPortSVCHandler     SVC_Handler
#define xPortPendSVHandler  PendSV_Handler
#define xPortSysTickHandler SysTick_Handler

/* 断言：进入死循环方便调试（可用调试器查看） */
#define configASSERT(x) if ((x) == 0) { taskDISABLE_INTERRUPTS(); for (;;) {} }

#endif /* FREERTOS_CONFIG_H */
