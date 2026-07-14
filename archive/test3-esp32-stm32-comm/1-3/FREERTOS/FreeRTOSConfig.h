/*
 * FreeRTOS V202212.01
 * Copyright (C) 2020 Amazon.com, Inc. or its affiliates.  All Rights Reserved.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy of
 * this software and associated documentation files (the "Software"), to deal in
 * the Software without restriction, including without limitation the rights to
 * use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of
 * the Software, and to permit persons to whom the Software is furnished to do so,
 * subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS
 * FOR A PARTICULAR PURPOSE AND ·NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR
 * COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
 * IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
 * CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 *
 * https://www.FreeRTOS.org
 * https://github.com/FreeRTOS
 *
 */

#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

/*-----------------------------------------------------------
 * Application specific definitions.
 *
 * These definitions should be adjusted for your particular hardware and
 * application requirements.
 *
 * THESE PARAMETERS ARE DESCRIBED WITHIN THE 'CONFIGURATION' SECTION OF THE
 * FreeRTOS API DOCUMENTATION AVAILABLE ON THE FreeRTOS.org WEB SITE.
 *
 * See http://www.freertos.org/a00110.html
 *----------------------------------------------------------*/

/* Ensure stdint is only used by the compiler, and not the assembler. */
//#ifdef __ICCARM__
#if defined(__ICCARM__) || defined(__CC_ARM) || defined(__GNUC__)
	#include <stdint.h>
	extern uint32_t SystemCoreClock;  /* 声明外部系统时钟变量，用于配置CPU频率 */
#endif

/* 内核行为配置 */
#define configUSE_PREEMPTION			1   /* 1:使用抢占式调度; 0:使用协作式调度 */
#define configUSE_TIME_SLICING		    1   /* 1:启用时间片轮转调度; 0:禁用 */
#define configUSE_IDLE_HOOK				0   /* 1:启用空闲任务钩子函数; 0:禁用 */
#define configUSE_TICK_HOOK				0   /* 1:启用时钟节拍钩子函数; 0:禁用 */

/* 时钟和频率配置 */
#define configCPU_CLOCK_HZ				( SystemCoreClock )              /* CPU时钟频率，通常等于SystemCoreClock */
#define configTICK_RATE_HZ				( ( TickType_t ) 1000 )          /* 系统节拍频率，1000Hz = 1ms一个节拍 */

/* 任务和内存配置 */
#define configMAX_PRIORITIES			( 32 )                           /* 最大任务优先级数量（0到configMAX_PRIORITIES-1） */
#define configMINIMAL_STACK_SIZE		( ( unsigned short ) 130 )      /* 空闲任务的最小堆栈大小（以字为单位） */
#define configTOTAL_HEAP_SIZE			( ( size_t ) ( 75 * 1024 ) )    /* 堆总大小（字节），用于动态内存分配 */
#define configMAX_TASK_NAME_LEN			( 10 )                          /* 任务名称最大长度 */

/* 系统功能配置 */
#define configUSE_TRACE_FACILITY		1   /* 1:启用可视化跟踪和调试功能; 0:禁用 */
#define configUSE_16_BIT_TICKS			0   /* 1:使用16位TickType_t; 0:使用32位TickType_t */
#define configIDLE_SHOULD_YIELD			1   /* 1:空闲任务在有同等优先级任务就绪时让出CPU; 0:不让出 */

/* 同步原语配置 */
#define configUSE_MUTEXES				1   /* 1:启用互斥量; 0:禁用 */
#define configQUEUE_REGISTRY_SIZE		8   /* 队列注册表大小，用于内核感知调试 */
#define configCHECK_FOR_STACK_OVERFLOW	0   /* 堆栈溢出检测级别(0:禁用,1:方法1,2:方法2) */
#define configUSE_RECURSIVE_MUTEXES		1   /* 1:启用递归互斥量; 0:禁用 */

/* 内存分配和调试配置 */
#define configUSE_MALLOC_FAILED_HOOK	0   /* 1:启用内存分配失败钩子函数; 0:禁用 */
#define configUSE_APPLICATION_TASK_TAG	0   /* 1:启用任务标签功能; 0:禁用 */
#define configUSE_COUNTING_SEMAPHORES	1   /* 1:启用计数信号量; 0:禁用 */
#define configGENERATE_RUN_TIME_STATS	0   /* 1:启用运行时统计; 0:禁用 */

#define configSUPPORT_STATIC_ALLOCATION 0  /* 注释掉:禁用静态内存分配; 取消注释:启用 */

/* 软件定时器定义 */
#define configUSE_TIMERS				1                                   /* 1:启用软件定时器; 0:禁用 */
#define configTIMER_TASK_PRIORITY		(configMAX_PRIORITIES-1)                               /* 定时器服务任务的优先级 */
#define configTIMER_QUEUE_LENGTH		10                                  /* 定时器命令队列长度 */
#define configTIMER_TASK_STACK_DEPTH	( configMINIMAL_STACK_SIZE * 2 )   /* 定时器服务任务的堆栈深度 */

/* 设置以下定义为1以包含API函数，为0以排除API函数 */
#define INCLUDE_vTaskPrioritySet		1   /* 包含vTaskPrioritySet()函数 */
#define INCLUDE_uxTaskPriorityGet		1   /* 包含uxTaskPriorityGet()函数 */
#define INCLUDE_vTaskDelete				1   /* 包含vTaskDelete()函数 */
#define INCLUDE_vTaskCleanUpResources	1   /* 包含vTaskCleanUpResources()函数 */
#define INCLUDE_vTaskSuspend			1   /* 包含vTaskSuspend()和vTaskResume()函数 */
#define INCLUDE_vTaskDelayUntil			1   /* 包含vTaskDelayUntil()函数 */
#define INCLUDE_vTaskDelay				1   /* 包含vTaskDelay()函数 */


/* Cortex-M特定定义 */
#ifdef __NVIC_PRIO_BITS
	/* __BVIC_PRIO_BITS将在使用CMSIS时指定 */
	#define configPRIO_BITS       		__NVIC_PRIO_BITS  /* 使用CMSIS定义的优先级位数 */
#else
	#define configPRIO_BITS       		4        /* 15个优先级级别（4位=2^4=16级，0-15） */
#endif

/* 可以在"设置优先级"函数中使用的最低中断优先级（数值越大优先级越低） */
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY			0xf    /* 最低优先级：15 */

/* 任何可以调用中断安全FreeRTOS API函数的中断服务程序可以使用的最高中断优先级。
 * 不要从任何优先级高于此值的中断调用中断安全FreeRTOS API函数！
 * （较高的优先级是较低的数值） */
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY	5     /* 受FreeRTOS管理的中断最高优先级：5 */

/* 内核端口层本身使用的中断优先级。这些对所有Cortex-M端口都是通用的，
 * 不依赖于任何特定的库函数。 */
#define configKERNEL_INTERRUPT_PRIORITY 		( configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS) )
/* !!!! configMAX_SYSCALL_INTERRUPT_PRIORITY不能设置为零 !!!!
   参见http://www.FreeRTOS.org/RTOS-Cortex-M3-M4.html */
#define configMAX_SYSCALL_INTERRUPT_PRIORITY 	( configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS) )

/* 正常的assert()语义，不依赖于提供assert.h头文件 */
#define configASSERT( x ) if( ( x ) == 0 ) { taskDISABLE_INTERRUPTS(); for( ;; ); }  /* 断言失败时禁用中断并死循环 */

/* 将FreeRTOS端口中断处理程序映射到其CMSIS标准名称的定义 */
#define vPortSVCHandler SVC_Handler           /* SVC系统调用中断映射 */
#define xPortPendSVHandler PendSV_Handler     /* PendSV可挂起系统调用中断映射 */
#define xPortSysTickHandler SysTick_Handler   /* SysTick系统节拍定时器中断映射 */

#endif /* FREERTOS_CONFIG_H */

