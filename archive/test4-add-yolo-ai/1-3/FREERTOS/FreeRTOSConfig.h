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
 * FOR A PARTICULAR PURPOSE AND ��NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR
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
	extern uint32_t SystemCoreClock;  /* �����ⲿϵͳʱ�ӱ�������������CPUƵ�� */
#endif

/* �ں���Ϊ���� */
#define configUSE_PREEMPTION			1   /* 1:ʹ����ռʽ����; 0:ʹ��Э��ʽ���� */
#define configUSE_TIME_SLICING		    1   /* 1:����ʱ��Ƭ��ת����; 0:���� */
#define configUSE_IDLE_HOOK				0   /* 1:���ÿ��������Ӻ���; 0:���� */
#define configUSE_TICK_HOOK				0   /* 1:����ʱ�ӽ��Ĺ��Ӻ���; 0:���� */

/* ʱ�Ӻ�Ƶ������ */
#define configCPU_CLOCK_HZ				( SystemCoreClock )              /* CPUʱ��Ƶ�ʣ�ͨ������SystemCoreClock */
#define configTICK_RATE_HZ				( ( TickType_t ) 1000 )          /* ϵͳ����Ƶ�ʣ�1000Hz = 1msһ������ */

/* ������ڴ����� */
#define configMAX_PRIORITIES			( 32 )                           /* ����������ȼ�������0��configMAX_PRIORITIES-1�� */
#define configMINIMAL_STACK_SIZE		( ( unsigned short ) 130 )      /* �����������С��ջ��С������Ϊ��λ�� */
#define configTOTAL_HEAP_SIZE			( ( size_t ) ( 20 * 1024 ) )    /* 20KB heap (was 75KB - reduced for SRAM budget) */
#define configMAX_TASK_NAME_LEN			( 10 )                          /* ����������󳤶� */

/* ϵͳ�������� */
#define configUSE_TRACE_FACILITY		1   /* 1:���ÿ��ӻ����ٺ͵��Թ���; 0:���� */
#define configUSE_16_BIT_TICKS			0   /* 1:ʹ��16λTickType_t; 0:ʹ��32λTickType_t */
#define configIDLE_SHOULD_YIELD			1   /* 1:������������ͬ�����ȼ��������ʱ�ó�CPU; 0:���ó� */

/* ͬ��ԭ������ */
#define configUSE_MUTEXES				1   /* 1:���û�����; 0:���� */
#define configQUEUE_REGISTRY_SIZE		8   /* ����ע�����С�������ں˸�֪���� */
#define configCHECK_FOR_STACK_OVERFLOW	0   /* ��ջ�����⼶��(0:����,1:����1,2:����2) */
#define configUSE_RECURSIVE_MUTEXES		1   /* 1:���õݹ黥����; 0:���� */

/* �ڴ����͵������� */
#define configUSE_MALLOC_FAILED_HOOK	0   /* 1:�����ڴ����ʧ�ܹ��Ӻ���; 0:���� */
#define configUSE_APPLICATION_TASK_TAG	0   /* 1:���������ǩ����; 0:���� */
#define configUSE_COUNTING_SEMAPHORES	1   /* 1:���ü����ź���; 0:���� */
#define configGENERATE_RUN_TIME_STATS	0   /* 1:��������ʱͳ��; 0:���� */

#define configSUPPORT_STATIC_ALLOCATION 0  /* ע�͵�:���þ�̬�ڴ����; ȡ��ע��:���� */

/* ������ʱ������ */
#define configUSE_TIMERS				1                                   /* 1:����������ʱ��; 0:���� */
#define configTIMER_TASK_PRIORITY		(configMAX_PRIORITIES-1)                               /* ��ʱ��������������ȼ� */
#define configTIMER_QUEUE_LENGTH		10                                  /* ��ʱ��������г��� */
#define configTIMER_TASK_STACK_DEPTH	( configMINIMAL_STACK_SIZE * 2 )   /* ��ʱ����������Ķ�ջ��� */

/* �������¶���Ϊ1�԰���API������Ϊ0���ų�API���� */
#define INCLUDE_vTaskPrioritySet		1   /* ����vTaskPrioritySet()���� */
#define INCLUDE_uxTaskPriorityGet		1   /* ����uxTaskPriorityGet()���� */
#define INCLUDE_vTaskDelete				1   /* ����vTaskDelete()���� */
#define INCLUDE_vTaskCleanUpResources	1   /* ����vTaskCleanUpResources()���� */
#define INCLUDE_vTaskSuspend			1   /* ����vTaskSuspend()��vTaskResume()���� */
#define INCLUDE_vTaskDelayUntil			1   /* ����vTaskDelayUntil()���� */
#define INCLUDE_vTaskDelay				1   /* ����vTaskDelay()���� */


/* Cortex-M�ض����� */
#ifdef __NVIC_PRIO_BITS
	/* __BVIC_PRIO_BITS����ʹ��CMSISʱָ�� */
	#define configPRIO_BITS       		__NVIC_PRIO_BITS  /* ʹ��CMSIS��������ȼ�λ�� */
#else
	#define configPRIO_BITS       		4        /* 15�����ȼ�����4λ=2^4=16����0-15�� */
#endif

/* ������"�������ȼ�"������ʹ�õ�����ж����ȼ�����ֵԽ�����ȼ�Խ�ͣ� */
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY			0xf    /* ������ȼ���15 */

/* �κο��Ե����жϰ�ȫFreeRTOS API�������жϷ���������ʹ�õ�����ж����ȼ���
 * ��Ҫ���κ����ȼ����ڴ�ֵ���жϵ����жϰ�ȫFreeRTOS API������
 * ���ϸߵ����ȼ��ǽϵ͵���ֵ�� */
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY	5     /* ��FreeRTOS�������ж�������ȼ���5 */

/* �ں˶˿ڲ㱾��ʹ�õ��ж����ȼ�����Щ������Cortex-M�˿ڶ���ͨ�õģ�
 * ���������κ��ض��Ŀ⺯���� */
#define configKERNEL_INTERRUPT_PRIORITY 		( configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS) )
/* !!!! configMAX_SYSCALL_INTERRUPT_PRIORITY��������Ϊ�� !!!!
   �μ�http://www.FreeRTOS.org/RTOS-Cortex-M3-M4.html */
#define configMAX_SYSCALL_INTERRUPT_PRIORITY 	( configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS) )

/* ������assert()���壬���������ṩassert.hͷ�ļ� */
#define configASSERT( x ) if( ( x ) == 0 ) { taskDISABLE_INTERRUPTS(); for( ;; ); }  /* ����ʧ��ʱ�����жϲ���ѭ�� */

/* ��FreeRTOS�˿��жϴ�������ӳ�䵽��CMSIS��׼���ƵĶ��� */
#define vPortSVCHandler SVC_Handler           /* SVCϵͳ�����ж�ӳ�� */
#define xPortPendSVHandler PendSV_Handler     /* PendSV�ɹ���ϵͳ�����ж�ӳ�� */
#define xPortSysTickHandler SysTick_Handler   /* SysTickϵͳ���Ķ�ʱ���ж�ӳ�� */

#endif /* FREERTOS_CONFIG_H */

