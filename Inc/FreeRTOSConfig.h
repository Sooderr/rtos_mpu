#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

/* ---- Частоты ---- */
#define configCPU_CLOCK_HZ                  16000000UL   /* HSI 16 МГц, как во всех наших проектах */
#define configTICK_RATE_HZ                  1000         /* тик планировщика 1 мс */
#define configTICK_TYPE_WIDTH_IN_BITS       TICK_TYPE_WIDTH_32_BITS

/* ---- Планировщик ---- */
#define configUSE_PREEMPTION                1            /* задача с высоким приоритетом вытесняет низкую */
#define configMAX_PRIORITIES                5            /* приоритеты 0..4 */
#define configMINIMAL_STACK_SIZE            128          /* в словах (×4 байта) = 512 байт */
#define configMAX_TASK_NAME_LEN             16
#define configUSE_IDLE_HOOK                 1            /* вызывать vApplicationIdleHook (счётчик idle_count) */
#define configUSE_TICKLESS_IDLE             1            /* спать без тиков, пока задачам нечего делать */
#define configUSE_TICK_HOOK                 0

/* ---- Память ---- */
#define configSUPPORT_DYNAMIC_ALLOCATION    1
#define configSUPPORT_STATIC_ALLOCATION     0
#define configTOTAL_HEAP_SIZE               (16 * 1024)  /* 16 КБ из 128 КБ RAM чипа */

/* ---- Возможности ---- */
#define configUSE_MUTEXES                   1
#define configUSE_COUNTING_SEMAPHORES       1
#define configUSE_TIMERS                    1
#define configTIMER_TASK_PRIORITY           (configMAX_PRIORITIES - 1)
#define configTIMER_QUEUE_LENGTH            10
#define configTIMER_TASK_STACK_DEPTH        (configMINIMAL_STACK_SIZE * 2)
#define configUSE_CO_ROUTINES               0
#define configCHECK_FOR_STACK_OVERFLOW      0
#define configUSE_MALLOC_FAILED_HOOK        0

/* ---- Приоритеты прерываний (у STM32F4 4 бита: 0..15) ---- */
#define configPRIO_BITS                     4
#define configKERNEL_INTERRUPT_PRIORITY     (15 << (8 - configPRIO_BITS))  /* самый низкий */
#define configMAX_SYSCALL_INTERRUPT_PRIORITY (5 << (8 - configPRIO_BITS))  /* прерывания 5..15 могут звать FreeRTOS */

/* ---- Какие функции API включить ---- */
#define INCLUDE_vTaskDelay                  1
#define INCLUDE_xTaskDelayUntil             1
#define INCLUDE_vTaskDelete                 1
#define INCLUDE_vTaskSuspend                1
#define INCLUDE_vTaskPrioritySet            1
#define INCLUDE_uxTaskPriorityGet           1

/* ---- Ловушка ошибок: если условие ложно → остановиться (видно в отладчике) ---- */
#define configASSERT(x)  if ((x) == 0) { __asm volatile ("cpsid i"); for (;;) {} }

/* ---- Связать обработчики FreeRTOS с именами в таблице векторов STM32 ---- */
#define vPortSVCHandler      SVC_Handler
#define xPortPendSVHandler   PendSV_Handler
#define xPortSysTickHandler  SysTick_Handler

#endif /* FREERTOS_CONFIG_H */
