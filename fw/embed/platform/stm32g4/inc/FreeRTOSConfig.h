#pragma once
#include "stm32g431xx.h"

#define configCPU_CLOCK_HZ SystemCoreClock
#define configTICK_RATE_HZ 1000U
#define configTICK_TYPE_WIDTH_IN_BITS TICK_TYPE_WIDTH_32_BITS
#define configUSE_PREEMPTION 1
#define configMAX_PRIORITIES 5
#define configMINIMAL_STACK_SIZE 128U
#define configTOTAL_HEAP_SIZE (7U * 1024U)
#define configUSE_IDLE_HOOK 0
#define configUSE_TICK_HOOK 0
#define INCLUDE_vTaskDelay 1
#define INCLUDE_xTaskGetSchedulerState 1

// SPI and CAN use priority 5. The higher-priority ADC ISR does not call FreeRTOS.
#define configMAX_SYSCALL_INTERRUPT_PRIORITY (5U << (8U - __NVIC_PRIO_BITS))
#define vPortSVCHandler SVC_Handler
#define xPortPendSVHandler PendSV_Handler
