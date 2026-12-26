/*
 * Copyright (c) 2026 HPMicro
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * ChibiOS-style static task stacks for FreeRTOS (not ucHeap).
 *   Core APM_*     → .task_wa  (DLM)
 *   thread_create  → .task_pool (DLM)
 *   DeviceBus      → .task_device (AXI_HI), dedicated WA
 *   AXI_HI remainder + CPU1 + AXI_tail → heap_5
 */
#pragma once

#include "FreeRTOS.h"
#include "task.h"
#include "MemMap.h"
#include <stdint.h>

#ifndef HPM_TASK_POOL_SLOTS
/* Fits DLM leftover after core WA / newlib heap / IRQ stack (~70KB). */
#define HPM_TASK_POOL_SLOTS 10
#endif

#ifndef HPM_TASK_POOL_STACK_WORDS
/* CAN/NET/FTP/IO/probes; larger requests fall back to heap (no clamp). */
#define HPM_TASK_POOL_STACK_WORDS HPM_STACK_WORDS(5120U)
#endif

#ifndef HPM_DEVICE_BUS_MAX
#define HPM_DEVICE_BUS_MAX 4
#endif

#ifndef HPM_TASK_WA_SECTION
#define HPM_TASK_WA_SECTION __attribute__((section(".task_wa"), aligned(8)))
#endif
#ifndef HPM_TASK_POOL_SECTION
#define HPM_TASK_POOL_SECTION __attribute__((section(".task_pool"), aligned(8)))
#endif
#ifndef HPM_TASK_DEVICE_SECTION
#define HPM_TASK_DEVICE_SECTION __attribute__((section(".task_device"), aligned(8)))
#endif

namespace HPMicro {

/*
 * Create task with caller-provided static stack + TCB (core / DeviceBus).
 * stack_words is FreeRTOS depth in StackType_t units.
 */
TaskHandle_t hpm_task_create_static(TaskFunction_t fn,
                                    const char *name,
                                    uint32_t stack_words,
                                    void *param,
                                    UBaseType_t priority,
                                    StackType_t *stack_buf,
                                    StaticTask_t *tcb_buf);

/*
 * Create task from the shared static pool (DroneCAN/NET/FTP/probes/…).
 * Requests larger than HPM_TASK_POOL_STACK_WORDS use heap (full size).
 */
TaskHandle_t hpm_task_create_pooled(TaskFunction_t fn,
                                    const char *name,
                                    uint32_t stack_words,
                                    void *param,
                                    UBaseType_t priority);

/* DeviceBus: dedicated WA in AXI_HI (ChibiOS per-bus thread). */
TaskHandle_t hpm_task_create_device_bus(TaskFunction_t fn,
                                        const char *name,
                                        uint32_t stack_words,
                                        void *param,
                                        UBaseType_t priority);

/* Return a pooled slot after vTaskDelete (forever threads usually never call). */
void hpm_task_pool_release(TaskHandle_t handle);

/* .task_pool / .task_device are NOLOAD, so used flags are uncleared at boot. */
void hpm_task_slots_init(void);

}  // namespace HPMicro
