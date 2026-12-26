/*
 * Copyright (c) 2026 HPMicro
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "TaskStatic.h"
#include "MemGuard.h"
#include <AP_HAL/AP_HAL.h>
#include <string.h>

extern const AP_HAL::HAL &hal;

using namespace HPMicro;

TaskHandle_t HPMicro::hpm_task_create_static(TaskFunction_t fn,
                                             const char *name,
                                             uint32_t stack_words,
                                             void *param,
                                             UBaseType_t priority,
                                             StackType_t *stack_buf,
                                             StaticTask_t *tcb_buf)
{
    if (fn == nullptr || stack_buf == nullptr || tcb_buf == nullptr || stack_words < 64) {
        return nullptr;
    }
    TaskHandle_t h = xTaskCreateStatic(fn, name, stack_words, param, priority,
                                       stack_buf, tcb_buf);
    if (h != nullptr) {
        MemGuard::note_task_created(name, stack_words);
    }
    return h;
}

namespace {

struct PoolSlot {
    StaticTask_t tcb;
    StackType_t stack[HPM_TASK_POOL_STACK_WORDS];
    TaskHandle_t handle;
    bool used;
};

HPM_TASK_POOL_SECTION PoolSlot g_pool[HPM_TASK_POOL_SLOTS];

struct DeviceSlot {
    StaticTask_t tcb;
    StackType_t stack[HPM_DEVICE_STACK_WORDS];
    bool used;
};

HPM_TASK_DEVICE_SECTION DeviceSlot g_device[HPM_DEVICE_BUS_MAX];
static bool g_slots_ready;

TaskHandle_t create_on_heap(TaskFunction_t fn,
                            const char *name,
                            uint32_t words,
                            void *param,
                            UBaseType_t priority)
{
    TaskHandle_t dyn = nullptr;
    if (xTaskCreate(fn, name, words, param, priority, &dyn) == pdPASS) {
        MemGuard::note_task_created(name, words);
        if (hal.console) {
            hal.console->printf("TaskStatic: heap fallback %s %uW\n",
                                name ? name : "?", unsigned(words));
        }
        return dyn;
    }
    return nullptr;
}

}  // namespace

void HPMicro::hpm_task_slots_init(void)
{
    if (g_slots_ready) {
        return;
    }
    /* Sections are NOLOAD: used/handle must be cleared before first create. */
    for (uint32_t i = 0; i < HPM_TASK_POOL_SLOTS; i++) {
        g_pool[i].used = false;
        g_pool[i].handle = nullptr;
    }
    for (uint32_t i = 0; i < HPM_DEVICE_BUS_MAX; i++) {
        g_device[i].used = false;
    }
    g_slots_ready = true;
}

TaskHandle_t HPMicro::hpm_task_create_pooled(TaskFunction_t fn,
                                             const char *name,
                                             uint32_t stack_words,
                                             void *param,
                                             UBaseType_t priority)
{
    if (fn == nullptr) {
        return nullptr;
    }
    hpm_task_slots_init();
    uint32_t words = stack_words;
    if (words < 256) {
        words = 256;
    }

    /* Oversized: never clamp (DeviceBus/etc. need full depth) — heap fallback. */
    if (words > HPM_TASK_POOL_STACK_WORDS) {
        return create_on_heap(fn, name, words, param, priority);
    }

    taskENTER_CRITICAL();
    PoolSlot *slot = nullptr;
    for (uint32_t i = 0; i < HPM_TASK_POOL_SLOTS; i++) {
        if (!g_pool[i].used) {
            slot = &g_pool[i];
            slot->used = true;
            slot->handle = nullptr;
            break;
        }
    }
    taskEXIT_CRITICAL();

    if (slot != nullptr) {
        TaskHandle_t h = xTaskCreateStatic(fn, name, words, param, priority,
                                           slot->stack, &slot->tcb);
        if (h != nullptr) {
            slot->handle = h;
            MemGuard::note_task_created(name, words);
            return h;
        }
        taskENTER_CRITICAL();
        slot->used = false;
        taskEXIT_CRITICAL();
    }

    return create_on_heap(fn, name, words, param, priority);
}

TaskHandle_t HPMicro::hpm_task_create_device_bus(TaskFunction_t fn,
                                                 const char *name,
                                                 uint32_t stack_words,
                                                 void *param,
                                                 UBaseType_t priority)
{
    if (fn == nullptr) {
        return nullptr;
    }
    hpm_task_slots_init();
    uint32_t words = stack_words;
    if (words < 256) {
        words = 256;
    }
    if (words > HPM_DEVICE_STACK_WORDS) {
        words = HPM_DEVICE_STACK_WORDS;
    }

    taskENTER_CRITICAL();
    DeviceSlot *slot = nullptr;
    for (uint32_t i = 0; i < HPM_DEVICE_BUS_MAX; i++) {
        if (!g_device[i].used) {
            slot = &g_device[i];
            slot->used = true;
            break;
        }
    }
    taskEXIT_CRITICAL();

    if (slot != nullptr) {
        TaskHandle_t h = xTaskCreateStatic(fn, name, words, param, priority,
                                           slot->stack, &slot->tcb);
        if (h != nullptr) {
            MemGuard::note_task_created(name, words);
            return h;
        }
        taskENTER_CRITICAL();
        slot->used = false;
        taskEXIT_CRITICAL();
    }

    return create_on_heap(fn, name, words, param, priority);
}

void HPMicro::hpm_task_pool_release(TaskHandle_t handle)
{
    if (handle == nullptr) {
        return;
    }
    taskENTER_CRITICAL();
    for (uint32_t i = 0; i < HPM_TASK_POOL_SLOTS; i++) {
        if (g_pool[i].used && g_pool[i].handle == handle) {
            g_pool[i].used = false;
            g_pool[i].handle = nullptr;
            break;
        }
    }
    taskEXIT_CRITICAL();
}

/* Idle/timer static buffers: provided by hpm_sdk port.c */
