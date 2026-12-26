/*
 * Copyright (c) 2025,2026 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 */
#include <AP_HAL/AP_HAL.h>
#include "HAL_HPM_Class.h"

#include "Semaphores.h"

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"

static const AP_HAL::HAL& hpmhal = AP_HAL::get_HAL();

using namespace HPMicro;

Semaphore::Semaphore()
{
    handle = nullptr;
}

void Semaphore::ensure_created()
{
    if (handle != nullptr) {
        return;
    }
    /* First use is after scheduler/heap are up (e.g. DroneCAN init). */
    handle = xSemaphoreCreateRecursiveMutex();
}

bool Semaphore::give()
{
    ensure_created();
    if (handle == nullptr) {
        return false;
    }
    return xSemaphoreGiveRecursive(handle) == pdTRUE;
}

bool Semaphore::take(uint32_t timeout_ms)
{
    if (timeout_ms == HAL_SEMAPHORE_BLOCK_FOREVER) {
        take_blocking();
        return true;
    }
    if (take_nonblocking()) {
        return true;
    }
    uint64_t start = AP_HAL::micros64();
    do {
        hpmhal.scheduler->delay_microseconds(200);
        if (take_nonblocking()) {
            return true;
        }
    } while ((AP_HAL::micros64() - start) < timeout_ms * 1000ULL);
    return false;
}

void Semaphore::take_blocking()
{
    ensure_created();
    if (handle == nullptr) {
        return;
    }
    xSemaphoreTakeRecursive(handle, portMAX_DELAY);
}

bool Semaphore::take_nonblocking()
{
    ensure_created();
    if (handle == nullptr) {
        return false;
    }
    return xSemaphoreTakeRecursive(handle, 0) == pdTRUE;
}

bool Semaphore::check_owner()
{
    ensure_created();
    if (handle == nullptr) {
        return false;
    }
    return xSemaphoreGetMutexHolder(handle) == xTaskGetCurrentTaskHandle();
}

/*
  BinarySemaphore implementation
 */
BinarySemaphore::BinarySemaphore(bool initial_state)
{
    _sem = nullptr;
    _initial_state = initial_state;
}

void BinarySemaphore::ensure_created()
{
    if (_sem != nullptr) {
        return;
    }
    _sem = xSemaphoreCreateBinary();
    if (_sem != nullptr && _initial_state) {
        xSemaphoreGive(_sem);
    }
}

bool BinarySemaphore::wait(uint32_t timeout_us)
{
    ensure_created();
    if (_sem == nullptr) {
        return false;
    }
    // timeout_us < 1ms used to become 0 ticks → busy-spin (starves USB/idle).
    TickType_t ticks = pdMS_TO_TICKS((timeout_us + 999U) / 1000U);
    if (timeout_us > 0 && ticks == 0) {
        ticks = 1;
    }
    return xSemaphoreTake(_sem, ticks) == pdTRUE;
}

bool BinarySemaphore::wait_blocking()
{
    ensure_created();
    if (_sem == nullptr) {
        return false;
    }
    return xSemaphoreTake(_sem, portMAX_DELAY) == pdTRUE;
}

void BinarySemaphore::signal()
{
    ensure_created();
    if (_sem == nullptr) {
        return;
    }
    xSemaphoreGive(_sem);
}

void BinarySemaphore::signal_ISR()
{
    ensure_created();
    if (_sem == nullptr) {
        return;
    }
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xSemaphoreGiveFromISR(_sem, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

BinarySemaphore::~BinarySemaphore(void)
{
    if (_sem != nullptr) {
        vSemaphoreDelete(_sem);
    }
    _sem = nullptr;
}
