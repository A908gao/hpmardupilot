/*
 * Copyright (c) 2025,2026 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 */
#pragma once

#include <stdint.h>
#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_HAL/AP_HAL_Macros.h>
#include <AP_HAL/Semaphores.h>
#include "HAL_HPM_Namespace.h"
#include <FreeRTOS.h>
#include <semphr.h>

/*
 * Canard builds static arrays of HAL_Semaphore (HandlerList::sem[N]).
 * Creating FreeRTOS mutexes in those C++ static constructors races the
 * heap/scheduler and hard-faulted once CANARD_NUM_HANDLERS grew to 3.
 * Construction only clears the handle; the mutex is created on first use.
 */
class HPMicro::Semaphore : public AP_HAL::Semaphore
{
public:
    Semaphore();
    bool give() override;
    bool take(uint32_t timeout_ms) override;
    bool take_nonblocking() override;
    void take_blocking() override;

    bool check_owner();
protected:
    void ensure_created();
    SemaphoreHandle_t handle;
};

class HPMicro::BinarySemaphore : public AP_HAL::BinarySemaphore {
public:
    BinarySemaphore(bool initial_state=false);
    ~BinarySemaphore(void);

    CLASS_NO_COPY(BinarySemaphore);

    bool wait(uint32_t timeout_us) override;
    bool wait_blocking(void) override;
    void signal(void) override;
    void signal_ISR(void) override;

protected:
    void ensure_created();
    SemaphoreHandle_t _sem;
    bool _initial_state;
};
