/*
 * Minimal FreeRTOS shims for ChibiOS APIs used by AP_IOMCU.
 * Only the event-wait/signal surface is provided.
 */
#pragma once

#include <stdint.h>
#include "FreeRTOS.h"
#include "event_groups.h"
#include "task.h"

#ifndef EVENT_MASK
#define EVENT_MASK(n) ((eventmask_t)(1U << (n)))
#endif

// Completes the incomplete type declared in AP_IOMCU.h
struct ch_thread {
    EventGroupHandle_t eg;
};

static inline uint32_t chTimeMS2I(uint32_t ms)
{
    return pdMS_TO_TICKS(ms);
}

static inline thread_t *chThdGetSelfX(void)
{
    // IOMCU owns a single dedicated thread; one event group is enough.
    // Use a static event group — avoid FreeRTOS heap during early IOMCU bring-up.
    static thread_t self;
    static StaticEventGroup_t eg_buf;
    if (self.eg == nullptr) {
        self.eg = xEventGroupCreateStatic(&eg_buf);
    }
    return &self;
}

static inline void chEvtSignal(thread_t *tp, eventmask_t mask)
{
    if (tp == nullptr || tp->eg == nullptr || mask == 0) {
        return;
    }
    if (xPortIsInsideInterrupt()) {
        BaseType_t woken = pdFALSE;
        xEventGroupSetBitsFromISR(tp->eg, mask, &woken);
        portYIELD_FROM_ISR(woken);
    } else {
        xEventGroupSetBits(tp->eg, mask);
    }
}

static inline eventmask_t chEvtWaitAnyTimeout(eventmask_t mask, uint32_t timeout)
{
    thread_t *self = chThdGetSelfX();
    if (self->eg == nullptr) {
        return 0;
    }
    // FreeRTOS event groups reserve the top byte; AP_IOMCU passes ~0.
    const EventBits_t bits = (EventBits_t)(mask & 0x00FFFFFFu);
    if (bits == 0) {
        return 0;
    }
    return (eventmask_t)xEventGroupWaitBits(self->eg, bits, pdTRUE, pdFALSE, timeout);
}
