/*
 * Copyright (c) 2026 HPMicro
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * FreeRTOS heap_5 — ChibiOS-style: fill leftover of each usable region.
 *
 * Included (address order):
 *   DLM slack, AXI_tail, AXI_HI leftover, SHARE, CPU1_SLV, AHB, APB
 *
 * Excluded:
 *   ILM — code
 *   NONCACHE — DMA tinyalloc pool only (NC in heap_5 faulted USB)
 *   DLM head — .ardupilot_init / task_wa / task_pool / newlib / IRQ stack
 */
#include "FreeRTOS.h"
#include "task.h"
#include <stddef.h>
#include <stdint.h>

extern uint8_t __heap5_dlm_start__[], __heap5_dlm_end__[];
extern uint8_t __heap5_axi_tail_start__[], __heap5_axi_tail_end__[];
extern uint8_t __heap5_axi_hi_start__[], __heap5_axi_hi_end__[];
extern uint8_t __heap5_share_start__[], __heap5_share_end__[];
extern uint8_t __heap5_cpu1_start__[], __heap5_cpu1_end__[];
extern uint8_t __heap5_ahb_start__[], __heap5_ahb_end__[];
extern uint8_t __heap5_apb_start__[], __heap5_apb_end__[];

static size_t g_heap5_total;
static uint8_t g_heap5_ready;

size_t hpm_heap5_total_bytes(void)
{
    return g_heap5_total;
}

uint8_t hpm_heap5_is_ready(void)
{
    return g_heap5_ready;
}

static size_t region_size(uint8_t *start, uint8_t *end)
{
    if (end <= start) {
        return 0;
    }
    return (size_t)(end - start);
}

void hpm_heap5_init(void)
{
    if (g_heap5_ready) {
        return;
    }

    HeapRegion_t regions[8];
    size_t n = 0;
    size_t total = 0;

#define ADD_REGION(start, end)                                         \
    do {                                                               \
        const size_t sz = region_size((start), (end));                  \
        if (sz >= 512U && n < (sizeof(regions) / sizeof(regions[0])) - 1U) { \
            regions[n].pucStartAddress = (start);                      \
            regions[n].xSizeInBytes = sz;                              \
            total += sz;                                               \
            n++;                                                       \
        }                                                              \
    } while (0)

    ADD_REGION(__heap5_dlm_start__, __heap5_dlm_end__);
    ADD_REGION(__heap5_axi_tail_start__, __heap5_axi_tail_end__);
    ADD_REGION(__heap5_axi_hi_start__, __heap5_axi_hi_end__);
    ADD_REGION(__heap5_share_start__, __heap5_share_end__);
    ADD_REGION(__heap5_cpu1_start__, __heap5_cpu1_end__);
    ADD_REGION(__heap5_ahb_start__, __heap5_ahb_end__);
    ADD_REGION(__heap5_apb_start__, __heap5_apb_end__);

#undef ADD_REGION

    regions[n].pucStartAddress = NULL;
    regions[n].xSizeInBytes = 0;

    vPortDefineHeapRegions(regions);
    g_heap5_total = total;
    g_heap5_ready = 1;
}

void __attribute__((constructor(101))) hpm_heap5_constructor(void)
{
    hpm_heap5_init();
}
