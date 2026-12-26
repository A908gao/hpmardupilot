/*
 * Copyright (c) 2026 HPMicro
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * Boot-stage breadcrumbs kept in SHARE RAM.
 *
 * The area survives a core reset and is not cleared by c_startup(), so the
 * last stage reached before a hang can be read over the debugger even when no
 * console exists yet. It used to be poked through a hard-coded address
 * (0x0117C000) from several files; the linker script now reserves .boot_mark
 * at the start of SHARE_RAM and starts heap_5 after it, and this header is the
 * single definition of the layout.
 *
 * Only SHARE_RAM is touched here, so the inline helpers are safe to call from
 * c_startup() / __libc_init_array() before .data/.bss are initialised.
 */
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HPM_BOOT_MARK_MAGIC         0xB007DADAu

/* bits in struct hpm_boot_mark_t::flags */
#define HPM_BOOT_FLAG_CSTARTUP_DONE (1u << 0)
#define HPM_BOOT_FLAG_INITARRAY_DONE (1u << 1)
#define HPM_BOOT_FLAG_TRAP (1u << 2)

/*
 * Stage ids. c_startup() writes 1..15 while bringing up the sections, the
 * SDK's __libc_init_array() writes PREINIT/INIT_ARRAY_BASE + i while running
 * the static constructors, and the HAL writes 220/221 (Scheduler ctor) and
 * 230/231 (USB bring-up).
 */
enum hpm_boot_stage {
    HPM_BOOT_STAGE_CSTARTUP_BEGIN = 1,
    HPM_BOOT_STAGE_VECTORS,
    HPM_BOOT_STAGE_CPU1_SLV_SKIP,
    HPM_BOOT_STAGE_ARDUPILOT_INIT,
    HPM_BOOT_STAGE_BSS,
    HPM_BOOT_STAGE_NONCACHE_BSS,
    HPM_BOOT_STAGE_FAST_RAM_BSS,
    HPM_BOOT_STAGE_DATA,
    HPM_BOOT_STAGE_RAMFUNC,
    HPM_BOOT_STAGE_ARDUPILOT_RAM,
    HPM_BOOT_STAGE_TDATA,
    HPM_BOOT_STAGE_NONCACHE_INIT,
    HPM_BOOT_STAGE_FAST_RAM_INIT,
    HPM_BOOT_STAGE_CSTARTUP_DONE,
    HPM_BOOT_STAGE_DCACHE_OFF,

    HPM_BOOT_STAGE_PREINIT_BASE = 50,    /* 50 + i: preinit_array[i] */
    HPM_BOOT_STAGE_INIT_ARRAY_BASE = 100, /* 100 + i: init_array[i] */
    HPM_BOOT_STAGE_INIT_ARRAY_DONE = 200,

    HPM_BOOT_STAGE_SCHEDULER_CTOR_BEGIN = 220,
    HPM_BOOT_STAGE_SCHEDULER_CTOR_END = 221,
    HPM_BOOT_STAGE_USB_BEGIN = 230,
    HPM_BOOT_STAGE_USB_END = 231,
};

struct hpm_boot_mark_t {
    volatile uint32_t magic;       /* HPM_BOOT_MARK_MAGIC once initialised */
    volatile uint32_t stage;       /* last stage id reached */
    volatile uint32_t size;        /* payload size of that stage, bytes */
    volatile uint32_t boots;       /* boots since SHARE_RAM was last cleared */
    volatile uint32_t prev_stage;  /* final stage of the previous boot */
    volatile uint32_t prev_size;
    volatile uint32_t flags;       /* HPM_BOOT_FLAG_* */

    /* last trap seen by freertos_exception_handler(): kept across the soft
       reset so the debugger can read why the FC rebooted */
    volatile uint32_t trap_cause;    /* mcause */
    volatile uint32_t trap_mepc;     /* mepc (faulting instruction) */
    volatile uint32_t trap_mtval;    /* mtval (faulting access/instruction) */
    volatile uint32_t trap_mscratch; /* mscratch (ISR nesting / saved SP) */
};

/* single instance, placed in .boot_mark (start of SHARE_RAM) */
extern struct hpm_boot_mark_t hpm_boot_mark;

static inline void hpm_boot_mark_stage(uint32_t stage, uint32_t size)
{
    hpm_boot_mark.stage = stage;
    hpm_boot_mark.size = size;
}

static inline void hpm_boot_mark_set(uint32_t stage)
{
    hpm_boot_mark_stage(stage, 0);
}

static inline void hpm_boot_mark_flag(uint32_t flag)
{
    hpm_boot_mark.flags |= flag;
}

#ifdef __cplusplus
}
#endif
