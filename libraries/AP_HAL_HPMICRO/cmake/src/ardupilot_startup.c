#include "board.h"
#include "hpm_l1c_drv.h"
#include "hpm_boot_mark.h"
#include <stdint.h>

/*
 * Boot breadcrumbs (see hpm_boot_mark.h). The linker script places this
 * instance in .boot_mark at the start of SHARE_RAM, which c_startup() does
 * not clear, (and heap_5 starts after it).
 *
 * Do NOT call libc memcpy/memset here — .data may not be live yet.
 * Do NOT touch WDG clocks here — enabling them can arm a short ROM timeout.
 */
struct hpm_boot_mark_t hpm_boot_mark __attribute__((section(".boot_mark"), used));

static inline void hpm_fence_i(void)
{
    __asm volatile ("fence.i" ::: "memory");
}

static void hpm_copy(uint8_t *dst, const uint8_t *src, uint32_t n)
{
    while (n >= 4U && ((((uint32_t)(uintptr_t)dst) | ((uint32_t)(uintptr_t)src)) & 3U) == 0U) {
        *(uint32_t *)dst = *(const uint32_t *)src;
        dst += 4;
        src += 4;
        n -= 4;
    }
    while (n--) {
        *dst++ = *src++;
    }
}

static void hpm_zero(uint8_t *dst, uint32_t n)
{
    while (n >= 4U && (((uintptr_t)dst) & 3U) == 0U) {
        *(uint32_t *)dst = 0;
        dst += 4;
        n -= 4;
    }
    while (n--) {
        *dst++ = 0;
    }
}

void c_startup(void)
{
    uint32_t size;
    extern uint8_t __bss_start__[], __bss_end__[];
    extern uint8_t __tdata_start__[], __tdata_end__[];
    extern uint8_t __data_start__[], __data_end__[];
    extern uint8_t __ramfunc_start__[], __ramfunc_end__[];
    extern uint8_t __noncacheable_bss_start__[], __noncacheable_bss_end__[];
    extern uint8_t __noncacheable_init_start__[], __noncacheable_init_end__[];
    extern uint8_t __data_load_addr__[], __tdata_load_addr__[];
    extern uint8_t __fast_load_addr__[], __noncacheable_init_load_addr__[], __ardupilot_load_addr__[];
    extern uint8_t __fast_ram_bss_start__[], __fast_ram_bss_end__[];
    extern uint8_t __fast_ram_init_start__[], __fast_ram_init_end__[], __fast_ram_init_load_addr__[];
    extern uint8_t __ardupilot_ram_start__[], __ardupilot_ram_end__[];
    extern uint8_t __ardupilot_data_load_addr__[];
    extern uint8_t __ardupilot_init_start__[], __ardupilot_init_end__[];
    extern uint8_t __cpu1_slv_start__[], __cpu1_slv_end__[];

    /*
     * Drop D-cache for section init (I-cache stays on for XIP). Proven path
     * to stage=14 with tiny ILM vectors; AXI BSS zero is write-only so still
     * fast enough without D-cache.
     *
     * Do this BEFORE touching the boot marks: l1c_dc_disable() neither writes
     * back nor invalidates, so a mark line dirtied before the disable stayed
     * in the cache and shadowed the writes done with the cache off once it
     * was re-enabled (this lost the CSTARTUP_DONE flag).
     */
    l1c_dc_disable();
    l1c_dc_invalidate_all();

    if (hpm_boot_mark.magic == HPM_BOOT_MARK_MAGIC) {
        hpm_boot_mark.prev_stage = hpm_boot_mark.stage;
        hpm_boot_mark.prev_size = hpm_boot_mark.size;
        hpm_boot_mark.boots++;
    } else {
        hpm_boot_mark.boots = 1;
        hpm_boot_mark.prev_stage = 0;
        hpm_boot_mark.prev_size = 0;
        hpm_boot_mark.flags = 0;
    }
    hpm_boot_mark.magic = HPM_BOOT_MARK_MAGIC;
    hpm_boot_mark_set(HPM_BOOT_STAGE_CSTARTUP_BEGIN);
    hpm_boot_mark_set(HPM_BOOT_STAGE_DCACHE_OFF);

#if defined(FLASH_XIP) || defined(FLASH_UF2)
    extern uint8_t __vector_ram_start__[], __vector_ram_end__[], __vector_load_addr__[];
    size = __vector_ram_end__ - __vector_ram_start__;
    hpm_boot_mark_stage(HPM_BOOT_STAGE_VECTORS, size);
    hpm_copy(__vector_ram_start__, __vector_load_addr__, size);
    hpm_fence_i();
#endif

    /* CPU1_SLV is heap_5 fill — skip 512KB clear. */
    (void)(__cpu1_slv_end__ - __cpu1_slv_start__);
    hpm_boot_mark_set(HPM_BOOT_STAGE_CPU1_SLV_SKIP);

    size = __ardupilot_init_end__ - __ardupilot_init_start__;
    hpm_boot_mark_stage(HPM_BOOT_STAGE_ARDUPILOT_INIT, size);
    if ((uintptr_t)__ardupilot_init_start__ != (uintptr_t)__ardupilot_data_load_addr__) {
        hpm_copy(__ardupilot_init_start__, __ardupilot_data_load_addr__, size);
    }

    size = __bss_end__ - __bss_start__;
    hpm_boot_mark_stage(HPM_BOOT_STAGE_BSS, size);
    hpm_zero(__bss_start__, size);

    size = __noncacheable_bss_end__ - __noncacheable_bss_start__;
    hpm_boot_mark_stage(HPM_BOOT_STAGE_NONCACHE_BSS, size);
    hpm_zero(__noncacheable_bss_start__, size);

    size = __fast_ram_bss_end__ - __fast_ram_bss_start__;
    hpm_boot_mark_stage(HPM_BOOT_STAGE_FAST_RAM_BSS, size);
    if (size) {
        hpm_zero(__fast_ram_bss_start__, size);
    }

    size = __data_end__ - __data_start__;
    hpm_boot_mark_stage(HPM_BOOT_STAGE_DATA, size);
    hpm_copy(__data_start__, __data_load_addr__, size);

    size = __ramfunc_end__ - __ramfunc_start__;
    hpm_boot_mark_stage(HPM_BOOT_STAGE_RAMFUNC, size);
    /* .fast sits in ILM just after .vectors and holds the GPIO ISR. */
    if (size) {
        hpm_copy(__ramfunc_start__, __fast_load_addr__, size);
        hpm_fence_i();
    }

    size = __ardupilot_ram_end__ - __ardupilot_ram_start__;
    hpm_boot_mark_stage(HPM_BOOT_STAGE_ARDUPILOT_RAM, size);
    if (size) {
        hpm_copy(__ardupilot_ram_start__, __ardupilot_load_addr__, size);
        hpm_fence_i();
    }

    size = __tdata_end__ - __tdata_start__;
    hpm_boot_mark_stage(HPM_BOOT_STAGE_TDATA, size);
    if (size) {
        hpm_copy(__tdata_start__, __tdata_load_addr__, size);
    }

    size = __noncacheable_init_end__ - __noncacheable_init_start__;
    hpm_boot_mark_stage(HPM_BOOT_STAGE_NONCACHE_INIT, size);
    if (size) {
        hpm_copy(__noncacheable_init_start__, __noncacheable_init_load_addr__, size);
    }

    size = __fast_ram_init_end__ - __fast_ram_init_start__;
    hpm_boot_mark_stage(HPM_BOOT_STAGE_FAST_RAM_INIT, size);
    if (size) {
        hpm_copy(__fast_ram_init_start__, __fast_ram_init_load_addr__, size);
    }

    hpm_boot_mark_set(HPM_BOOT_STAGE_CSTARTUP_DONE);
    hpm_boot_mark_flag(HPM_BOOT_FLAG_CSTARTUP_DONE);

    l1c_dc_enable();
    /* drop anything cached before the disable so the boot marks stay coherent */
    l1c_dc_invalidate_all();
}
