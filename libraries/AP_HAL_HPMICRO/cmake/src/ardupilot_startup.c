#include "board.h"
#include "hpm_l1c_drv.h"
#include <stdint.h>

/*
 * Boot breadcrumbs in SHARE_RAM (c_startup does not clear it).
 * SHARE_RAM start (survives c_startup; heap_5 may overwrite later).
 * [0]=magic 0xB007DADA  [1]=stage  [2]=size  [3]=boots
 * [4]=prev stage  [5]=prev size  [6]=flags bit0=done
 *
 * Do NOT call libc memcpy/memset here — .data may not be live yet.
 * Do NOT touch WDG clocks here — enabling them can arm a short ROM timeout.
 */
#define HPM_BOOT_MARK ((volatile uint32_t *)0x0117C000u)
#define HPM_BOOT_MAGIC 0xB007DADAu

static inline void hpm_boot_mark(uint32_t stage, uint32_t size)
{
    HPM_BOOT_MARK[0] = HPM_BOOT_MAGIC;
    HPM_BOOT_MARK[1] = stage;
    HPM_BOOT_MARK[2] = size;
}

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

    if (HPM_BOOT_MARK[0] == HPM_BOOT_MAGIC) {
        HPM_BOOT_MARK[4] = HPM_BOOT_MARK[1];
        HPM_BOOT_MARK[5] = HPM_BOOT_MARK[2];
        HPM_BOOT_MARK[3]++;
    } else {
        HPM_BOOT_MARK[3] = 1;
        HPM_BOOT_MARK[4] = 0;
        HPM_BOOT_MARK[5] = 0;
        HPM_BOOT_MARK[6] = 0;
    }
    hpm_boot_mark(1, 0);

    /*
     * Drop D-cache for section init (I-cache stays on for XIP). Proven path
     * to stage=14 with tiny ILM vectors; AXI BSS zero is write-only so still
     * fast enough without D-cache.
     */
    l1c_dc_disable();
    hpm_boot_mark(15, 0);

#if defined(FLASH_XIP) || defined(FLASH_UF2)
    extern uint8_t __vector_ram_start__[], __vector_ram_end__[], __vector_load_addr__[];
    size = __vector_ram_end__ - __vector_ram_start__;
    hpm_boot_mark(2, size);
    hpm_copy(__vector_ram_start__, __vector_load_addr__, size);
    hpm_fence_i();
#endif

    /* CPU1_SLV is heap_5 fill — skip 512KB clear. */
    (void)(__cpu1_slv_end__ - __cpu1_slv_start__);
    hpm_boot_mark(3, 0);

    size = __ardupilot_init_end__ - __ardupilot_init_start__;
    hpm_boot_mark(4, size);
    if ((uintptr_t)__ardupilot_init_start__ != (uintptr_t)__ardupilot_data_load_addr__) {
        hpm_copy(__ardupilot_init_start__, __ardupilot_data_load_addr__, size);
    }

    size = __bss_end__ - __bss_start__;
    hpm_boot_mark(5, size);
    hpm_zero(__bss_start__, size);

    size = __noncacheable_bss_end__ - __noncacheable_bss_start__;
    hpm_boot_mark(6, size);
    hpm_zero(__noncacheable_bss_start__, size);

    size = __fast_ram_bss_end__ - __fast_ram_bss_start__;
    hpm_boot_mark(7, size);
    if (size) {
        hpm_zero(__fast_ram_bss_start__, size);
    }

    size = __data_end__ - __data_start__;
    hpm_boot_mark(8, size);
    hpm_copy(__data_start__, __data_load_addr__, size);

    size = __ramfunc_end__ - __ramfunc_start__;
    hpm_boot_mark(9, size);
    /* .fast sits in ILM just after .vectors and holds the GPIO ISR. */
    if (size) {
        hpm_copy(__ramfunc_start__, __fast_load_addr__, size);
        hpm_fence_i();
    }

    size = __ardupilot_ram_end__ - __ardupilot_ram_start__;
    hpm_boot_mark(10, size);
    if (size) {
        hpm_copy(__ardupilot_ram_start__, __ardupilot_load_addr__, size);
        hpm_fence_i();
    }

    size = __tdata_end__ - __tdata_start__;
    hpm_boot_mark(11, size);
    if (size) {
        hpm_copy(__tdata_start__, __tdata_load_addr__, size);
    }

    size = __noncacheable_init_end__ - __noncacheable_init_start__;
    hpm_boot_mark(12, size);
    if (size) {
        hpm_copy(__noncacheable_init_start__, __noncacheable_init_load_addr__, size);
    }

    size = __fast_ram_init_end__ - __fast_ram_init_start__;
    hpm_boot_mark(13, size);
    if (size) {
        hpm_copy(__fast_ram_init_start__, __fast_ram_init_load_addr__, size);
    }

    hpm_boot_mark(14, 0);
    HPM_BOOT_MARK[6] |= 1u;

    l1c_dc_enable();
}
