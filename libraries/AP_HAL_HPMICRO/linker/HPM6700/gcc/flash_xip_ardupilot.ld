/*
 * Copyright (c) 2021-2023,2025 HPMicro
 * SPDX-License-Identifier: BSD-3-Clause
 */

ENTRY(_start)

STACK_SIZE = _stack_size;
HEAP_SIZE = _heap_size;

MEMORY
{
    /* HPM6754IAN2: 4MB flash; AXI SRAM0+1 = 1MB @ 0x01080000..0x0117FFFF */
    /* First 128KB holds the user bootloader. Application starts at 0x80020000. */
    FLASH (rx) : ORIGIN = 0x80020000, LENGTH = 0x003E0000
    ILM (wx) : ORIGIN = 0x00000000, LENGTH = 256K
    DLM (w) : ORIGIN = 0x00080000, LENGTH = 256K
    /* Core1 ILM+DLM via system bus — FreeRTOS ucHeap (single-core) */
    CPU1_SLV (wx) : ORIGIN = 0x01180000, LENGTH = 512K
    /*
     * AXI SRAM0+1 = 1MB @ 0x01080000..0x0117FFFF.
     * PMA NAPOT: NONCACHEABLE start must be aligned to its size (128K).
     * SHARE (16K) is fixed at 0x0117C000. Layout:
     *   AXI           0x01080000..0x0113FFFF  768K
     *   NONCACHEABLE  0x01140000..0x0115FFFF  128K  (128K-aligned, for USB/ETH DMA)
     *   AXI_HI        0x01160000..0x0117BFFF  112K  (cacheable leftover)
     *   SHARE         0x0117C000..0x0117FFFF   16K
     */
    AXI_SRAM (wx) : ORIGIN = 0x01080000, LENGTH = 768K
    NONCACHEABLE_RAM (wx) : ORIGIN = 0x01140000, LENGTH = 128K
    AXI_SRAM_HI (wx) : ORIGIN = 0x01160000, LENGTH = 112K
    SHARE_RAM (w) : ORIGIN = 0x0117C000, LENGTH = 16K
    AHB_SRAM (w) : ORIGIN = 0xF0300000, LENGTH = 32k
    APB_SRAM (w): ORIGIN = 0xF40F0000, LENGTH = 8k
}

__nor_cfg_option_load_addr__ = ORIGIN(FLASH) + 0x400;
__boot_header_load_addr__ = ORIGIN(FLASH) + 0x1000;
__app_load_addr__ = ORIGIN(FLASH) + 0x3000;
__boot_header_length__ = __boot_header_end__ - __boot_header_start__;
__app_offset__ = __app_load_addr__ - __boot_header_load_addr__;


SECTIONS
{
    .hpm_app_header ORIGIN(FLASH) : {
        KEEP(*(.hpm_app_header))
    } > FLASH

    .nor_cfg_option __nor_cfg_option_load_addr__ : {
        KEEP(*(.nor_cfg_option))
    } > FLASH

    .boot_header __boot_header_load_addr__ : {
        __boot_header_start__ = .;
        KEEP(*(.boot_header))
        KEEP(*(.fw_info_table))
        KEEP(*(.dc_info))
        __boot_header_end__ = .;
    } > FLASH

    .start __app_load_addr__ : {
        . = ALIGN(8);
        KEEP(*(.start))
        . = ALIGN(8);
    } > FLASH

    __vector_load_addr__ = ADDR(.start) + SIZEOF(.start);
    /*
     * ILM vectors ONLY — no hot-code mirror. The old ~150KB XIP→ILM blob
     * (HAL + FreeRTOS + EKF snippets) reset-loops in c_startup stage2 once
     * HAL_WITH_IO_MCU enlarges the image. Trap/IRQ stubs stay in ILM; the
     * rest (incl. FreeRTOS) runs from FLASH .text via XIP.
     */
    .vectors ORIGIN(ILM) : AT(__vector_load_addr__) {
        . = ALIGN(8);
        __vector_ram_start__ = .;
        KEEP(*(.vector_table))
        KEEP(*(.isr_vector))
        KEEP(*(.isr_vector.*))
        . = ALIGN(8);
        __vector_ram_end__ = .;
    } > ILM
    __ardupilot_load_addr__ = __vector_load_addr__ + SIZEOF(.vectors);
    /*
     * Hot-mirror disabled entirely on siyi_v6_hpm: even a shrunk ~85KB
     * XIP→AXI .ardupilot copy (mavlink/Attitude) still WDT/resets in
     * c_startup stage10 once HAL_WITH_IO_MCU is linked. Keep section as
     * an empty placeholder so startup symbols stay valid; code runs via
     * FLASH .text XIP.
     */
    .ardupilot ORIGIN(AXI_SRAM) : AT(__ardupilot_load_addr__) {
        . = ALIGN(8);
        __ardupilot_ram_start__ = .;
        __ardupilot_ram_end__ = .;
    } > AXI_SRAM

    __ardupilot_data_load_addr__ = __vector_load_addr__ + SIZEOF(.vectors) + SIZEOF(.ardupilot);
    /*
     * Keep hot rodata in FLASH (VMA=LMA). The old DLM mirror required a
     * ~130KB XIP→DLM copy in c_startup stage4 that still reset-loops with
     * HAL_WITH_IO_MCU. XIP access is fine for var_info / tables.
     */
    .ardupilot_init __ardupilot_data_load_addr__ : AT(__ardupilot_data_load_addr__) {
        . = ALIGN(8);
        __ardupilot_init_start__ = .;
        Parameters*.o*(.rodata)
        Parameters*.o*(.rodata*)
        Parameters*.o*(.srodata)
        Parameters*.o*(.srodata*)
        AC_*.o*(.rodata)
        AC_*.o*(.rodata*)
        AC_*.o*(.srodata)
        AC_*.o*(.srodata*)
        AP_*.o*(.rodata)
        AP_*.o*(.rodata*)
        AP_*.o*(.srodata)
        AP_*.o*(.srodata*)
        Attitude*.o*(.rodata)
        AP_AHRS*.o*(.rodata)
        Attitude*.o*(.rodata*)
        AP_AHRS*.o*(.rodata*)
        Attitude*.o*(.srodata)
        AP_AHRS*.o*(.srodata)
        Attitude*.o*(.srodata*)
        AP_AHRS*.o*(.srodata*)
        Semaphores*.o*(.rodata)
        timers*.o*(.rodata)
        queue*.o*(.rodata)
        list*.o*(.rodata)
        event_groups*.o*(.rodata)
        tasks*.o*(.rodata)
        port.c*.o*(.rodata)
        hpm_port*.o*(.rodata)
        portASM*.o*(.rodata)
        lib_a*.o*(.rodata)
        Semaphores*.o*(.rodata*)
        timers*.o*(.rodata*)
        queue*.o*(.rodata*)
        list*.o*(.rodata*)
        event_groups*.o*(.rodata*)
        tasks*.o*(.rodata*)
        port.c*.o*(.rodata*)
        hpm_port*.o*(.rodata*)
        portASM*.o*(.rodata*)
        lib_a*.o*(.rodata*)
        Semaphores*.o*(.srodata)
        timers*.o*(.srodata)
        queue*.o*(.srodata)
        list*.o*(.srodata)
        event_groups*.o*(.srodata)
        tasks*.o*(.srodata)
        port.c*.o*(.srodata)
        hpm_port*.o*(.srodata)
        portASM*.o*(.srodata)
        lib_a*.o*(.srodata)
        Semaphores*.o*(.srodata*)
        timers*.o*(.srodata*)
        queue*.o*(.srodata*)
        list*.o*(.srodata*)
        event_groups*.o*(.srodata*)
        tasks*.o*(.srodata*)
        port.c*.o*(.srodata*)
        hpm_port*.o*(.srodata*)
        portASM*.o*(.srodata*)
        lib_a*.o*(.srodata*)
        . = ALIGN(8);
        __ardupilot_init_end__ = .;
    } > FLASH

    .text (__ardupilot_data_load_addr__ + SIZEOF(.ardupilot_init)) : {
        . = ALIGN(8);
        /* hot modules live in ILM (.fast) — exclude them from the XIP .text */
        *(EXCLUDE_FILE (nx*.o* *AP_NavEKF3*.o* *AP_Math*.o*
                        control.cpp.*.o matrix3.cpp.*.o matrix_alg.cpp.*.o
                        quaternion.cpp.*.o vector2.cpp.*.o vector3.cpp.*.o
                        AP_AHRS.cpp.*.o AP_AHRS_Backend.cpp.*.o
                        AP_AHRS_Logging.cpp.*.o AP_AHRS_View.cpp.*.o
                        AC_AttitudeControl.cpp.*.o AC_AttitudeControl_Multi.cpp.*.o
                        AC_AttitudeControl_TS.cpp.*.o AC_PosControl.cpp.*.o
                        AP_InertialSensor.cpp.*.o AP_InertialSensor_Backend.cpp.*.o
                        AP_InertialSensor_Invensensev3.cpp.*.o
                        AP_InertialSensor_tempcal.cpp.*.o
                        tasks.c.obj* queue.c.obj* list.c.obj*) .text)
        *(EXCLUDE_FILE (nx*.o* *AP_NavEKF3*.o* *AP_Math*.o*
                        control.cpp.*.o matrix3.cpp.*.o matrix_alg.cpp.*.o
                        quaternion.cpp.*.o vector2.cpp.*.o vector3.cpp.*.o
                        AP_AHRS.cpp.*.o AP_AHRS_Backend.cpp.*.o
                        AP_AHRS_Logging.cpp.*.o AP_AHRS_View.cpp.*.o
                        AC_AttitudeControl.cpp.*.o AC_AttitudeControl_Multi.cpp.*.o
                        AC_AttitudeControl_TS.cpp.*.o AC_PosControl.cpp.*.o
                        AP_InertialSensor.cpp.*.o AP_InertialSensor_Backend.cpp.*.o
                        AP_InertialSensor_Invensensev3.cpp.*.o
                        AP_InertialSensor_tempcal.cpp.*.o
                        tasks.c.obj* queue.c.obj* list.c.obj*) .text*)
        *(EXCLUDE_FILE (nx*.o*) .rodata)
        *(EXCLUDE_FILE (nx*.o*) .rodata*)
        *(EXCLUDE_FILE (nx*.o*) .srodata)
        *(EXCLUDE_FILE (nx*.o*) .srodata*)

        *(.hash)
        *(.dyn*)
        *(.gnu*)
        *(.pl*)

        KEEP (*(.init))
        KEEP (*(.fini))

        /* section information for usbh class */
        . = ALIGN(8);
        __usbh_class_info_start__ = .;
        KEEP(*(.usbh_class_info))
        __usbh_class_info_end__ = .;

        /* RT-Thread related sections - Start */
        /* section information for finsh shell */
        . = ALIGN(4);
        __fsymtab_start = .;
        KEEP(*(FSymTab))
        __fsymtab_end = .;
        . = ALIGN(4);
        __vsymtab_start = .;
        KEEP(*(VSymTab))
        __vsymtab_end = .;
        . = ALIGN(4);

        . = ALIGN(4);
        __rt_init_start = .;
        KEEP(*(SORT(.rti_fn*)))
        __rt_init_end = .;
        . = ALIGN(4);

        /* section information for modules */
        . = ALIGN(4);
        __rtmsymtab_start = .;
        KEEP(*(RTMSymTab))
        __rtmsymtab_end = .;

        /* RT-Thread related sections - end */
        . = ALIGN(8);
    } > FLASH

    .eh_frame :
    {
        __eh_frame_start = .;
        KEEP(*(.eh_frame))
        __eh_frame_end = .;
    }  > FLASH

    .eh_frame_hdr :
    {
        KEEP(*(.eh_frame_hdr))
    }  > FLASH
    __eh_frame_hdr_start = SIZEOF(.eh_frame_hdr) > 0 ? ADDR(.eh_frame_hdr) : 0;
    __eh_frame_hdr_end = SIZEOF(.eh_frame_hdr) > 0 ? . : 0;

    .rel : {
        KEEP(*(.rel*))
    } > FLASH

    . = ALIGN(8);
    PROVIDE (__etext = .);
    PROVIDE (_etext = .);
    PROVIDE (etext = .);

    __data_load_addr__ = etext;
    .data : AT(__data_load_addr__) {
        . = ALIGN(8);
        __data_start__ = .;
        __global_pointer$ = . + 0x800;
        *(.data)
        *(.data*)
        *(.sdata)
        *(.sdata*)

        KEEP(*(.jcr))
        KEEP(*(.dynamic))
        KEEP(*(.got*))
        KEEP(*(.got))
        KEEP(*(.gcc_except_table))
        KEEP(*(.gcc_except_table.*))

        . = ALIGN(8);
        PROVIDE(__preinit_array_start = .);
        KEEP(*(.preinit_array))
        PROVIDE(__preinit_array_end = .);

        . = ALIGN(8);
        PROVIDE(__init_array_start = .);
        KEEP(*(SORT_BY_INIT_PRIORITY(.init_array.*)))
        KEEP(*(.init_array))
        PROVIDE(__init_array_end = .);

        . = ALIGN(8);
        PROVIDE(__fini_array_start = .);
        KEEP(*(SORT_BY_INIT_PRIORITY(.fini_array.*)))
        KEEP(*(.fini_array))
        PROVIDE(__fini_array_end = .);

        . = ALIGN(8);
        KEEP(*crtbegin*.o(.ctors))
        KEEP(*(EXCLUDE_FILE (*crtend*.o) .ctors))
        KEEP(*(SORT(.ctors.*)))
        KEEP(*(.ctors))

        . = ALIGN(8);
        KEEP(*crtbegin*.o(.dtors))
        KEEP(*(EXCLUDE_FILE (*crtend*.o) .dtors))
        KEEP(*(SORT(.dtors.*)))
        KEEP(*(.dtors))
        . = ALIGN(8);
        __data_end__ = .;
        PROVIDE (__edata = .);
        PROVIDE (_edata = .);
        PROVIDE (edata = .);
    } > AXI_SRAM

    __fast_load_addr__ = etext + SIZEOF(.data);
    .fast : AT(__fast_load_addr__) {
        . = ALIGN(8);
        PROVIDE(__ramfunc_start__ = .);
        *(.fast)
        *(.fast.*)
        nx*.o*(.text)
        nx*.o*(.text*)
        nx*.o*(.rodata)
        nx*.o*(.rodata*)
        nx*.o*(.srodata)
        nx*.o*(.srodata*)
        /* Hot ArduPilot code: XIP flash streams at ~115MB/s (~28 cycles
           per cold instruction) while ILM runs at 1 cycle/instruction.
           Keep the modules with the largest share of the main loop here. */
        *AP_NavEKF3*.o*(.text)
        *AP_NavEKF3*.o*(.text*)
        *control.cpp.*.o(.text)
        *control.cpp.*.o(.text*)
        *matrix3.cpp.*.o(.text)
        *matrix3.cpp.*.o(.text*)
        *matrix_alg.cpp.*.o(.text)
        *matrix_alg.cpp.*.o(.text*)
        *quaternion.cpp.*.o(.text)
        *quaternion.cpp.*.o(.text*)
        *vector2.cpp.*.o(.text)
        *vector2.cpp.*.o(.text*)
        *vector3.cpp.*.o(.text)
        *vector3.cpp.*.o(.text*)
        *AP_Math.cpp.*.o(.text)
        *AP_Math.cpp.*.o(.text*)
        *AP_AHRS.cpp.*.o(.text)
        *AP_AHRS.cpp.*.o(.text*)
        *AP_AHRS_Backend.cpp.*.o(.text)
        *AP_AHRS_Backend.cpp.*.o(.text*)
        *AP_AHRS_Logging.cpp.*.o(.text)
        *AP_AHRS_Logging.cpp.*.o(.text*)
        *AP_AHRS_View.cpp.*.o(.text)
        *AP_AHRS_View.cpp.*.o(.text*)
        *AC_AttitudeControl.cpp.*.o(.text)
        *AC_AttitudeControl.cpp.*.o(.text*)
        *AC_AttitudeControl_Multi.cpp.*.o(.text)
        *AC_AttitudeControl_Multi.cpp.*.o(.text*)
        *AC_AttitudeControl_TS.cpp.*.o(.text)
        *AC_AttitudeControl_TS.cpp.*.o(.text*)
        *AC_PosControl.cpp.*.o(.text)
        *AC_PosControl.cpp.*.o(.text*)
        *AP_InertialSensor.cpp.*.o(.text)
        *AP_InertialSensor.cpp.*.o(.text*)
        *AP_InertialSensor_Backend.cpp.*.o(.text)
        *AP_InertialSensor_Backend.cpp.*.o(.text*)
        *AP_InertialSensor_Invensensev3.cpp.*.o(.text)
        *AP_InertialSensor_Invensensev3.cpp.*.o(.text*)
        *AP_InertialSensor_tempcal.cpp.*.o(.text)
        *AP_InertialSensor_tempcal.cpp.*.o(.text*)
        *tasks.c.obj*(.text)
        *tasks.c.obj*(.text*)
        *queue.c.obj*(.text)
        *queue.c.obj*(.text*)
        *list.c.obj*(.text)
        *list.c.obj*(.text*)
        . = ALIGN(8);
        PROVIDE(__ramfunc_end__ = .);
    } > ILM



    __tdata_load_addr__ = etext + SIZEOF(.data) + SIZEOF(.fast);
    .tdata : AT(__tdata_load_addr__) {
        . = ALIGN(8);
        PROVIDE(__tdata_start__ = .);
        *(.tdata)
        *(.tdata.*)
        *(.gnu.linkonce.td.*)
        . = ALIGN(8);
        PROVIDE(__tdata_end__ = .);
    } > AXI_SRAM

    .tbss (NOLOAD) : {
        . = ALIGN(8);
        PROVIDE(__tbss_start__ = .);
        __thread_pointer$ = .;
        *(.tbss)
        *(.tbss.*)
        *(.gnu.linkonce.tb.*)
        *(.tcommon)
        . = ALIGN(8);
        PROVIDE(__tbss_end__ = .);
    } > AXI_SRAM

    __noncacheable_init_load_addr__ = etext + SIZEOF(.data) + SIZEOF(.fast) + SIZEOF(.tdata);
    .noncacheable.init : AT(__noncacheable_init_load_addr__) {
        . = ALIGN(8);
        __noncacheable_init_start__ = .;
        KEEP(*(.noncacheable.init))
        KEEP(*(.noncacheable.init.*))
        __noncacheable_init_end__ = .;
        . = ALIGN(8);
    } > NONCACHEABLE_RAM

    __fast_ram_init_load_addr__ = etext + SIZEOF(.data) + SIZEOF(.fast) + SIZEOF(.tdata) + SIZEOF(.noncacheable.init);
    .fast_ram.init : AT(__fast_ram_init_load_addr__) {
        . = ALIGN(8);
        __fast_ram_init_start__ = .;
        KEEP(*(.fast_ram.init))
        KEEP(*(.fast_ram.init.*))
        __fast_ram_init_end__ = .;
        . = ALIGN(8);
    } > DLM

    .cpu1_slv (NOLOAD) : {
        . = ALIGN(8);
        __cpu1_slv_start__ = .;
        __heap5_cpu1_start__ = .;
        __heap5_cpu1_end__ = ORIGIN(CPU1_SLV) + LENGTH(CPU1_SLV);
        . = __heap5_cpu1_end__;
        __cpu1_slv_end__ = .;
    } > CPU1_SLV

    .bss (NOLOAD) : {
        . = ALIGN(8);
        __bss_start__ = .;
        *(.bss)
        *(.bss*)
        *(.sbss*)
        *(.scommon)
        *(.scommon*)
        *(.dynsbss*)
        *(COMMON)
        . = ALIGN(8);
        _end = .;
        __bss_end__ = .;
    } > AXI_SRAM

    /*
     * Spare AXI after .bss → heap_5. Do NOT advance '.' to AXI end: AXI and
     * NONCACHE are contiguous, so '. = ORIGIN+LENGTH' collides with NONCACHE.
     */
    __heap5_axi_tail_start__ = ALIGN(ABSOLUTE(_end), 8);
    __heap5_axi_tail_end__ = ORIGIN(AXI_SRAM) + LENGTH(AXI_SRAM);
    ASSERT(__heap5_axi_tail_start__ <= __heap5_axi_tail_end__,
           "AXI .bss overflowed into NONCACHE — shrink statics")

    /*
     * AXI_SRAM_HI: DeviceBus dedicated WAs, then leftover → heap_5.
     */
    .task_device (NOLOAD) : {
        . = ALIGN(8);
        KEEP(*(.task_device))
        KEEP(*(.task_device.*))
        KEEP(*(.framebuffer))
        KEEP(*(.framebuffer.*))
        KEEP(*(.axi_sram_hi))
        KEEP(*(.axi_sram_hi.*))
        . = ALIGN(8);
        __heap5_axi_hi_start__ = .;
    } > AXI_SRAM_HI
    __heap5_axi_hi_end__ = ORIGIN(AXI_SRAM_HI) + LENGTH(AXI_SRAM_HI);
    ASSERT(__heap5_axi_hi_start__ <= __heap5_axi_hi_end__,
           "AXI_HI DeviceBus WA overflowed - shrink HPM_DEVICE_BUS_MAX")

    /*
     * NONCACHE: USB/ETH DMA objects, then fill remainder as DMA tinyalloc pool
     * (not FreeRTOS heap — NC in heap_5 previously faulted USB).
     */
    .noncacheable (NOLOAD) : {
        . = ALIGN(8);
        KEEP(*(.noncacheable))
        KEEP(*(.noncacheable.non_init))
        KEEP(*(.noncacheable.non_init.*))
        __noncacheable_bss_start__ = .;
        KEEP(*(.noncacheable.bss))
        KEEP(*(.noncacheable.bss.*))
        __noncacheable_bss_end__ = .;
        . = ALIGN(8);
        __dma_pool_start__ = .;
        . = ORIGIN(NONCACHEABLE_RAM) + LENGTH(NONCACHEABLE_RAM);
        __dma_pool_end__ = .;
    } > NONCACHEABLE_RAM
    ASSERT(__dma_pool_start__ + 4096 <= __dma_pool_end__,
           "NONCACHE DMA pool too small")

    /* SHARE / AHB / APB leftovers → heap_5 (fill to 100%) */
    /*
     * Boot-stage breadcrumbs (hpm_boot_mark.h). SHARE_RAM survives a core
     * reset; reserved ahead of .sh_mem/heap_5 so pvPortMalloc() can never
     * overwrite it.
     */
    .boot_mark (NOLOAD) : {
        . = ALIGN(8);
        KEEP(*(.boot_mark))
        . = ALIGN(8);
    } > SHARE_RAM

    .sh_mem (NOLOAD) : {
        KEEP(*(.sh_mem))
        KEEP(*(.sh_mem.*))
        . = ALIGN(8);
        __heap5_share_start__ = .;
        . = ORIGIN(SHARE_RAM) + LENGTH(SHARE_RAM);
        __heap5_share_end__ = .;
    } > SHARE_RAM

    .ahb_sram (NOLOAD) : {
        KEEP(*(.ahb_sram))
        KEEP(*(.ahb_sram.*))
        . = ALIGN(8);
        __heap5_ahb_start__ = .;
        . = ORIGIN(AHB_SRAM) + LENGTH(AHB_SRAM);
        __heap5_ahb_end__ = .;
    } > AHB_SRAM

    .apb_sram (NOLOAD) : {
        KEEP(*(.backup_sram))
        KEEP(*(.backup_sram.*))
        . = ALIGN(8);
        __heap5_apb_start__ = .;
        . = ORIGIN(APB_SRAM) + LENGTH(APB_SRAM);
        __heap5_apb_end__ = .;
    } > APB_SRAM

    .fast_ram (NOLOAD) : {
        . = ALIGN(8);
        KEEP(*(.fast_ram))
        KEEP(*(.fast_ram.non_init))
        KEEP(*(.fast_ram.non_init.*))
        __fast_ram_bss_start__ = .;
        KEEP(*(.fast_ram.bss))
        KEEP(*(.fast_ram.bss.*))
        __fast_ram_bss_end__ = .;
        . = ALIGN(8);
    } > DLM

    /* Core APM_* thread stacks (static WA) before pool / newlib / IRQ stack */
    .task_wa (NOLOAD) : {
        . = ALIGN(8);
        KEEP(*(.task_wa))
        KEEP(*(.task_wa.*))
        . = ALIGN(8);
    } > DLM

    /* Shared thread_create pool (CAN/NET/FTP/probes) */
    .task_pool (NOLOAD) : {
        . = ALIGN(8);
        KEEP(*(.task_pool))
        KEEP(*(.task_pool.*))
        . = ALIGN(8);
    } > DLM

    .heap (NOLOAD) : {
        . = ALIGN(8);
        __heap_start__ = .;
        . += HEAP_SIZE;
        __heap_end__ = .;
    } > DLM

    .stack (NOLOAD) : {
        . = ALIGN(16);
        __stack_base__ = .;
        . += STACK_SIZE;
        . = ALIGN(16);
        PROVIDE (_stack = .);
        PROVIDE (_stack_safe = .);
    } > DLM

    /* DLM slack after IRQ stack → heap_5 (fill DLM to 100%) */
    .heap5_dlm (NOLOAD) : {
        . = ALIGN(8);
        __heap5_dlm_start__ = .;
        . = ORIGIN(DLM) + LENGTH(DLM);
        __heap5_dlm_end__ = .;
    } > DLM

    ASSERT((__heap5_dlm_start__ <= __heap5_dlm_end__),
           "DLM overflow: shrink HPM_TASK_POOL_SLOTS / WA / HEAP_SIZE")

    __noncacheable_start__ = ORIGIN(NONCACHEABLE_RAM);
    __noncacheable_end__ = ORIGIN(NONCACHEABLE_RAM) + LENGTH(NONCACHEABLE_RAM);
    __share_mem_start__ = ORIGIN(SHARE_RAM);
    __share_mem_end__ = ORIGIN(SHARE_RAM) + LENGTH(SHARE_RAM);

    __fw_size__ = SIZEOF(.start) + SIZEOF(.vectors) + SIZEOF(.rel) + SIZEOF(.text) + SIZEOF(.data) + SIZEOF(.fast) + SIZEOF(.tdata) + SIZEOF(.noncacheable.init) + SIZEOF(.fast_ram.init) + SIZEOF(.eh_frame) + SIZEOF(.eh_frame_hdr);
    __last_addr__ = __fast_ram_init_load_addr__ + SIZEOF(.fast_ram.init);
    ASSERT(((__fw_size__ <= LENGTH(FLASH)) && (__last_addr__ <= (ORIGIN(FLASH) + LENGTH(FLASH)))), "******  FAILED! FLASH does not have enough space!  ******")
}