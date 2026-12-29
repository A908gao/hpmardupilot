/*
 * Copyright (c) 2026 HPMicro
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * Memory / stack map for siyi_v6_hpm, aligned with ArduPilot ChibiOS (H743)
 * conventions:
 *   - AP_HAL / ChibiOS stack sizes are in BYTES
 *   - FreeRTOS xTaskCreate depth is in StackType_t WORDS (4 bytes)
 *   - Convert with HPM_STACK_WORDS(bytes)
 *
 * ChibiOS H743 reference (Scheduler.h WA sizes, bytes):
 *   TIMER 1536 | RCOUT 512 | RCIN 1024 | IO 2048 | STORAGE 1024 | MONITOR 1024
 * HPM applies a small margin (see HPM_STACK_MARGIN_BYTES) for FreeRTOS TCB
 * habits and historically tighter ISR/driver nesting on this port.
 *
 * Physical regions (ChibiOS-like fill; see flash_xip_ardupilot.ld):
 *   CPU1_SLV 512KB  — heap_5
 *   AXI_SRAM 768KB  — .ardupilot/.bss + .heap_axi_tail → heap_5
 *   NONCACHE 128KB  — USB/ETH + DMA tinyalloc fill (not heap_5)
 *   AXI_HI   112KB  — DeviceBus WA + heap_5 fill
 *   DLM      256KB  — WA/pool/newlib/IRQ + heap_5 slack
 *   SHARE/AHB/APB   — heap_5 fill
 */
#pragma once

#include <stdint.h>
#include <hwdef.h>
#include "FreeRTOS.h"

#ifdef __cplusplus
extern "C" {
#endif
size_t hpm_heap5_total_bytes(void);
uint8_t hpm_heap5_is_ready(void);
void hpm_heap5_init(void);
#ifdef __cplusplus
}
#endif

#ifndef HPM_STACK_MARGIN_BYTES
/* Extra bytes on top of ChibiOS WA when converting to FreeRTOS words. */
#define HPM_STACK_MARGIN_BYTES 512U
#endif

#ifndef HPM_THREAD_EXTRA_BYTES
/* Added in Scheduler::thread_create (AP_HAL dynamic threads). */
#define HPM_THREAD_EXTRA_BYTES 512U
#endif

/* bytes → FreeRTOS stack depth in words */
#define HPM_STACK_WORDS(bytes) \
    (((uint32_t)(bytes) + (uint32_t)HPM_STACK_MARGIN_BYTES + 3U) / sizeof(StackType_t))

/*
 * ChibiOS-equivalent working-area sizes (bytes), then → words for xTaskCreate.
 * MAIN has no separate WA on ChibiOS (uses main thread); HPM uses 8KB like a
 * typical H7 main stack budget.
 */
#ifndef HPM_MAIN_STACK_BYTES
#define HPM_MAIN_STACK_BYTES       8192U
#endif
#ifndef HPM_TIMER_STACK_BYTES
#define HPM_TIMER_STACK_BYTES      3072U   /* ChibiOS 1536 × ~2 */
#endif
#ifndef HPM_RCOUT_STACK_BYTES
#define HPM_RCOUT_STACK_BYTES      1536U   /* ChibiOS 512 + margin */
#endif
#ifndef HPM_RCIN_STACK_BYTES
#define HPM_RCIN_STACK_BYTES       2048U   /* ChibiOS 1024 × 2 */
#endif
#ifndef HPM_IO_STACK_BYTES
#define HPM_IO_STACK_BYTES         4096U   /* ChibiOS 2048 × 2 */
#endif
#ifndef HPM_STORAGE_STACK_BYTES
#define HPM_STORAGE_STACK_BYTES    2048U   /* ChibiOS 1024 × 2 */
#endif
#ifndef HPM_UART_STACK_BYTES
#define HPM_UART_STACK_BYTES       4096U   /* dedicated UART pump stack */
#endif
/*
 * DeviceBus: one thread+stack per SPI/I2C bus (independent of UART/CAN/NET).
 * Keep 8KB — previously faulted when undersized.
 */
#ifndef HPM_DEVICE_STACK_BYTES
#define HPM_DEVICE_STACK_BYTES     8192U
#endif

#define HPM_MAIN_STACK_WORDS       HPM_STACK_WORDS(HPM_MAIN_STACK_BYTES)
#define HPM_TIMER_STACK_WORDS      HPM_STACK_WORDS(HPM_TIMER_STACK_BYTES)
#define HPM_RCOUT_STACK_WORDS      HPM_STACK_WORDS(HPM_RCOUT_STACK_BYTES)
#define HPM_RCIN_STACK_WORDS       HPM_STACK_WORDS(HPM_RCIN_STACK_BYTES)
#define HPM_IO_STACK_WORDS         HPM_STACK_WORDS(HPM_IO_STACK_BYTES)
#define HPM_STORAGE_STACK_WORDS    HPM_STACK_WORDS(HPM_STORAGE_STACK_BYTES)
#define HPM_UART_STACK_WORDS       HPM_STACK_WORDS(HPM_UART_STACK_BYTES)
#define HPM_DEVICE_STACK_WORDS     HPM_STACK_WORDS(HPM_DEVICE_STACK_BYTES)

/*
 * Independent protocol stacks (all run at Scheduler::COMM_PRIO so they do not
 * preempt each other; buffers/pools are also separate):
 *   UART     — APM_UART (+ per-port ring buffers)
 *   I2C/SPI  — APM_I2C:n / APM_SPI:n DeviceBus threads
 *   CAN      — apcandrvN (DRONECAN_STACK) + per-driver node pool
 *   Ethernet — network + tcpip_thread + NET_Pn (+ RX/TX rings)
 *
 * Task stacks (ChibiOS-style WA, not ucHeap):
 *   DLM .task_wa / .task_pool — core + thread_create pool
 *   AXI_HI .task_device — DeviceBus per-bus WA
 * Heap (CPU1 + AXI_tail + AXI_HI leftover) is for malloc only.
 */
#ifndef HPM_DRONECAN_STACK_BYTES
#define HPM_DRONECAN_STACK_BYTES   4096U   /* ChibiOS default without CANFD */
#endif
#ifndef HPM_NETWORK_STACK_BYTES
#define HPM_NETWORK_STACK_BYTES    4096U
#endif
#ifndef HPM_TCPIP_STACK_BYTES
#define HPM_TCPIP_STACK_BYTES      4096U
#endif
#ifndef HPM_NET_PORT_STACK_BYTES
#define HPM_NET_PORT_STACK_BYTES   2048U   /* was 1300; dedicated per NET_Pn */
#endif
#ifndef HPM_NET_PORT_RX_BYTES
#define HPM_NET_PORT_RX_BYTES      2048U
#endif
#ifndef HPM_NET_PORT_TX_BYTES
#define HPM_NET_PORT_TX_BYTES      2048U
#endif

/* DMA pool size is linker-defined (__dma_pool_end__ - __dma_pool_start__). */
#ifndef HPM_DMA_POOL_BYTES
#define HPM_DMA_POOL_BYTES         (64U * 1024U)  /* nominal; actual from LD */
#endif
/* Nominal filled heap_5 (CPU1 + AXI leftovers + SHARE/AHB/APB/DLM slack). */
#ifndef HPM_FREERTOS_HEAP_BYTES
#define HPM_FREERTOS_HEAP_BYTES    (680U * 1024U)
#endif

/* Nominal reserved stack budget (bytes of WA, excl. FreeRTOS TCB). */
#ifndef HPM_STACK_BUDGET_CORE_BYTES
#define HPM_STACK_BUDGET_CORE_BYTES \
    (HPM_MAIN_STACK_BYTES + HPM_TIMER_STACK_BYTES + HPM_RCOUT_STACK_BYTES + \
     HPM_RCIN_STACK_BYTES + HPM_UART_STACK_BYTES + HPM_IO_STACK_BYTES + \
     HPM_STORAGE_STACK_BYTES)
#endif
#ifndef HPM_STACK_BUDGET_COMM_BYTES
/* 2× DeviceBus (SPI+I2C min) + 3×CAN + NET + TCPIP + 4×NET_Pn */
#define HPM_STACK_BUDGET_COMM_BYTES \
    (2U * HPM_DEVICE_STACK_BYTES + 3U * HPM_DRONECAN_STACK_BYTES + \
     HPM_NETWORK_STACK_BYTES + HPM_TCPIP_STACK_BYTES + \
     4U * HPM_NET_PORT_STACK_BYTES)
#endif
#ifndef HPM_STACK_BUDGET_TOTAL_BYTES
#define HPM_STACK_BUDGET_TOTAL_BYTES \
    (HPM_STACK_BUDGET_CORE_BYTES + HPM_STACK_BUDGET_COMM_BYTES)
#endif
