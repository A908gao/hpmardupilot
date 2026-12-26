/*
 * Copyright (c) 2025,2026 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 */
#include <AP_HAL/AP_HAL.h>
#include <AP_HAL_HPMICRO/HAL_HPM_Class.h>
#include <AP_HAL_HPMICRO/Scheduler.h>
#include <AP_Math/div1000.h>
#include "sdcard.h"
#include <stdint.h>
#include "hpm_mchtmr_drv.h"
#include "hpm_soc.h"
#include "hpm_ppor_drv.h"
#include "riscv_core.h"
#include "hpm_csr_regs.h"
#include "hpm_boot_mark.h"

HAL_HPM hal_hpm;
const AP_HAL::HAL &hpmhal = AP_HAL::get_HAL();

/*
  Strong override of the weak freertos_exception_handler() in the FreeRTOS
  RISC-V port.  That default prints the trap registers through printf() and
  then returns to the faulting instruction: when the fault repeats (bad vector
  table, wild pointer) and the USB console has no reader, the print loop keeps
  the CPU in trap context forever (interrupts off, tick starved) and the FC
  looks dead.

  Record the trap registers in the boot-mark (SHARE_RAM survives a reset) and
  soft-reset instead, so the next boot is clean and DAP can still see what
  happened.
*/
extern "C" void freertos_exception_handler(void)
{
    hpm_boot_mark.trap_cause = read_csr(CSR_MCAUSE);
    hpm_boot_mark.trap_mepc = read_csr(CSR_MEPC);
    hpm_boot_mark.trap_mtval = read_csr(CSR_MTVAL);
    hpm_boot_mark.trap_mscratch = read_csr(CSR_MSCRATCH);
    hpm_boot_mark_flag(HPM_BOOT_FLAG_TRAP);

    ppor_sw_reset(HPM_PPOR, 10);
    for (;;) {
        ;
    }
}

namespace AP_HAL
{

void panic(const char *errormsg, ...)
{
    if (hal_hpm.console != nullptr) {
        hal_hpm.console->printf("PANIC: %s", errormsg);
        hal_hpm.console->flush();
    }
    // Cast the generic Scheduler pointer to HPMicro specific implementation
    HPMicro::Scheduler *hpm_scheduler = static_cast<HPMicro::Scheduler *>(hal_hpm.scheduler);
    if (hpm_scheduler != nullptr) {
        hpm_scheduler->osalSysLock();
    }
    while (1) {}
}

uint32_t micros()
{
    return micros64() & 0xFFFFFFFF;
}

uint32_t millis()
{
    return millis64() & 0xFFFFFFFF;
}

uint64_t micros64()
{
    return mchtmr_get_count(HPM_MCHTMR) / 24;
}

uint64_t millis64()
{
    return uint64_div1000(micros64());
}

} // namespace AP_HAL

const AP_HAL::HAL& AP_HAL::get_HAL()
{
    return hal_hpm;
}

AP_HAL::HAL& AP_HAL::get_HAL_mutable()
{
    return hal_hpm;
}