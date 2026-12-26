/*
 * Copyright (c) 2025,2026 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 */
#include <AP_HAL/AP_HAL.h>
#include <AP_HAL_Empty/AP_HAL_Empty_Private.h>

#include "HAL_HPM_Class.h"
#include "Scheduler.h"
#include "SPIDevice.h"
#include "I2CDevice.h"
#include "UARTDriver.h"
#include "RCInput.h"
#include "RCOutput.h"
#include "GPIO.h"
#include "Storage.h"
#include "AnalogIn.h"
#include "Util.h"
#ifdef HAL_WITH_USB_VCP
#include "USBVCPDriver.h"
#endif
#if AP_SIM_ENABLED
#include <AP_HAL/SIMState.h>
#endif
// uart_desc[] index from hwdef HPMICRO_SERIAL order (NOT SERIALn_):
//   0:UART5/SERIAL7  1:UART0/SERIAL9  2:UART8/SERIAL1  3:UART9/SERIAL2
//   4:UART3/SERIAL3  5:UART2/SERIAL4  6:UART6/SERIAL5  7:UART1/SERIAL6
static HPMicro::UARTDriver serial1Driver(2); // TELEM1  UART8
static HPMicro::UARTDriver serial2Driver(3); // TELEM2  UART9
static HPMicro::UARTDriver serial3Driver(4); // GPS1    UART3
static HPMicro::UARTDriver serial4Driver(5); // GPS2    UART2
static HPMicro::UARTDriver serial5Driver(6); // TELEM3  UART6
static HPMicro::UARTDriver serial6Driver(7); // EXT2    UART1
static HPMicro::UARTDriver serial7Driver(0); // RC/IO   UART5
#if HAL_WITH_IO_MCU
#include <AP_IOMCU/AP_IOMCU.h>
#include <new>
/*
 * AP_IOMCU derives from AP_ESC_Telem_Backend, whose constructor panics when
 * AP_ESC_Telem::_singleton is still null. Copter/AP_Vehicle constructs
 * esc_telem later in .init_array, and this HAL translation unit currently
 * runs first, so iomcu must be constructed after those vehicle objects.
 * Other TUs still link against the global `iomcu` symbol.
 */
extern "C" {
alignas(AP_IOMCU) unsigned char iomcu[sizeof(AP_IOMCU)];
void hpm_construct_iomcu(void)
{
    new (iomcu) AP_IOMCU(serial7Driver);
    *((volatile uint32_t *)0x0117C004u) = 210u;
}
}
#endif
static Empty::UARTDriver serial8Driver;
// UART0 debug (uart_desc[1]) — SERIAL9 when USB owns SERIAL0
static HPMicro::UARTDriver uart0Driver(1);
#ifdef HAL_WITH_USB_VCP
// USB CDC is SERIAL0 + console (same pattern as ChibiOS boards).
static HPMicro::USBVCPDriver VCPConsoleDriver(0);
#else
static HPMicro::UARTDriver serialConsoleDriver(1, 115200, true);
#endif
static Empty::UARTDriver serial9Driver;
#if HAL_WITH_DSP
static Empty::DSP dspDriver;
#endif

static HPMicro::I2CDeviceManager i2cDeviceManager;
static HPMicro::SPIDeviceManager spiDeviceManager;
#ifndef HAL_DISABLE_ADC_DRIVER
static HPMicro::AnalogIn analogIn;
#else
static Empty::AnalogIn analogIn;
#endif
#ifdef HAL_USE_EMPTY_STORAGE
static Empty::Storage storageDriver;
#else
static HPMicro::Storage storageDriver;
#endif
static HPMicro::GPIO gpioDriver;
#if AP_SIM_ENABLED
static Empty::RCOutput rcoutDriver;
#else
static HPMicro::RCOutput rcoutDriver;
#endif
static HPMicro::RCInput rcinDriver;
static HPMicro::Scheduler schedulerInstance;
static HPMicro::Util utilInstance;
static Empty::OpticalFlow opticalFlowDriver;
static Empty::Flash flashDriver;

#if AP_SIM_ENABLED
static AP_HAL::SIMState xsimstate;
#endif

#include "MemMap.h"

/* NONCACHE remainder after USB/ETH BSS — filled by linker (.noncacheable). */
extern "C" {
extern uint8_t __dma_pool_start__[];
extern uint8_t __dma_pool_end__[];
}

static const AP_HAL::HAL& hpmhal = AP_HAL::get_HAL();

extern "C" {
    void __wrap_printf(const char *fmt, ...)
    {
    va_list arg;
    va_start(arg, fmt);
    hpmhal.console->printf(fmt, arg);
    va_end(arg);
    }
}

static HPMicro::CANIface* canDrivers[HAL_NUM_CAN_IFACES];

HAL_HPM::HAL_HPM() :
    AP_HAL::HAL(
#ifdef HAL_WITH_USB_VCP
        &VCPConsoleDriver, // SERIAL0 / USB MAVLink
#else
        &uart0Driver,      // SERIAL0 / UART0
#endif
        &serial1Driver, //Telem 1
        &serial2Driver, //Telem 2
        &serial3Driver, //GPS 1
        &serial4Driver, //GPS 2
        &serial5Driver, //Extra 1
        &serial6Driver, //Extra 2
        &serial7Driver, //Extra 3
        &serial8Driver, //Extra 4
#ifdef HAL_WITH_USB_VCP
        &uart0Driver,   // Extra 5 / UART0 debug when USB owns SERIAL0
#else
        &serial9Driver, //Extra 5
#endif
        &i2cDeviceManager,
        &spiDeviceManager,
        nullptr,
        &analogIn,
        &storageDriver,
#ifdef HAL_WITH_USB_VCP
        &VCPConsoleDriver, // console == SERIAL0
#else
        &serialConsoleDriver,
#endif
        &gpioDriver,
        &rcinDriver,
        &rcoutDriver,
        &schedulerInstance,
        &utilInstance,
        &opticalFlowDriver,
        &flashDriver,
#if AP_SIM_ENABLED
        &xsimstate,
#endif
#if HAL_WITH_DSP
        &dspDriver,
#endif
        (AP_HAL::CANIface**)canDrivers
    )
{
    for (uint8_t i = 0; i < HAL_NUM_CAN_IFACES; i++) {
        canDrivers[i] = nullptr;
    }
}

void HAL_HPM::run(int argc, char * const argv[], Callbacks* callbacks) const
{
    ((HPMicro::Scheduler *)scheduler)->set_callbacks(callbacks);
    const size_t dma_pool_sz = (size_t)(__dma_pool_end__ - __dma_pool_start__);
    utilInstance.malloc_type_init(__dma_pool_start__, dma_pool_sz);
    scheduler->init();
}

void AP_HAL::init()
{
}

