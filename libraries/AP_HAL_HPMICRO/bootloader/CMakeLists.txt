# Copyright (c) 2026 HPMicro
# SPDX-License-Identifier: BSD-3-Clause

cmake_minimum_required(VERSION 3.13)

# The SDK defaults to a RAM build, which leaves out the NOR config block and the
# boot header. The boot ROM cannot start the bootloader from flash without them.
set(HPM_BUILD_TYPE flash_xip)
set(CMAKE_BUILD_TYPE release)

set(CONFIG_CHERRYUSB 1)
set(CONFIG_USB_DEVICE 1)
set(CONFIG_USB_DEVICE_CDC_ACM 1)
set(CUSTOM_GCC_LINKER_FILE ${CMAKE_CURRENT_SOURCE_DIR}/flash_xip_bootloader.ld)

find_package(hpm-sdk REQUIRED HINTS $ENV{HPM_SDK_BASE})
project(siyi_v6_hpm_bootloader)

sdk_inc(.)
sdk_compile_definitions(-DCONFIG_USB_DBG_LEVEL=0)
sdk_app_src(main.c)
sdk_app_src(usb_cdc.c)
