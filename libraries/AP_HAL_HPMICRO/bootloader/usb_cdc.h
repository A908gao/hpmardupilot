#pragma once

#include <stdint.h>
#include <stdbool.h>

void bl_usb_init(void);
void bl_usb_stop(void);
int bl_usb_read(void);
bool bl_usb_write(const uint8_t *data, uint32_t len);
bool bl_usb_configured(void);
const volatile uint32_t *bl_usb_trace(void);
