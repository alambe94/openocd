/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef OPENOCD_JTAG_DRIVERS_WCHLINK_H
#define OPENOCD_JTAG_DRIVERS_WCHLINK_H

#include <stdbool.h>
#include <stdint.h>

bool wchlink_flash_ready(uint32_t expected_chip, bool programming);

int wchlink_read_code(uint32_t address, uint8_t *out, uint32_t count);
#endif
