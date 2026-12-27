# SPDX-License-Identifier: GPL-2.0-or-later
CROSS_COMPILE ?= arm-none-eabi-
BIN2C = ../../../../src/helper/bin2char.sh

erase.inc: erase.S
	$(CROSS_COMPILE)as -mcpu=cortex-m33 -mthumb -o erase.o $<
	$(CROSS_COMPILE)objcopy -O binary -j .text erase.o erase.bin
	sh $(BIN2C) < erase.bin > $@
	$(RM) erase.o erase.bin
