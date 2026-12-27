/* SPDX-License-Identifier: GPL-2.0-or-later */
.syntax unified
.cpu cortex-m33
.thumb
.text
/* r0 = ROM flash API key, r1 = sector address, r2 = erase entry,
 * r3 = top of private stack, r4 = cache control register.
 * The debugger restores the saved registers, including PRIMASK. */
cpsid i
mov r7, sp
mov sp, r3
ldr r5, [r4]
movs r6, #0
str r6, [r4]
dsb sy
isb
blx r2
str r5, [r4]
dsb sy
isb
mov sp, r7
bkpt #0
