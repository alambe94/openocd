/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Read-only 8 KiB dual-bank blank check, after relock or before unlock.
 * a0 and a3 are the same page base. Return its erased word on success.
 * Return 3 on a dirty word. Invalid arguments never report success. */
.section .text
.global start
start:
	.option push
	.option norvc
	j scan
stop:
	ebreak
	j stop
	.option pop
scan:
	bne a0, a3, stop
	bnez a1, stop
	li t0, 0x08000000
	bltu a0, t0, stop
	li t0, 0x080f0000
	bgeu a0, t0, stop
	slli t0, a0, 19
	bnez t0, stop
	li t0, 8192
	add t0, a0, t0
	li t1, 0xe339e339
	fence
next:
	lw t2, 0(a0)
	bne t2, t1, dirty
	addi a0, a0, 4
	bne a0, t0, next
	mv a0, t1
	j stop
dirty:
	li a0, 3
	j stop
