/* SPDX-License-Identifier: GPL-2.0-or-later */
/* CH32H417 dual-bank, hart zero. The host owns unlock and relock.
 * a0 = destination, a1 = length, a2 = SRAM data, a3 = authorized page.
 * No stack or static storage. Return nonzero on an invalid argument,
 * missing EOP, protection error or busy timeout. */
.section .text
.global start
start:
	.option push
	.option norvc
	j program
stop:
	ebreak
	j stop
	.option pop
program:
	li t0, 0x08002000
	bltu a3, t0, fail
	li t0, 0x080f0000
	bgeu a3, t0, fail
	slli t0, a3, 19
	bnez t0, fail
	bltu a0, a3, fail
	beqz a1, fail
	li t0, 2048
	bgtu a1, t0, fail
	or t0, a0, a1
	andi t0, t0, 1
	bnez t0, fail
	li t0, 0x20100100
	bne a2, t0, fail
	li t0, 8192
	add t0, a3, t0
	bgeu a0, t0, fail
	add a1, a0, a1
	bgtu a1, t0, fail
	li t0, 0x40022000
	lw t1, 16(t0)
	li t2, 0x8001
	bne t1, t2, fail
	lw t1, 12(t0)
	andi t1, t1, 0x33
	bnez t1, fail
next:
	lhu t1, 0(a2)
	sh t1, 0(a0)
	fence
	li t2, 0x100000
poll:
	lw t1, 12(t0)
	andi t3, t1, 0x10
	bnez t3, fail
	andi t3, t1, 3
	beqz t3, done
	addi t2, t2, -1
	bnez t2, poll
	j fail
done:
	andi t1, t1, 0x20
	beqz t1, fail
	sw t1, 12(t0)
	fence
	addi a0, a0, 2
	addi a2, a2, 2
	bne a0, a1, next
	li a0, 0
	j stop
fail:
	li a0, 1
	j stop
