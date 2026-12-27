// SPDX-License-Identifier: GPL-2.0-or-later
/* CH582M CodeFlash worker. RAM only, no library or global data references.
 * a0 = operation, a1 = offset, a2 = byte count, a3 = payload in SRAM.
 * Returns status in a0 and a verification CRC in a1. */
#include <stdint.h>

#define R8(a) (*(volatile uint8_t *)(a))
#define BUS R8(0x40001806)
#define IO R8(0x40001804)
#define FIFO (*(volatile uint32_t *)0x40001800)
#define ROM R8(0x40001044)
#define CODE_LIMIT 0x70000u
#define DATA_START 0xf0000u

__asm__(".section .entry,\"ax\"\n"
	".option push\n.option norvc\n"
	".global start\nstart: jal ra, worker\n"
	"ebreak\nj .\n.option pop\n.previous\n");

static void configure(uint32_t bits)
{
	__asm__ volatile (
		"sb %1, 0(%0)\n"
		"sb %2, 0(%0)\n"
		"sb %3, 4(%0)\n"
		"sb zero, 0(%0)"
		: : "r"(0x40001040), "r"(0x57), "r"(0xa8), "r"(bits) : "memory");
}

static int idle(void)
{
	for (unsigned int n = 0; n < 65536; n++) {
		if (!(BUS & 0x80))
			return 1;
	}
	return 0;
}

static int issue(uint8_t op)
{
	if (!idle())
		return 0;
	BUS = 0;
	BUS = 5;
	__asm__ volatile ("nop\nnop" ::: "memory");
	IO = op;
	return idle();
}

static int address(uint8_t op, uint32_t offset)
{
	if (!issue(op))
		return 0;
	for (int shift = 16; shift >= 0; shift -= 8) {
		IO = offset >> shift;
		if (!idle())
			return 0;
	}
	return 1;
}

static int ready(void)
{
	for (unsigned int n = 0; n < 0x80000; n++) {
		if (!issue(5))
			break;
		(void)IO;
		if (!idle())
			break;
		if (!(IO & 1))
			return idle();
	}
	return 0;
}

static uint32_t update_crc(uint32_t crc, uint8_t value)
{
	crc ^= value;
	for (int i = 0; i < 8; i++)
		crc = (crc >> 1) ^ (0xedb88320u & -(crc & 1));
	return crc;
}

struct reply {
	uint32_t status;
	uint32_t crc;
};

struct reply worker(uint32_t op, uint32_t offset, uint32_t len, const uint32_t *buf)
{
	struct reply result = {1, 0};
	/* Limit each image to its requested operation and the read-only
	 * checks used in that operation. Keep CRC code out of flash writes. */
	if (WORKER_OP == 0 ? op > 1 : (op != WORKER_OP && op != 4))
		return result;
	uint8_t saved = ROM;
	if (R8(0x40001041) != 0x82 || (saved & 0xf0))
		return result;
	uint32_t crc = ~0u;
	if (op == 0) {
		for (uintptr_t i = 0; i < CODE_LIMIT; i++)
			crc = update_crc(crc, R8(i));
		return (struct reply){0, ~crc};
	}

	if (op > 4 || (op >= 2 && (offset < 4096 || offset >= CODE_LIMIT)))
		return result;
	if ((op == 2 || op == 4) && ((offset & 4095) || len != 4096))
		return result;
	/* Check every word in the selected sector before any write enables.
	 * The host checks both edges and each programmed page via DMI. */
	if (op == 4) {
		for (uintptr_t i = offset; i < offset + len; i += 4) {
			if (*(volatile uint32_t *)i != 0xf3f9bda9u)
				return (struct reply){3, 0};
		}
		return (struct reply){0, 0};
	}
	if (op == 3 && (!len || (len | offset) & 3 || len > 256 - (offset & 255)
			|| (uintptr_t)buf != 0x200053c0))
		return result;

	/* CH583DS1, R8_GLOB_ROM_CFG: clearing RB_ROM_DATA_WE protects
	 * all regions. Enable it with RB_ROM_CODE_WE only after checking
	 * the CodeFlash bounds above. DataFlash only uses the read opcode. */
	uint8_t mode = op == 1 ? 0x20 : 0xe0;
	configure(saved | mode);
	if ((ROM & 0xf0) != mode)
		goto out;
	BUS = 4;
	if (!issue(0xff))
		goto out;
	if (op == 1) {
		if (!address(0x0b, DATA_START))
			goto out;
		for (int i = 0; i < 2; i++) {
			IO = 0;
			if (!idle())
				goto out;
		}
		for (unsigned int i = 0; i < 32768; i++) {
			if (!idle())
				goto out;
			crc = update_crc(crc, IO);
		}
		if (!idle())
			goto out;
		result.crc = ~crc;
	} else {
		if (!issue(6) || !address(op == 2 ? 0x20 : 2, offset))
			goto out;
		if (op == 3) {
			for (unsigned int i = 0; i < len / 4; i++) {
				FIFO = buf[i];
				for (unsigned int j = 0; j < 4; j++) {
					if (!idle())
						goto out;
					BUS = 0x15;
				}
			}
		}
		if (!ready())
			goto out;
	}
	result.status = 0;
out:
	BUS = 0;
	configure(saved);
	__asm__ volatile ("fence\nfence.i" ::: "memory");
	if ((ROM ^ saved) & 0xf0)
		result.status = 2;
	return result;
}
