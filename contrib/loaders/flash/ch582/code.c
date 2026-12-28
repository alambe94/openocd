// SPDX-License-Identifier: GPL-2.0-or-later
/* CH582M CodeFlash worker. RAM only, no library or global data references.
 * a0 = operation, a1 = offset, a2 = byte count, a3 = payload in SRAM.
 * Returns status in a0 and a verification CRC in a1.
 *
 * The erase and write images serve many sectors in one run. The debug
 * module maps DATA0 and DATA1 into the core's address space. The host
 * sends words through DATA0 and the worker puts the empty marker back
 * after taking each one. For these images a1 is that marker, a value the
 * host never sends. DATA1 returns a counted answer for every sector. */
#include <stdint.h>

#define R8(a) (*(volatile uint8_t *)(a))
#define BUS R8(0x40001806)
#define IO R8(0x40001804)
#define FIFO (*(volatile uint32_t *)0x40001800)
#define ROM R8(0x40001044)
#define CODE_LIMIT 0x70000u
#define DATA_START 0xf0000u
#define SECTOR 4096u
#define PAGE 256u
#define BUFFER 0x20005600u
#define LINK_IN (*(volatile uint32_t *)0xe0000380)
#define LINK_OUT (*(volatile uint32_t *)0xe0000384)
#define LINK_ANSWER 0x57430000u
#define LINK_END 0xffffffffu
#define WATCHDOG_COUNT R8(0x40001043)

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

static struct reply operate(uint32_t op, uint32_t offset, uint32_t len, const uint32_t *buf)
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
		if (offset > CODE_LIMIT || len > CODE_LIMIT - offset)
			return result;
		for (uintptr_t i = offset; i < offset + len; i++)
			crc = update_crc(crc, R8(i));
		return (struct reply){0, ~crc};
	}

	if (op > 4 || (op >= 2 && offset >= CODE_LIMIT))
		return result;
	if ((op == 2 || op == 4) && (offset % SECTOR || len != SECTOR))
		return result;
	/* Check every word in the selected sector before any write enables. */
	if (op == 4) {
		for (uintptr_t i = offset; i < offset + len; i += 4) {
			if (*(volatile uint32_t *)i != 0xf3f9bda9u)
				return (struct reply){3, 0};
		}
		return (struct reply){0, 0};
	}
	if (op == 3 && (!len || (len | offset) & 3 || len > PAGE - offset % PAGE
			|| (uintptr_t)buf - BUFFER > SECTOR - len))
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

#if WORKER_OP == 0
struct reply worker(uint32_t op, uint32_t offset, uint32_t len, const uint32_t *buf)
{
	return operate(op, offset, len, buf);
}
#else
/* Give up when the host stops sending: after 16 seconds at the 6.4 MHz reset
 * clock, or about one second at 80 MHz. An application may have left the
 * watchdog running, so keep it from expiring meanwhile. */
static int take(uint32_t empty, uint32_t *word)
{
	for (unsigned int n = 0; n < 0x800000; n++) {
		uint32_t value = LINK_IN;
		if (value != empty) {
			LINK_IN = empty;
			*word = value;
			return 1;
		}
		WATCHDOG_COUNT = 0;
	}
	return 0;
}

#if WORKER_OP == 2
/* One request is a sector offset and its complement. */
static uint32_t serve(uint32_t empty, uint32_t offset, uint32_t *buf)
{
	uint32_t check;
	if (!take(empty, &check))
		return 5;
	if (check != ~offset)
		return 6;
	uint32_t status = operate(2, offset, SECTOR, buf).status;
	return status ? status : operate(4, offset, SECTOR, buf).status;
}
#else
static uint32_t word_crc(uint32_t crc, uint32_t word)
{
	for (int i = 0; i < 32; i += 8)
		crc = update_crc(crc, word >> i);
	return crc;
}

/* One request is an offset, a byte count, the data and both halves of a CRC32
 * over all of them. Nothing is written unless the CRC matches and the sector
 * is blank. */
static uint32_t serve(uint32_t empty, uint32_t offset, uint32_t *buf)
{
	uint32_t len, low, high;
	if (!take(empty, &len))
		return 5;
	if (!len || (offset | len) & 3 || len > SECTOR - offset % SECTOR)
		return 6;
	uint32_t crc = word_crc(word_crc(~0u, offset), len);
	for (uint32_t i = 0; i < len / 4; i++) {
		if (!take(empty, &buf[i]))
			return 5;
		crc = word_crc(crc, buf[i]);
	}
	if (!take(empty, &low) || !take(empty, &high))
		return 5;
	if (~crc != (low | high << 16))
		return 6;

	uint32_t status = operate(4, offset - offset % SECTOR, SECTOR, buf).status;
	for (uint32_t i = 0; !status && i < len;) {
		uint32_t n = PAGE - (offset + i) % PAGE;
		if (n > len - i)
			n = len - i;
		status = operate(3, offset + i, n, buf + i / 4).status;
		WATCHDOG_COUNT = 0;
		i += n;
	}
	for (uint32_t i = 0; !status && i < len; i += 4) {
		if (*(volatile uint32_t *)(uintptr_t)(offset + i) != buf[i / 4])
			status = 7;
	}
	return status;
}
#endif

struct reply worker(uint32_t op, uint32_t empty, uint32_t len, uint32_t *buf)
{
	(void)len;
	uint32_t answer = LINK_ANSWER;
	uint32_t status = op != WORKER_OP;
	LINK_IN = empty;
	while (!status) {
		uint32_t offset;
		LINK_OUT = answer;
		status = take(empty, &offset) ? 0 : 5;
		if (!status && offset == LINK_END)
			break;
		if (!status)
			status = serve(empty, offset, buf);
		answer += 0x100;
	}
	if (status)
		LINK_OUT = answer | status;
	return (struct reply){status, 0};
}
#endif
