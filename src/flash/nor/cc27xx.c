// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (C) 2025 Texas Instruments Incorporated - https://www.ti.com/
//
// CC27xx debug support, adapted from TI OpenOCD ti-v1.5.0.75
// (cc27xx.c, cc_lpf3_base.c and cc_lpf3_flash.c). The bank map uses
// CFG-AP only. Use the ROM command port for reset and MAIN programming.
// Erase one explicitly requested application sector through the ROM API.

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "imp.h"
#include <helper/time_support.h>
#include <helper/crc32.h>
#include <target/arm_adi_v5.h>
#include <target/cortex_m.h>
#include <target/algorithm.h>
#include <target/armv7m.h>
#include <target/image.h>

#define CC27XX_MAIN 0x00000000
#define CC27XX_CCFG 0x4e020000
#define CC27XX_SCFG 0x4e040000

#define CFG_AP 1
#define CFG_DEVICE_ID 0x00
#define CFG_PART_ID 0x04
#define CFG_DEVICE_STATUS 0x0c
#define BOOT_SACI 0x20
#define BOOT_LOADER_WAIT 0x81
#define BOOT_APP_WAIT 0xc1

#define SEC_AP 2
#define SEC_TXD 0x00
#define SEC_TXCTL 0x04
#define SEC_RXD 0x08
#define SEC_RXCTL 0x0c
#define RX_FULL BIT(0)
#define TX_FULL BIT(0)
#define TX_START BIT(1)
#define EXIT_HALT 0x07
#define EXIT_RUN 0x15
#define PROG_MAIN 0x0f
#define VERIFY_MAIN 0x10
#define VERIFY_BLANK BIT(31)
#define FLASH_API_KEY 0xb7e3a08f
#define CC2745R10_PART 0x80e8af23
#define MAIN_SECTOR_SIZE 2048
/* Limit this initial implementation to the application region. */
#define MAIN_PROGRAM_END 0xe6000

struct cc27xx_part {
	const char *name;
	uint32_t device_id;
	uint32_t part_id;
	unsigned int flash_kib;
	unsigned int ram_kib;
};

static const struct cc27xx_part cc27xx_parts[] = {
	{"CC2745R10E0WRHARQ1", 0xBB9802F, CC2745R10_PART, 1024, 162},
	{"CC2745P10E0WRHARQ1", 0xBB9802F, 0x80DEAF23, 1024, 162},
	{"CC2745R74E0WRHARQ1", 0xBB9802F, 0x8087AF23, 768, 128},
	{"CC2755R105E0WRHAR",  0xBB9802F, 0x809D6301, 1024, 162},
	{"CC2755R105E0YCJR",   0xBB9802F, 0x80316301, 1024, 162},
	{"CC2755P105E0WRHAR",  0xBB9802F, 0x80E66301, 1024, 162},
	{"CC2755R74E0YCJR",    0xBB9802F, 0x802F6301, 864,  128},
	{"CC2765R10E0WRTQRQ1", 0xBB9802F, 0x803716d6, 1024, 162},
	{"CC2755P207E0WRHAR",  0xBBC502F, 0x806E9D4A, 2048, 288},
	{"CC2755P207E0RSLR",   0xBBC502F, 0x80CA9D4A, 2048, 288},
	{"CC2755R207E0YCJR",   0xBBC502F, 0x80089D4A, 2048, 288},
	{"CC2755P156E0RSLR",   0xBBC502F, 0x805A9D4A, 1572, 256},
	{"CC2755R207E0RSLR",   0xBBC502F, 0x80E09D4A, 2048, 288},
	{"CC2755R207E0WRHAR",  0xBBC502F, 0x804B9D4A, 2048, 288},
	{"CC2765R20E0WRTQRQ1", 0xBBC502F, 0x806CFD86, 2048, 288},
};

struct cc27xx_bank {
	const struct cc27xx_part *part;
	uint8_t sequence;
};

FLASH_BANK_COMMAND_HANDLER(cc27xx_flash_bank_command)
{
	if (CMD_ARGC < 6 || (bank->base != CC27XX_MAIN && bank->base != CC27XX_CCFG &&
			bank->base != CC27XX_SCFG))
		return ERROR_COMMAND_SYNTAX_ERROR;
	if (strcmp(target_type_name(bank->target), "cortex_m"))
		return ERROR_TARGET_INVALID;
	bank->driver_priv = calloc(1, sizeof(struct cc27xx_bank));
	return bank->driver_priv ? ERROR_OK : ERROR_FAIL;
}

static int cc27xx_ap_transfer(struct flash_bank *bank, unsigned int ap_num,
		unsigned int reg, bool write, uint32_t *value)
{
	struct adiv5_dap *dap = target_to_cm(bank->target)->armv7m.arm.dap;
	if (!dap)
		return ERROR_TARGET_INVALID;

	struct adiv5_ap *ap = dap_get_ap(dap, ap_num);
	if (!ap)
		return ERROR_FAIL;

	int ret = write ? dap_queue_ap_write(ap, reg, *value) : dap_queue_ap_read(ap, reg, value);
	if (ret == ERROR_OK)
		ret = dap_run(dap);
	dap_put_ap(ap);
	return ret;
}

static int cc27xx_probe(struct flash_bank *bank)
{
	struct cc27xx_bank *priv = bank->driver_priv;
	if (priv->part)
		return ERROR_OK;

	uint32_t did, pid;
	int ret = cc27xx_ap_transfer(bank, CFG_AP, CFG_DEVICE_ID, false, &did);
	if (ret != ERROR_OK)
		return ret;
	ret = cc27xx_ap_transfer(bank, CFG_AP, CFG_PART_ID, false, &pid);
	if (ret != ERROR_OK)
		return ret;

	const struct cc27xx_part *part = NULL;
	for (size_t i = 0; i < ARRAY_SIZE(cc27xx_parts); ++i) {
		if (cc27xx_parts[i].device_id == (did & 0x0fffffff) &&
				cc27xx_parts[i].part_id == pid) {
			part = &cc27xx_parts[i];
			break;
		}
	}
	if (!part) {
		LOG_ERROR("Unrecognized CC27xx device 0x%08" PRIx32 ", part 0x%08" PRIx32, did, pid);
		return ERROR_FLASH_BANK_NOT_PROBED;
	}

	unsigned int sector_size = bank->base == CC27XX_SCFG ? 1024 : MAIN_SECTOR_SIZE;
	bank->size = bank->base == CC27XX_MAIN ? part->flash_kib * 1024 : sector_size;
	/* The last 96 KiB of the x10 part are reserved for HSM firmware.
	 * In particular, a whole-bank read must stop before 0xe8000. */
	if (bank->base == CC27XX_MAIN && part->flash_kib == 1024)
		bank->size = 0xe8000;
	bank->num_sectors = bank->size / sector_size;
	bank->sectors = alloc_block_array(0, sector_size, bank->num_sectors);
	if (!bank->sectors)
		return ERROR_FAIL;
	priv->part = part;
	LOG_INFO("Device: %s, flash: %u KiB, SRAM: %u KiB",
			part->name, part->flash_kib, part->ram_kib);
	return ERROR_OK;
}

static int cc27xx_info(struct flash_bank *bank, struct command_invocation *cmd)
{
	int ret = cc27xx_probe(bank);
	if (ret != ERROR_OK)
		return ret;
	struct cc27xx_bank *priv = bank->driver_priv;
	command_print(cmd, "%s, %u KiB flash, %u KiB SRAM",
			priv->part->name, priv->part->flash_kib, priv->part->ram_kib);
	return ERROR_OK;
}

static int cc27xx_boot_status(struct flash_bank *bank, uint32_t *status)
{
	uint32_t value;
	int ret = cc27xx_ap_transfer(bank, CFG_AP, CFG_DEVICE_STATUS, false, &value);
	if (ret == ERROR_OK)
		*status = (value >> 8) & 0xff;
	return ret;
}

static int cc27xx_wait_tx(struct flash_bank *bank)
{
	int64_t deadline = timeval_ms() + 1000;
	do {
		uint32_t ctl;
		int ret = cc27xx_ap_transfer(bank, SEC_AP, SEC_TXCTL, false, &ctl);
		if (ret != ERROR_OK)
			return ret;
		if (!(ctl & TX_FULL))
			return ERROR_OK;
		alive_sleep(1);
	} while (timeval_ms() < deadline);
	LOG_ERROR("CC27xx timed out waiting for the ROM command port");
	return ERROR_TIMEOUT_REACHED;
}

/* The command ID and sequence occupy the low two bytes. Both commands
 * require a successful response with zero additional words. */
static int cc27xx_response(struct flash_bank *bank, uint32_t command)
{
	int64_t deadline = timeval_ms() + 3000;
	do {
		uint32_t ctl;
		int ret = cc27xx_ap_transfer(bank, SEC_AP, SEC_RXCTL, false, &ctl);
		if (ret != ERROR_OK)
			return ret;
		if (ctl & RX_FULL) {
			uint32_t response;
			ret = cc27xx_ap_transfer(bank, SEC_AP, SEC_RXD, false, &response);
			if (ret != ERROR_OK)
				return ret;
			if (response == (command & 0xffff))
				return ERROR_OK;
			LOG_ERROR("CC27xx ROM command 0x%04" PRIx32 " returned 0x%08" PRIx32,
					command & 0xffff, response);
			return ERROR_FLASH_OPERATION_FAILED;
		}
		alive_sleep(1);
	} while (timeval_ms() < deadline);
	LOG_ERROR("CC27xx timed out waiting for the ROM response");
	return ERROR_TIMEOUT_REACHED;
}

static int cc27xx_tx_word(struct flash_bank *bank, uint32_t value)
{
	int ret = cc27xx_wait_tx(bank);
	if (ret != ERROR_OK)
		return ret;
	return cc27xx_ap_transfer(bank, SEC_AP, SEC_TXD, true, &value);
}

/* Mark only the header as a command. Never retry a partially sent request. */
static int cc27xx_main_command(struct flash_bank *bank, uint32_t command,
		const uint32_t *args, size_t nargs, const uint8_t *data)
{
	struct cc27xx_bank *priv = bank->driver_priv;
	priv->sequence++;
	command |= (uint32_t)priv->sequence << 8;
	uint32_t ctl = TX_START;
	int ret = cc27xx_wait_tx(bank);
	if (ret == ERROR_OK)
		ret = cc27xx_ap_transfer(bank, SEC_AP, SEC_TXCTL, true, &ctl);
	if (ret == ERROR_OK)
		ret = cc27xx_ap_transfer(bank, SEC_AP, SEC_TXD, true, &command);
	if (ret == ERROR_OK)
		ret = cc27xx_wait_tx(bank);
	ctl = 0;
	if (ret == ERROR_OK)
		ret = cc27xx_ap_transfer(bank, SEC_AP, SEC_TXCTL, true, &ctl);
	for (size_t i = 0; i < nargs && ret == ERROR_OK; i++)
		ret = cc27xx_tx_word(bank, args[i]);
	if (data) {
		for (size_t i = 0; i < MAIN_SECTOR_SIZE && ret == ERROR_OK; i += 4)
			ret = cc27xx_tx_word(bank, le_to_h_u32(data + i));
	}
	if (ret != ERROR_OK)
		return ret;
	return cc27xx_response(bank, command);
}

static int cc27xx_check_blank(struct flash_bank *bank, uint32_t offset)
{
	if (bank->base != CC27XX_MAIN || offset % MAIN_SECTOR_SIZE ||
			offset >= MAIN_PROGRAM_END) {
		LOG_ERROR("CC27xx requires an aligned application MAIN sector below 0xe6000");
		return ERROR_FLASH_DST_OUT_OF_BANK;
	}
	int ret = cc27xx_probe(bank);
	if (ret != ERROR_OK)
		return ret;
	struct cc27xx_bank *priv = bank->driver_priv;
	if (priv->part->part_id != CC2745R10_PART)
		return ERROR_FLASH_OPER_UNSUPPORTED;

	uint32_t status;
	ret = cc27xx_boot_status(bank, &status);
	if (ret != ERROR_OK)
		return ret;
	if (status != BOOT_SACI) {
		LOG_ERROR("CC27xx MAIN operation requires reset init");
		return ERROR_FLASH_OPERATION_FAILED;
	}
	const uint32_t args[] = {offset, MAIN_SECTOR_SIZE, 0};
	return cc27xx_main_command(bank, VERIFY_MAIN | VERIFY_BLANK, args, ARRAY_SIZE(args), NULL);
}

static int cc27xx_write(struct flash_bank *bank, const uint8_t *data,
		uint32_t offset, uint32_t count)
{
	if (count != MAIN_SECTOR_SIZE || !data) {
		LOG_ERROR("CC27xx accepts exactly one 2048-byte MAIN sector per write");
		return ERROR_FLASH_OPER_UNSUPPORTED;
	}
	int ret = cc27xx_check_blank(bank, offset);
	if (ret != ERROR_OK)
		return ret;
	bank->sectors[offset / MAIN_SECTOR_SIZE].is_erased = -1;
	const uint32_t args[] = {FLASH_API_KEY, offset};
	ret = cc27xx_main_command(bank, PROG_MAIN, args, ARRAY_SIZE(args), data);
	if (ret != ERROR_OK)
		return ret;
	uint32_t crc = ~crc32_le(CRC32_POLY_LE, UINT32_MAX, data, count);
	const uint32_t verify[] = {offset, count, crc};
	return cc27xx_main_command(bank, VERIFY_MAIN, verify, ARRAY_SIZE(verify), NULL);
}

#define CC27XX_ROM_ERASE_SLOT 0x0f000058
#define CC27XX_VIMS_WEPRA 0x40024410
#define CC27XX_VIMS_WEPRB0 0x40024414
#define CC27XX_VIMS_WEPRB1 0x40024418
#define CC27XX_VIMS_CCHCTL 0x40024424
#define CC27XX_WORK_SIZE 4096
#define CC27XX_SRAM 0x20000000
#define CC27XX_SRAM_END 0x20028800

static const uint8_t erase_code[] = {
#include "../../../contrib/loaders/flash/cc27xx/erase.inc"
};

/* A clear bit in VIMS denies writes. The first 32 sectors each have a
 * dedicated bit. Subsequent sectors are grouped in sets of eight. */
static int cc27xx_write_allowed(struct target *target, unsigned int sector)
{
	uint32_t address, flags;
	unsigned int bit;
	if (sector < 32) {
		address = CC27XX_VIMS_WEPRA;
		bit = sector;
	} else {
		address = sector < 256 ? CC27XX_VIMS_WEPRB0 : CC27XX_VIMS_WEPRB1;
		bit = sector / 8 % 32;
	}
	int ret = target_read_u32(target, address, &flags);
	if (ret != ERROR_OK)
		return ret;
	if (!(flags & BIT(bit))) {
		LOG_ERROR("CC2745R10 sector %u is write protected", sector);
		return ERROR_FLASH_OPERATION_FAILED;
	}
	return ERROR_OK;
}

static int cc27xx_run_erase(struct target *target, struct working_area *area,
		uint32_t entry, uint32_t offset)
{
	uint8_t readback[sizeof(erase_code)];
	int ret = target_write_buffer(target, area->address, sizeof(erase_code), erase_code);
	if (ret != ERROR_OK)
		return ret;
	ret = target_read_buffer(target, area->address, sizeof(readback), readback);
	if (ret != ERROR_OK)
		return ret;
	if (memcmp(readback, erase_code, sizeof(readback)))
		return ERROR_FLASH_OPERATION_FAILED;

	struct armv7m_algorithm algo = {
		.common_magic = ARMV7M_COMMON_MAGIC,
		.core_mode = ARM_MODE_THREAD,
	};
	const char *const names[] = { "r0", "r1", "r2", "r3", "r4" };
	const uint32_t args[] = { FLASH_API_KEY, offset, entry,
		(uint32_t)area->address + CC27XX_WORK_SIZE, CC27XX_VIMS_CCHCTL };
	struct reg_param regs[ARRAY_SIZE(args)];
	for (unsigned int i = 0; i < ARRAY_SIZE(regs); i++) {
		init_reg_param(&regs[i], names[i], 32, i ? PARAM_OUT : PARAM_IN_OUT);
		buf_set_u32(regs[i].value, 0, 32, args[i]);
	}
	ret = target_run_algorithm(target, 0, NULL, ARRAY_SIZE(regs), regs, area->address,
			area->address + sizeof(erase_code) - 2, 5000, &algo);
	uint32_t status = buf_get_u32(regs[0].value, 0, 32);
	for (unsigned int i = 0; i < ARRAY_SIZE(regs); i++)
		destroy_reg_param(&regs[i]);
	if (ret != ERROR_OK) {
		LOG_ERROR("CC2745R10 erase interrupted. Reset and read back before continuing");
		return ret;
	}
	if (status) {
		LOG_ERROR("CC2745R10 ROM erase returned 0x%08" PRIx32, status);
		return ERROR_FLASH_OPERATION_FAILED;
	}
	return ERROR_OK;
}

static int cc27xx_erase_sector(struct flash_bank *bank, unsigned int sector)
{
	struct target *target = bank->target;
	struct cc27xx_bank *priv = bank->driver_priv;
	if (bank->base != CC27XX_MAIN || !priv->part || priv->part->part_id != CC2745R10_PART ||
			sector >= MAIN_PROGRAM_END / MAIN_SECTOR_SIZE)
		return ERROR_FLASH_OPER_UNSUPPORTED;
	if (target->state != TARGET_HALTED)
		return ERROR_TARGET_NOT_HALTED;
	uint32_t status;
	int ret = cc27xx_boot_status(bank, &status);
	if (ret != ERROR_OK)
		return ret;
	if (status != BOOT_LOADER_WAIT && status != BOOT_APP_WAIT) {
		LOG_ERROR("CC2745R10 erase requires reset halt at the ROM debug wait");
		return ERROR_FLASH_OPERATION_FAILED;
	}
	ret = cc27xx_write_allowed(target, sector);
	if (ret != ERROR_OK)
		return ret;
	uint32_t entry;
	ret = target_read_u32(target, CC27XX_ROM_ERASE_SLOT, &entry);
	if (ret != ERROR_OK)
		return ret;
	if (!(entry & 1) || entry < 0x0f000001 || entry >= 0x0f100000) {
		LOG_ERROR("Invalid CC2745R10 ROM erase entry");
		return ERROR_FLASH_OPERATION_FAILED;
	}

	if (!target->backup_working_area)
		return ERROR_TARGET_RESOURCE_NOT_AVAILABLE;
	struct working_area *area;
	ret = target_alloc_working_area(target, CC27XX_WORK_SIZE, &area);
	if (ret != ERROR_OK)
		return ret;
	uint32_t offset = sector * MAIN_SECTOR_SIZE;
	bank->sectors[sector].is_erased = -1;
	if ((area->address & 7) || area->address < CC27XX_SRAM ||
			area->address > CC27XX_SRAM_END - CC27XX_WORK_SIZE)
		ret = ERROR_TARGET_RESOURCE_NOT_AVAILABLE;
	else
		ret = cc27xx_run_erase(target, area, entry, offset);
	int cleanup = target_free_working_area(target, area);
	if (ret != ERROR_OK)
		return ret;
	if (cleanup != ERROR_OK)
		return cleanup;
	uint8_t bytes[MAIN_SECTOR_SIZE];
	ret = target_read_buffer(target, offset, sizeof(bytes), bytes);
	if (ret != ERROR_OK)
		return ret;
	for (size_t i = 0; i < sizeof(bytes); i++) {
		if (bytes[i] != 0xff)
			return ERROR_FLASH_OPERATION_FAILED;
	}
	bank->sectors[sector].is_erased = 1;
	return ERROR_OK;
}

/* Keep the generic auto-erase path disabled. A multi-bank image must never
 * erase a boot sector before the application ranges have been validated. */
COMMAND_HANDLER(cc27xx_erase_command)
{
	if (CMD_ARGC != 2)
		return ERROR_COMMAND_SYNTAX_ERROR;
	struct flash_bank *bank;
	int ret = CALL_COMMAND_HANDLER(flash_command_get_bank, 0, &bank);
	if (ret != ERROR_OK)
		return ret;
	if (bank->driver != &cc27xx_flash || bank->target != get_current_target(CMD_CTX))
		return ERROR_FLASH_BANK_INVALID;
	unsigned int sector;
	COMMAND_PARSE_NUMBER(uint, CMD_ARGV[1], sector);
	ret = cc27xx_erase_sector(bank, sector);
	if (ret == ERROR_OK)
		command_print(CMD, "CC2745R10 MAIN sector %u erased and verified", sector);
	return ret;
}

/* Stage file-backed load segments at their physical addresses. Never stream
 * partial ELF sections into flash. Data initializers may have a RAM VMA. */
struct cc27xx_image {
	uint8_t bytes[MAIN_PROGRAM_END];
	bool used[MAIN_PROGRAM_END / MAIN_SECTOR_SIZE];
	unsigned int count;
};

static bool cc27xx_in_code(const struct image *image, uint32_t entry)
{
	if (!(entry & 1) || entry >= MAIN_PROGRAM_END)
		return false;
	uint32_t pc = entry & ~1U;
	for (unsigned int i = 0; i < image->num_sections; i++) {
		const struct imagesection *s = &image->sections[i];
		const Elf32_Phdr *ph = s->private;
		if ((s->flags & 1) && pc >= s->base_address && pc + 2 <= s->base_address + s->size &&
				le_to_h_u32((const uint8_t *)&ph->p_vaddr) == s->base_address)
			return true;
	}
	return false;
}

static int cc27xx_stage_segment(struct image *image, unsigned int index, struct cc27xx_image *plan)
{
	const struct imagesection *s = &image->sections[index];
	const Elf32_Phdr *ph = s->private;
	uint32_t phys = le_to_h_u32((const uint8_t *)&ph->p_paddr);
	uint32_t vma = le_to_h_u32((const uint8_t *)&ph->p_vaddr);
	uint32_t mem = le_to_h_u32((const uint8_t *)&ph->p_memsz);
	if (!s->size || phys != s->base_address || phys >= MAIN_PROGRAM_END ||
			s->size > MAIN_PROGRAM_END - phys || s->size > mem)
		return ERROR_IMAGE_FORMAT_ERROR;
	bool in_flash = vma == phys && mem <= MAIN_PROGRAM_END - phys;
	bool in_ram = vma >= CC27XX_SRAM && vma < CC27XX_SRAM_END && mem <= CC27XX_SRAM_END - vma;
	if (!in_flash && !in_ram)
		return ERROR_IMAGE_FORMAT_ERROR;

	for (unsigned int i = 0; i < index; i++) {
		const struct imagesection *prev = &image->sections[i];
		if (phys < prev->base_address + prev->size && prev->base_address < phys + s->size)
			return ERROR_IMAGE_FORMAT_ERROR;
	}
	/* The generic ELF reader reports the requested length on a short
	 * read. Require the file to supply every byte before any ROM command. */
	const struct image_elf *elf = image->type_private;
	uint32_t off = le_to_h_u32((const uint8_t *)&ph->p_offset);
	size_t actual;
	int ret = fileio_seek(elf->fileio, off);
	if (ret != ERROR_OK)
		return ret;
	ret = fileio_read(elf->fileio, s->size, plan->bytes + phys, &actual);
	if (ret != ERROR_OK)
		return ret;
	if (actual != s->size)
		return ERROR_IMAGE_FORMAT_ERROR;
	for (unsigned int n = phys / MAIN_SECTOR_SIZE; n <= (phys + s->size - 1) / MAIN_SECTOR_SIZE; n++) {
		if (!plan->used[n])
			plan->count++;
		plan->used[n] = true;
	}
	return ERROR_OK;
}

static int cc27xx_stage_elf(struct image *image, struct cc27xx_image *plan)
{
	const struct image_elf *elf = image->type_private;
	if (elf->is_64_bit || elf->endianness != ELFDATA2LSB)
		return ERROR_IMAGE_FORMAT_ERROR;
	const Elf32_Ehdr *header = elf->header32;
	/* ET_EXEC, EM_ARM. */
	if (le_to_h_u16((const uint8_t *)&header->e_type) != 2 ||
			le_to_h_u16((const uint8_t *)&header->e_machine) != 40 ||
			le_to_h_u16((const uint8_t *)&header->e_phentsize) != sizeof(Elf32_Phdr))
		return ERROR_IMAGE_FORMAT_ERROR;
	memset(plan->bytes, 0xff, sizeof(plan->bytes));
	bool vectors = false;
	for (unsigned int i = 0; i < image->num_sections; i++) {
		int ret = cc27xx_stage_segment(image, i, plan);
		if (ret != ERROR_OK) {
			LOG_ERROR("Invalid or overlapping CC2745R10 MAIN load segment %u", i);
			return ret;
		}
		if (!image->sections[i].base_address && image->sections[i].size >= 8)
			vectors = true;
	}
	uint32_t sp = le_to_h_u32(plan->bytes);
	uint32_t reset = le_to_h_u32(plan->bytes + 4);
	if (!vectors || (sp & 7) || sp <= CC27XX_SRAM || sp > CC27XX_SRAM_END ||
			!cc27xx_in_code(image, reset) || !cc27xx_in_code(image, image->start_address)) {
		LOG_ERROR("Invalid CC2745R10 application vectors or entry point");
		return ERROR_IMAGE_FORMAT_ERROR;
	}
	return ERROR_OK;
}

static int cc27xx_program_elf(struct flash_bank *bank, const struct cc27xx_image *plan)
{
	/* Check every destination before programming any sector. Recheck at
	 * write time and leave the boot vectors until all other CRCs pass. */
	for (unsigned int n = 0; n < ARRAY_SIZE(plan->used); n++) {
		if (!plan->used[n])
			continue;
		int ret = cc27xx_check_blank(bank, n * MAIN_SECTOR_SIZE);
		if (ret != ERROR_OK) {
			LOG_ERROR("CC2745R10 blank check failed for sector %u", n);
			return ret;
		}
	}

	for (unsigned int n = ARRAY_SIZE(plan->used); n-- > 0; ) {
		if (!plan->used[n])
			continue;
		uint32_t offset = n * MAIN_SECTOR_SIZE;
		int ret = cc27xx_write(bank, plan->bytes + offset, offset, MAIN_SECTOR_SIZE);
		if (ret != ERROR_OK) {
			LOG_ERROR("CC2745R10 programming failed in sector %u", n);
			return ret;
		}
		keep_alive();
	}
	return ERROR_OK;
}

COMMAND_HANDLER(cc27xx_elf_command)
{
	bool program = !strcmp(CMD_NAME, "program_elf");
	if (CMD_ARGC != (program ? 2 : 1))
		return ERROR_COMMAND_SYNTAX_ERROR;
	struct image image = { 0 };
	int ret = image_open(&image, CMD_ARGV[CMD_ARGC - 1], "elf");
	if (ret != ERROR_OK)
		return ret;
	struct cc27xx_image *plan = calloc(1, sizeof(*plan));
	ret = plan ? cc27xx_stage_elf(&image, plan) : ERROR_FAIL;
	image_close(&image);
	if (ret == ERROR_OK && program) {
		struct flash_bank *bank;
		ret = CALL_COMMAND_HANDLER(flash_command_get_bank, 0, &bank);
		if (ret == ERROR_OK && (bank->driver != &cc27xx_flash ||
				bank->target != get_current_target(CMD_CTX)))
			ret = ERROR_FLASH_BANK_INVALID;
		if (ret == ERROR_OK)
			ret = cc27xx_program_elf(bank, plan);
	}
	if (ret == ERROR_OK)
		command_print(CMD, "CC2745R10 ELF %s, %u MAIN sectors",
				program ? "programmed and verified" : "validated", plan->count);
	free(plan);
	return ret;
}

COMMAND_HANDLER(cc27xx_blank_command)
{
	if (CMD_ARGC != 2)
		return ERROR_COMMAND_SYNTAX_ERROR;
	struct flash_bank *bank;
	int ret = CALL_COMMAND_HANDLER(flash_command_get_bank, 0, &bank);
	if (ret != ERROR_OK)
		return ret;
	if (bank->driver != &cc27xx_flash || bank->target != get_current_target(CMD_CTX))
		return ERROR_FLASH_BANK_INVALID;
	uint32_t offset;
	COMMAND_PARSE_NUMBER(u32, CMD_ARGV[1], offset);
	ret = cc27xx_check_blank(bank, offset);
	if (ret == ERROR_OK)
		command_print(CMD, "CC2745R10 blank MAIN sector at 0x%08" PRIx32, offset);
	return ret;
}

static int cc27xx_exit_saci(struct flash_bank *bank, bool halt)
{
	uint32_t status;
	int ret = cc27xx_boot_status(bank, &status);
	if (ret != ERROR_OK)
		return ret;
	if (status != BOOT_SACI) {
		LOG_ERROR("CC27xx expected ROM command mode, got boot status 0x%02" PRIx32, status);
		return ERROR_FAIL;
	}

	/* Single-word commands have no response payload. Never retry a partial command. */
	uint32_t start = TX_START;
	uint32_t word = halt ? EXIT_HALT : EXIT_RUN;
	ret = cc27xx_wait_tx(bank);
	if (ret == ERROR_OK)
		ret = cc27xx_ap_transfer(bank, SEC_AP, SEC_TXCTL, true, &start);
	if (ret == ERROR_OK)
		ret = cc27xx_ap_transfer(bank, SEC_AP, SEC_TXD, true, &word);
	if (ret == ERROR_OK)
		ret = cc27xx_wait_tx(bank);
	if (ret != ERROR_OK)
		return ret;

	int64_t deadline = timeval_ms() + 3000;
	do {
		alive_sleep(10);
		ret = cc27xx_boot_status(bank, &status);
		if (ret != ERROR_OK)
			return ret;
		if (halt ? (status == BOOT_LOADER_WAIT || status == BOOT_APP_WAIT) :
				(status != BOOT_SACI && (status & 0x80)))
			return ERROR_OK;
	} while (timeval_ms() < deadline);
	LOG_ERROR("CC27xx ROM exit timed out (boot status 0x%02" PRIx32 ")", status);
	return ERROR_TIMEOUT_REACHED;
}

COMMAND_HANDLER(cc27xx_reset_command)
{
	if (CMD_ARGC != 1)
		return ERROR_COMMAND_SYNTAX_ERROR;
	struct flash_bank *bank;
	int ret = CALL_COMMAND_HANDLER(flash_command_get_bank, 0, &bank);
	if (ret != ERROR_OK)
		return ret;
	if (bank->driver != &cc27xx_flash || bank->target != get_current_target(CMD_CTX))
		return ERROR_FLASH_BANK_INVALID;
	ret = cc27xx_exit_saci(bank, !strcmp(CMD_NAME, "reset_halt"));
	if (ret == ERROR_OK)
		command_print(CMD, "0");
	return ret;
}

static const struct command_registration cc27xx_exec_commands[] = {
	{
		.name = "check_elf",
		.handler = cc27xx_elf_command,
		.mode = COMMAND_ANY,
		.help = "Validate a MAIN-only CC2745R10 application ELF without accessing hardware",
		.usage = "filename",
	},
	{
		.name = "program_elf",
		.handler = cc27xx_elf_command,
		.mode = COMMAND_EXEC,
		.help = "Program a CC2745R10 application ELF into blank MAIN sectors after reset init",
		.usage = "bank_id filename",
	},
	{
		.name = "erase_sector",
		.handler = cc27xx_erase_command,
		.mode = COMMAND_EXEC,
		.help = "Erase and verify one CC2745R10 application sector using ROM after reset halt",
		.usage = "bank_id sector_index",
	},
	{
		.name = "check_blank",
		.handler = cc27xx_blank_command,
		.mode = COMMAND_EXEC,
		.help = "Check one CC2745R10 MAIN sector in ROM command mode",
		.usage = "bank_id offset",
	},
	{
		.name = "reset_halt",
		.handler = cc27xx_reset_command,
		.mode = COMMAND_EXEC,
		.help = "Exit ROM command mode and wait for debugger halt",
		.usage = "bank_id",
	},
	{
		.name = "reset_run",
		.handler = cc27xx_reset_command,
		.mode = COMMAND_EXEC,
		.help = "Exit ROM command mode and boot",
		.usage = "bank_id",
	},
	COMMAND_REGISTRATION_DONE
};

static const struct command_registration cc27xx_commands[] = {
	{
		.name = "cc27xx",
		.mode = COMMAND_ANY,
		.help = "CC27xx boot ROM commands",
		.usage = "",
		.chain = cc27xx_exec_commands,
	},
	COMMAND_REGISTRATION_DONE
};

const struct flash_driver cc27xx_flash = {
	.name = "cc27xx",
	.flash_bank_command = cc27xx_flash_bank_command,
	.commands = cc27xx_commands,
	.write = cc27xx_write,
	.probe = cc27xx_probe,
	.auto_probe = cc27xx_probe,
	.info = cc27xx_info,
};
