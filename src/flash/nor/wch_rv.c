// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * WCH-LinkRV application flash. CH32H417RM, FLASH controller and memory map.
 * Use normal halfword programming through the halted core's debug memory
 * interface. No RAM loader, option writes, mass erase or protection changes.
 */
#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "imp.h"
#include <helper/time_support.h>
#include <jtag/drivers/wchlink.h>

#define CH582_CODE_SIZE 0x70000
#define H417_CODE_BASE  0x08000000
#define H417_CTRL_BASE  0x40022000
#define H417_KEY        (H417_CTRL_BASE + 0x04)
#define H417_STATUS     (H417_CTRL_BASE + 0x0c)
#define H417_CTRL       (H417_CTRL_BASE + 0x10)
#define H417_ADDR       (H417_CTRL_BASE + 0x14)
#define H417_WPR        (H417_CTRL_BASE + 0x20)
#define H417_CFG        (H417_CTRL_BASE + 0x2c)
#define H417_DUAL       BIT(28)
#define H417_BUSY       (BIT(0) | BIT(1))
#define H417_WRPERR     BIT(4)
#define H417_EOP        BIT(5)
#define H417_PG         BIT(0)
#define H417_PER        BIT(1)
#define H417_START      BIT(6)
#define H417_LOCK       BIT(7)
#define H417_FLOCK      BIT(15)
#define H417_PAGE_COUNT 120

struct wch_bank {
	bool h417;
	unsigned int allowed;
	bool erased;
};

FLASH_BANK_COMMAND_HANDLER(wch_bank_command)
{
	if (CMD_ARGC < 6 || CMD_ARGC > 7)
		return ERROR_COMMAND_SYNTAX_ERROR;
	if (strcmp(target_type_name(bank->target), "riscv") || bank->target->coreid != 0)
		return ERROR_TARGET_INVALID;

	bool h417 = !strcmp(target_name(bank->target), "ch32h417.cpu.0");
	unsigned int sector = UINT_MAX;
	if (h417) {
		if (bank->base != H417_CODE_BASE || bank->size)
			return ERROR_FLASH_BANK_INVALID;
		if (CMD_ARGC == 7) {
			COMMAND_PARSE_NUMBER(uint, CMD_ARGV[6], sector);
			if (sector >= H417_PAGE_COUNT)
				return ERROR_FLASH_SECTOR_INVALID;
		}
	} else if (strcmp(target_name(bank->target), "ch582.cpu.0") ||
			bank->base || bank->size != CH582_CODE_SIZE || CMD_ARGC != 6) {
		return ERROR_FLASH_BANK_INVALID;
	}

	struct wch_bank *priv = calloc(1, sizeof(*priv));
	if (!priv)
		return ERROR_FAIL;
	priv->allowed = sector;
	priv->h417 = h417;
	bank->driver_priv = priv;
	return ERROR_OK;
}

static int wch_probe(struct flash_bank *bank)
{
	struct wch_bank *priv = bank->driver_priv;
	struct target *t = bank->target;
	if (!wchlink_flash_ready(priv->h417 ? 0x4170052d : 0x82000000, false))
		return ERROR_FLASH_BANK_NOT_PROBED;
	if (t->state != TARGET_HALTED)
		return ERROR_TARGET_NOT_HALTED;

	uint32_t page = 4096;
	if (priv->h417) {
		uint32_t cfg;
		int ret = target_read_u32(t, H417_CFG, &cfg);
		if (ret != ERROR_OK)
			return ret;
		if (cfg & H417_DUAL)
			page *= 2;
		if (bank->sectors && bank->sectors[0].size != page)
			return ERROR_FLASH_BANK_INVALID;
		bank->size = page * H417_PAGE_COUNT;
	} else {
		uint8_t chip;
		int ret = target_read_u8(t, 0x40001041, &chip);
		if (ret != ERROR_OK || chip != 0x82)
			return ERROR_FLASH_BANK_NOT_PROBED;
	}

	if (!bank->sectors) {
		bank->num_sectors = bank->size / page;
		bank->sectors = alloc_block_array(0, page, bank->num_sectors);
		if (!bank->sectors)
			return ERROR_FAIL;
	}
	return ERROR_OK;
}

static int wch_read(struct flash_bank *bank, uint8_t *data, uint32_t offset, uint32_t count)
{
	if (offset > bank->size || count > bank->size - offset)
		return ERROR_FLASH_DST_OUT_OF_BANK;
	return default_flash_read(bank, data, offset, count);
}

/* A byte-wide default erase check cannot describe the H417 erased pattern.
 * Never infer an erase permission from arbitrary mapped flash contents. */
static int wch_erase_check(struct flash_bank *bank)
{
	return ERROR_FLASH_OPER_UNSUPPORTED;
}

static int h417_wait(struct target *t, bool completed)
{
	int64_t start = timeval_ms();
	for (;;) {
		uint32_t status;
		int ret = target_read_u32(t, H417_STATUS, &status);
		if (ret != ERROR_OK)
			return ret;
		if (status & H417_WRPERR)
			return ERROR_FLASH_PROTECTED;
		if (!(status & H417_BUSY)) {
			if (completed && !(status & H417_EOP))
				return ERROR_FLASH_OPERATION_FAILED;
			if (status & H417_EOP)
				return target_write_u32(t, H417_STATUS, H417_EOP);
			return ERROR_OK;
		}
		if (timeval_ms() - start > 1000)
			return ERROR_TARGET_TIMEOUT;
		alive_sleep(1);
	}
}

static int h417_preflight(struct flash_bank *bank, unsigned int sector)
{
	struct wch_bank *priv = bank->driver_priv;
	struct target *t = bank->target;
	if (!priv->h417 || priv->allowed != sector || sector >= H417_PAGE_COUNT) {
		LOG_ERROR("Flash bank is read-only or sector is outside the selected test sector");
		return ERROR_FLASH_PROTECTED;
	}
	if (!wchlink_flash_ready(0x4170052d, true))
		return ERROR_FLASH_PROTECTED;

	struct target *peer = get_target("ch32h417.cpu.1");
	if (!peer || peer->tap != t->tap || peer->coreid != 1 ||
			strcmp(target_type_name(peer), "riscv"))
		return ERROR_TARGET_INVALID;
	if (target_poll(peer) != ERROR_OK || peer->state != TARGET_HALTED ||
			target_poll(t) != ERROR_OK || t->state != TARGET_HALTED) {
		LOG_ERROR("Halt both CH32H417 harts before flash operations");
		return ERROR_TARGET_NOT_HALTED;
	}

	int ret = wch_probe(bank);
	if (ret != ERROR_OK)
		return ret;
	/* Programming is experimental and limited to the dual-bank layout. */
	if (bank->sectors[sector].size != 8192)
		return ERROR_FLASH_OPER_UNSUPPORTED;
	uint32_t mask;
	ret = target_read_u32(t, H417_WPR, &mask);
	if (ret != ERROR_OK)
		return ret;
	if (!(mask & BIT(MIN(sector, 31U))))
		return ERROR_FLASH_PROTECTED;
	uint32_t ctrl;
	ret = target_read_u32(t, H417_CTRL, &ctrl);
	if (ret != ERROR_OK)
		return ret;
	if (ctrl != (H417_LOCK | H417_FLOCK))
		return ERROR_FLASH_BUSY;
	return h417_wait(t, false);
}

static int h417_begin(struct target *t, uint32_t mode)
{
	int ret = target_write_u32(t, H417_KEY, 0x45670123);
	if (ret == ERROR_OK)
		ret = target_write_u32(t, H417_KEY, 0xcdef89ab);
	if (ret != ERROR_OK)
		return ret;
	uint32_t ctrl;
	ret = target_read_u32(t, H417_CTRL, &ctrl);
	if (ret != ERROR_OK)
		return ret;
	if (ctrl != H417_FLOCK)
		return ERROR_FLASH_PROTECTED;
	return target_write_u32(t, H417_CTRL, H417_FLOCK | mode);
}

static int h417_finish(struct target *t, int result)
{
	uint32_t locks = H417_FLOCK | H417_LOCK;
	uint32_t value;
	int ret = target_write_u32(t, H417_CTRL, locks);
	if (ret != ERROR_OK || target_read_u32(t, H417_CTRL, &value) != ERROR_OK || value != locks) {
		LOG_ERROR("Cannot confirm CH32H417 flash controller relock");
		return ERROR_FLASH_OPERATION_FAILED;
	}
	return result;
}

/* Compare via the physical mapping. Only a successful erase in this session
 * can authorize a write. The observed dual-bank erase word is 0xe339e339. */
static int wch_compare(struct flash_bank *bank, const uint8_t *expected, uint32_t offset, uint32_t count)
{
	if (offset > bank->size || count > bank->size - offset)
		return ERROR_FLASH_DST_OUT_OF_BANK;
	if (!expected && (count & 1))
		return ERROR_FLASH_DST_BREAKS_ALIGNMENT;
	uint8_t data[256];
	for (uint32_t i = 0; i < count; i += sizeof(data)) {
		uint32_t n = MIN(count - i, sizeof(data));
		int ret = wch_read(bank, data, offset + i, n);
		if (ret != ERROR_OK)
			return ret;
		if (expected) {
			if (memcmp(data, expected + i, n))
				return ERROR_FLASH_OPERATION_FAILED;
		} else {
			for (uint32_t j = 0; j < n; j += 2) {
				if (le_to_h_u16(data + j) != 0xe339)
					return ERROR_FLASH_SECTOR_NOT_ERASED;
			}
		}
	}
	return ERROR_OK;
}

static int wch_erase(struct flash_bank *bank, unsigned int first, unsigned int last)
{
	struct wch_bank *priv = bank->driver_priv;
	priv->erased = false;
	if (first != last)
		return ERROR_FLASH_SECTOR_INVALID;
	int ret = h417_preflight(bank, first);
	if (ret != ERROR_OK)
		return ret;

	struct target *t = bank->target;
	struct flash_sector *page = &bank->sectors[first];
	page->is_erased = -1;
	ret = h417_begin(t, H417_PER);
	if (ret == ERROR_OK)
		ret = target_write_u32(t, H417_ADDR, H417_CODE_BASE + page->offset);
	if (ret == ERROR_OK)
		ret = target_write_u32(t, H417_CTRL, H417_FLOCK | H417_PER | H417_START);
	if (ret == ERROR_OK)
		ret = h417_wait(t, true);
	ret = h417_finish(t, ret);
	if (ret == ERROR_OK)
		ret = wch_compare(bank, NULL, page->offset, page->size);
	if (ret == ERROR_OK) {
		page->is_erased = 1;
		priv->erased = true;
	}
	return ret;
}

static int wch_write(struct flash_bank *bank, const uint8_t *data,
		uint32_t offset, uint32_t count)
{
	struct wch_bank *priv = bank->driver_priv;
	if (!priv->h417 || priv->allowed == UINT_MAX)
		return ERROR_FLASH_PROTECTED;
	if (!priv->erased)
		return ERROR_FLASH_SECTOR_NOT_ERASED;
	priv->erased = false;
	if (!count || ((offset | count) & 1))
		return ERROR_FLASH_DST_BREAKS_ALIGNMENT;

	struct flash_sector *page = &bank->sectors[priv->allowed];
	uint32_t end = page->offset + page->size;
	if (offset < page->offset || offset >= end || count > end - offset)
		return ERROR_FLASH_DST_OUT_OF_BANK;
	int ret = h417_preflight(bank, priv->allowed);
	if (ret != ERROR_OK)
		return ret;
	ret = wch_compare(bank, NULL, page->offset, page->size);
	if (ret != ERROR_OK)
		return ret;

	struct target *t = bank->target;
	page->is_erased = -1;
	ret = h417_begin(t, H417_PG);
	for (uint32_t i = 0; ret == ERROR_OK && i < count; i += 2) {
		ret = target_write_u16(t, H417_CODE_BASE + offset + i, le_to_h_u16(data + i));
		if (ret == ERROR_OK)
			ret = h417_wait(t, true);
		keep_alive();
	}
	ret = h417_finish(t, ret);
	if (ret == ERROR_OK)
		ret = wch_compare(bank, data, offset, count);
	if (ret == ERROR_OK)
		page->is_erased = 0;
	return ret;
}

static int wch_info(struct flash_bank *bank, struct command_invocation *cmd)
{
	struct wch_bank *priv = bank->driver_priv;
	command_print_sameline(cmd, "%s CodeFlash, %" PRIu32 " KiB",
		priv->h417 ? "CH32H417" : "CH582M", bank->size / 1024);
	if (priv->allowed == UINT_MAX || bank->sectors[0].size != 8192)
		command_print_sameline(cmd, ", read-only");
	else
		command_print_sameline(cmd, ", test sector %u only", priv->allowed);
	return ERROR_OK;
}

const struct flash_driver wch_rv_flash = {
	.name = "wch_rv",
	.usage = "application flash, optional CH32H417 test sector",
	.flash_bank_command = wch_bank_command,
	.probe = wch_probe,
	.auto_probe = wch_probe,
	.read = wch_read,
	.verify = wch_compare,
	.erase_check = wch_erase_check,
	.erase = wch_erase,
	.write = wch_write,
	.info = wch_info,
};
