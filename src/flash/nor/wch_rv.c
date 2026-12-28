// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * WCH-LinkRV application flash. CH32H417RM, FLASH controller and memory map.
 * CH32H417 uses normal halfword writes with a RAM loop for long transfers.
 * CH582M uses a temporary SRAM routine. No option writes or mass erase.
 */
#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "imp.h"
#include <helper/crc32.h>
#include <helper/time_support.h>
#include <target/algorithm.h>
#include <target/riscv/debug_defines.h>
#include <target/riscv/riscv.h>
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
	bool application;
	bool erased;
	unsigned int first_erased;
	unsigned int last_erased;
};

static bool wch_permitted(const struct wch_bank *priv, unsigned int sector)
{
	return sector < (priv->h417 ? H417_PAGE_COUNT : CH582_CODE_SIZE / 4096) &&
		(priv->application || (sector && priv->allowed == sector));
}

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
	} else if (strcmp(target_name(bank->target), "ch582.cpu.0") ||
			bank->base || bank->size != CH582_CODE_SIZE) {
		return ERROR_FLASH_BANK_INVALID;
	}
	bool application = CMD_ARGC == 7 && !strcmp(CMD_ARGV[6], "ERASE_AND_PROGRAM");
	if (CMD_ARGC == 7 && !application) {
		COMMAND_PARSE_NUMBER(uint, CMD_ARGV[6], sector);
		if (!sector || sector >= (h417 ? H417_PAGE_COUNT : CH582_CODE_SIZE / 4096))
			return ERROR_FLASH_SECTOR_INVALID;
	}

	struct wch_bank *priv = calloc(1, sizeof(*priv));
	if (!priv)
		return ERROR_FAIL;
	priv->application = application;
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

/* A missing or queued USB packet shifts the entire response. Check the
 * first and last packets independently through the debug memory path. */
static int check_bulk_edges(struct flash_bank *bank, const uint8_t *data, uint32_t offset, uint32_t count)
{
	uint8_t check[64];
	for (unsigned int i = 0; i < 2; i++) {
		uint32_t pos = i ? count - sizeof(check) : 0;
		int ret = default_flash_read(bank, check, offset + pos, sizeof(check));
		if (ret != ERROR_OK)
			return ret;
		if (memcmp(check, data + pos, sizeof(check))) {
			LOG_ERROR("LinkRV bulk/DMI mismatch at 0x%08" PRIx32, offset + pos);
			return ERROR_FAIL;
		}
	}
	return ERROR_OK;
}

static int wch_read(struct flash_bank *bank, uint8_t *data, uint32_t offset, uint32_t count)
{
	if (offset > bank->size || count > bank->size - offset)
		return ERROR_FLASH_DST_OUT_OF_BANK;
	struct wch_bank *priv = bank->driver_priv;
	if (priv->h417 && count >= 512 && !((offset | count) & 63) &&
			bank->size == H417_PAGE_COUNT * 8192) {
		struct target *peer = get_target("ch32h417.cpu.1");
		struct target *t = bank->target;
		if (peer && peer->tap == t->tap && peer->state == TARGET_HALTED && t->state == TARGET_HALTED) {
			int ret = wchlink_read_code(H417_CODE_BASE + offset, data, count);
			if (ret == ERROR_OK)
				return check_bulk_edges(bank, data, offset, count);
			if (ret != ERROR_NOT_IMPLEMENTED)
				return ret;
		}
	}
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
	if (!priv->h417 || !wch_permitted(priv, sector)) {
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

/* One operation-specific image, a descending 256-byte stack, then
 * one sector of payload for the write image. */
#define CH582_RAM 0x20005000
#define CH582_CODE 1280
#define CH582_BUFFER (CH582_CODE + 256)
#define CH582_SECTOR 4096
#include "../../../contrib/loaders/flash/ch582/code.inc"
#define CH582_CRC_CODE 0
#define CH582_CRC_DATA 1
#define CH582_ERASE 2
#define CH582_WRITE 3
#define CH582_LINK_ANSWER 0x57430000
#define CH582_LINK_END 0xffffffff
/* Longer than the worker waits for a word at its slowest clock */
#define CH582_TIMEOUT_MS 20000

static int wch_compare(struct flash_bank *bank, const uint8_t *expected, uint32_t offset, uint32_t count);

struct ch582_call {
	struct reg_param params[5];
	struct riscv_algorithm algo;
};

static int ch582_start(struct target *t, struct ch582_call *call, unsigned int op,
		uint32_t a1, uint32_t a2)
{
	const char *const names[] = {"a0", "a1", "a2", "a3", "sp"};
	const uint32_t values[] = {op, a1, a2, CH582_RAM + CH582_BUFFER,
		CH582_RAM + CH582_BUFFER};
	for (unsigned int i = 0; i < ARRAY_SIZE(call->params); i++) {
		init_reg_param(&call->params[i], names[i], 32, i < 2 ? PARAM_IN_OUT : PARAM_OUT);
		buf_set_u32(call->params[i].value, 0, 32, values[i]);
	}
	call->algo = (struct riscv_algorithm){.common_magic = RISCV_COMMON_MAGIC};
	return target_start_algorithm(t, 0, NULL, ARRAY_SIZE(call->params), call->params,
		CH582_RAM, CH582_RAM + 4, &call->algo);
}

static int ch582_finish(struct target *t, struct ch582_call *call, int ret,
		uint32_t *status, uint32_t *crc)
{
	if (ret == ERROR_OK)
		ret = target_wait_algorithm(t, 0, NULL, ARRAY_SIZE(call->params), call->params,
			CH582_RAM + 4, CH582_TIMEOUT_MS, &call->algo);
	if (ret == ERROR_OK) {
		*status = buf_get_u32(call->params[0].value, 0, 32);
		if (crc)
			*crc = buf_get_u32(call->params[1].value, 0, 32);
	}
	for (unsigned int i = 0; i < ARRAY_SIZE(call->params); i++)
		destroy_reg_param(&call->params[i]);
	return ret;
}

static int wch_stage(struct target *t, uint32_t address, const uint8_t *data,
		uint32_t length, uint8_t *check)
{
	int ret = target_write_buffer(t, address, length, data);
	if (ret == ERROR_OK)
		ret = target_read_buffer(t, address, length, check);
	if (ret == ERROR_OK && memcmp(data, check, length))
		return ERROR_FLASH_OPERATION_FAILED;
	return ret;
}

#define H417_RAM 0x20100000
#define H417_BUFFER 256
#define H417_CHUNK 2048

/* The work area belongs to exactly one synchronous flash command. Always
 * back up its largest possible use, even when the first (highest) sector
 * only contains a short tail. Never keep target state across commands. */
struct wch_work {
	uint8_t saved[MAX(CH582_BUFFER + CH582_SECTOR, H417_BUFFER + H417_CHUNK)];
	uint32_t span;
	uint32_t total;
	uint8_t cfg;
};

static int wch_save(struct target *t, struct wch_work *work, uint32_t address, uint32_t span)
{
	if (span > sizeof(work->saved))
		return ERROR_FAIL;
	if (work->span)
		return span <= work->span ? ERROR_OK : ERROR_FAIL;
	int ret = target_read_buffer(t, address, span, work->saved);
	if (ret == ERROR_OK)
		work->span = span;
	return ret;
}

static int wch_restore(struct flash_bank *bank, struct wch_work *work, int result)
{
	if (!work->span)
		return result;
	struct wch_bank *priv = bank->driver_priv;
	struct target *t = bank->target;
	uint32_t addr = priv->h417 ? H417_RAM : CH582_RAM;
	uint8_t check[sizeof(work->saved)];
	if (t->state != TARGET_HALTED ||
			wch_stage(t, addr, work->saved, work->span, check) != ERROR_OK) {
		LOG_ERROR("Cannot verify WCH SRAM restoration. Keep target halted.");
		return ERROR_FLASH_OPERATION_FAILED;
	}
	if (!priv->h417) {
		uint8_t restored;
		if (target_read_u8(t, 0x40001044, &restored) != ERROR_OK || (restored ^ work->cfg) & 0xf0)
			return ERROR_FLASH_OPERATION_FAILED;
	}
	return result;
}

/* The running worker takes each word from DATA0 long before the next debug
 * transfer can arrive, so nothing confirms single words. The CRC over the
 * whole request detects a lost one. */
static int ch582_send(struct target *t, uint32_t word)
{
	return riscv_info(t)->dmi_write(t, DM_DATA0, word);
}

static int ch582_answer(struct target *t, uint32_t *answer)
{
	int64_t start = timeval_ms();
	for (;;) {
		uint32_t value;
		int ret = riscv_info(t)->dmi_read(t, &value, DM_DATA1);
		if (ret != ERROR_OK)
			return ret;
		uint32_t status = value ^ *answer;
		if (!status) {
			*answer += 0x100;
			return ERROR_OK;
		}
		if (status < 0x100) {
			LOG_ERROR("CH582M worker status %" PRIu32, status);
			return status == 3 ? ERROR_FLASH_SECTOR_NOT_ERASED : ERROR_FLASH_OPERATION_FAILED;
		}
		if (timeval_ms() - start > 2000)
			return ERROR_TARGET_TIMEOUT;
		keep_alive();
	}
}

/* Any value that is absent from the data and cannot be an offset, a length,
 * the complement of an offset or half a CRC marks an empty mailbox. */
static uint32_t ch582_empty_marker(const uint8_t *data, uint32_t count)
{
	uint32_t marker = 0x10000001;
	for (uint32_t i = 0; data && i < count; i += 4) {
		if (le_to_h_u32(data + i) == marker) {
			marker++;
			i = UINT32_MAX - 3;
		}
	}
	return marker;
}

static int ch582_send_sector(struct target *t, const uint8_t *data, uint32_t offset, uint32_t length)
{
	int ret = ch582_send(t, offset);
	if (!data)
		return ret == ERROR_OK ? ch582_send(t, ~offset) : ret;
	uint8_t header[8];
	h_u32_to_le(header, offset);
	h_u32_to_le(header + 4, length);
	uint32_t crc = crc32_le(CRC32_POLY_LE, ~0U, header, sizeof(header));
	crc = ~crc32_le(CRC32_POLY_LE, crc, data, length);
	if (ret == ERROR_OK)
		ret = ch582_send(t, length);
	for (uint32_t i = 0; ret == ERROR_OK && i < length; i += 4) {
		ret = ch582_send(t, le_to_h_u32(data + i));
		if (!(i % 256))
			keep_alive();
	}
	if (ret == ERROR_OK)
		ret = ch582_send(t, crc & 0xffff);
	return ret == ERROR_OK ? ch582_send(t, crc >> 16) : ret;
}

/* Erase, or write when there is data, from the highest sector down in one run
 * of the staged worker. It checks that a sector is blank after erasing and
 * before writing, and compares every word it has programmed. */
static int ch582_serve(struct flash_bank *bank, const uint8_t *data, uint32_t offset, uint32_t count)
{
	struct target *t = bank->target;
	struct ch582_call call;
	uint32_t answer = CH582_LINK_ANSWER;
	int ret = riscv_info(t)->dmi_write(t, DM_DATA1, 0);
	if (ret != ERROR_OK)
		return ret;
	int started = ch582_start(t, &call, data ? CH582_WRITE : CH582_ERASE,
		ch582_empty_marker(data, count), 0);
	if (started == ERROR_OK)
		ret = ch582_answer(t, &answer);
	for (uint32_t end = offset + count; started == ERROR_OK && ret == ERROR_OK && end > offset;) {
		uint32_t start = MAX(offset, (end - 1) - (end - 1) % CH582_SECTOR);
		struct flash_sector *page = &bank->sectors[start / CH582_SECTOR];
		if (!wchlink_flash_ready(0x82000000, true)) {
			ret = ERROR_FLASH_PROTECTED;
			break;
		}
		page->is_erased = -1;
		ret = ch582_send_sector(t, data ? data + (start - offset) : NULL, start, end - start);
		if (ret == ERROR_OK)
			ret = ch582_answer(t, &answer);
		if (ret != ERROR_OK) {
			LOG_ERROR("CH582M stopped at 0x%08" PRIx32 ". Erase the sector before retrying", start);
			break;
		}
		page->is_erased = !data;
		end = start;
	}
	/* After an error the worker has stopped or soon times out by itself. */
	if (started == ERROR_OK && ret == ERROR_OK)
		ret = ch582_send(t, CH582_LINK_END);
	uint32_t status;
	started = ch582_finish(t, &call, started, &status, NULL);
	if (ret != ERROR_OK)
		return ret;
	return started == ERROR_OK && status ? ERROR_FLASH_OPERATION_FAILED : started;
}

static int ch582_worker(struct flash_bank *bank, struct wch_work *work, unsigned int op,
		uint32_t offset, const uint8_t *data, uint32_t length, uint32_t *crc)
{
	const uint8_t *code = ch582_crc_code;
	size_t code_size = sizeof(ch582_crc_code);
	uint32_t span = CH582_BUFFER;
	if (op == CH582_WRITE) {
		code = ch582_write_code;
		code_size = sizeof(ch582_write_code);
		span += CH582_SECTOR;
	} else if (op == CH582_ERASE) {
		code = ch582_erase_code;
		code_size = sizeof(ch582_erase_code);
	}
	struct target *t = bank->target;
	struct wch_bank *priv = bank->driver_priv;
	if (priv->h417 || (!priv->application && !wch_permitted(priv, priv->allowed)) ||
			op > CH582_WRITE || !wchlink_flash_ready(0x82000000, true))
		return ERROR_FLASH_PROTECTED;
	if (target_poll(t) != ERROR_OK || t->state != TARGET_HALTED)
		return ERROR_TARGET_NOT_HALTED;
	if (op >= CH582_ERASE) {
		if (!length || offset >= CH582_CODE_SIZE || length > CH582_CODE_SIZE - offset ||
				!wch_permitted(priv, offset / CH582_SECTOR) ||
				!wch_permitted(priv, (offset + length - 1) / CH582_SECTOR))
			return ERROR_FLASH_DST_OUT_OF_BANK;
		if ((offset | length) % (op == CH582_ERASE ? CH582_SECTOR : 4))
			return ERROR_FLASH_DST_BREAKS_ALIGNMENT;
	}
	uint8_t cfg;
	if (target_read_u8(t, 0x40001044, &cfg) != ERROR_OK || cfg & 0xf0 ||
			code_size > CH582_CODE)
		return ERROR_FLASH_PROTECTED;

	work->cfg = cfg;
	int ret = wch_save(t, work, CH582_RAM, span);
	if (ret == ERROR_OK) {
		uint8_t check[CH582_CODE];
		ret = wch_stage(t, CH582_RAM, code, code_size, check);
	}
	if (ret != ERROR_OK)
		return ret;
	if (op >= CH582_ERASE)
		return ch582_serve(bank, op == CH582_WRITE ? data : NULL, offset, length);

	struct ch582_call call;
	uint32_t status;
	ret = ch582_finish(t, &call, ch582_start(t, &call, op, offset, length), &status, crc);
	return ret == ERROR_OK && status ? ERROR_FLASH_OPERATION_FAILED : ret;
}

static int ch582_checksum(struct flash_bank *bank, unsigned int op, uint32_t offset,
		uint32_t length, uint32_t *crc)
{
	struct wch_work work = {0};
	int ret = ch582_worker(bank, &work, op, offset, NULL, length, crc);
	return wch_restore(bank, &work, ret);
}

COMMAND_HANDLER(wch_crc)
{
	if (CMD_ARGC != 2)
		return ERROR_COMMAND_SYNTAX_ERROR;
	struct flash_bank *bank;
	int ret = CALL_COMMAND_HANDLER(flash_command_get_bank, 0, &bank);
	if (ret != ERROR_OK)
		return ret;
	if (bank->driver != &wch_rv_flash || bank->target != get_current_target(CMD_CTX))
		return ERROR_FLASH_BANK_INVALID;
	if (strcmp(CMD_ARGV[1], "code") && strcmp(CMD_ARGV[1], "data"))
		return ERROR_COMMAND_ARGUMENT_INVALID;
	uint32_t crc;
	unsigned int op = !strcmp(CMD_ARGV[1], "code") ? CH582_CRC_CODE : CH582_CRC_DATA;
	ret = ch582_checksum(bank, op, 0, op == CH582_CRC_CODE ? CH582_CODE_SIZE : 0, &crc);
	if (ret == ERROR_OK)
		command_print(CMD, "CH582M %s CRC32 0x%08" PRIx32, CMD_ARGV[1], crc);
	return ret;
}

static const struct command_registration wch_commands[] = {
	{
		.name = "wch_ch582_crc",
		.handler = wch_crc,
		.mode = COMMAND_EXEC,
		.help = "Calculate CH582M code or data CRC32 using temporary SRAM",
		.usage = "bank_id code|data",
	},
	COMMAND_REGISTRATION_DONE
};

/* Compare via the physical mapping. Only a successful erase in this session
 * can authorize a write. The observed dual-bank erase word is 0xe339e339. */
static int wch_compare(struct flash_bank *bank, const uint8_t *expected, uint32_t offset, uint32_t count)
{
	if (offset > bank->size || count > bank->size - offset)
		return ERROR_FLASH_DST_OUT_OF_BANK;
	if (!expected && (count & 3))
		return ERROR_FLASH_DST_BREAKS_ALIGNMENT;
	uint8_t data[256];
	for (uint32_t i = 0; i < count; i += sizeof(data)) {
		uint32_t n = MIN(count - i, sizeof(data));
		/* Keep erase and write verification independent of the bulk IN pipe. */
		int ret = default_flash_read(bank, data, offset + i, n);
		if (ret != ERROR_OK)
			return ret;
		if (expected) {
			if (memcmp(data, expected + i, n)) {
				LOG_ERROR("CodeFlash readback mismatch in %" PRIu32 " bytes at offset 0x%08" PRIx32,
					n, offset + i);
				return ERROR_FLASH_OPERATION_FAILED;
			}
		} else {
			struct wch_bank *priv = bank->driver_priv;
			uint32_t blank = priv->h417 ? 0xe339e339 : 0xf3f9bda9;
			for (uint32_t j = 0; j < n; j += 4) {
				if (le_to_h_u32(data + j) != blank)
					return ERROR_FLASH_SECTOR_NOT_ERASED;
			}
		}
	}
	return ERROR_OK;
}

/* The worker reads the flash it checksums. Read both ends via DMI as well. */
static int wch_verify(struct flash_bank *bank, const uint8_t *expected, uint32_t offset, uint32_t count)
{
	struct wch_bank *priv = bank->driver_priv;
	if (priv->h417 || !priv->application || count <= 512)
		return wch_compare(bank, expected, offset, count);
	if (offset > bank->size || count > bank->size - offset)
		return ERROR_FLASH_DST_OUT_OF_BANK;
	uint32_t crc;
	int ret = ch582_checksum(bank, CH582_CRC_CODE, offset, count, &crc);
	if (ret == ERROR_OK && crc != ~crc32_le(CRC32_POLY_LE, ~0U, expected, count)) {
		LOG_ERROR("CodeFlash CRC mismatch in %" PRIu32 " bytes at offset 0x%08" PRIx32, count, offset);
		ret = ERROR_FLASH_OPERATION_FAILED;
	}
	if (ret == ERROR_OK)
		ret = wch_compare(bank, expected, offset, 64);
	if (ret == ERROR_OK)
		ret = wch_compare(bank, expected + count - 64, offset + count - 64, 64);
	return ret;
}

static int h417_erase(struct target *t, struct flash_sector *page)
{
	int ret = h417_begin(t, H417_PER);
	if (ret == ERROR_OK)
		ret = target_write_u32(t, H417_ADDR, H417_CODE_BASE + page->offset);
	if (ret == ERROR_OK)
		ret = target_write_u32(t, H417_CTRL, H417_FLOCK | H417_PER | H417_START);
	if (ret == ERROR_OK)
		ret = h417_wait(t, true);
	return h417_finish(t, ret);
}

static int h417_blank(struct flash_bank *bank, struct wch_work *work, const struct flash_sector *page);

/* A worker has checked every word on the target. Also read back both
 * ends via DMI, independently of the worker and the bulk data pipe. */
static int wch_blank_edges(struct flash_bank *bank, const struct flash_sector *page)
{
	int ret = wch_compare(bank, NULL, page->offset, 64);
	if (ret == ERROR_OK)
		ret = wch_compare(bank, NULL, page->offset + page->size - 64, 64);
	return ret;
}

static int ch582_erase(struct flash_bank *bank, struct wch_work *work, unsigned int first, unsigned int last)
{
	struct flash_sector *low = &bank->sectors[first];
	struct flash_sector *high = &bank->sectors[last];
	int ret = wch_probe(bank);
	if (ret == ERROR_OK)
		ret = ch582_worker(bank, work, CH582_ERASE, low->offset, NULL,
			high->offset + high->size - low->offset, NULL);
	if (ret == ERROR_OK)
		ret = wch_blank_edges(bank, high);
	if (ret == ERROR_OK && low != high)
		ret = wch_blank_edges(bank, low);
	return ret;
}

static int h417_erase_one(struct flash_bank *bank, struct wch_work *work, unsigned int sector)
{
	int ret = h417_preflight(bank, sector);
	if (ret != ERROR_OK)
		return ret;
	struct flash_sector *page = &bank->sectors[sector];
	page->is_erased = -1;
	ret = h417_erase(bank->target, page);
	if (ret == ERROR_OK)
		ret = h417_blank(bank, work, page);
	if (ret == ERROR_OK)
		ret = wch_blank_edges(bank, page);
	if (ret == ERROR_OK)
		page->is_erased = 1;
	return ret;
}

/* Only a fully verified, contiguous erase authorizes one write attempt.
 * Leave sector zero until the end of each range operation. */
static int wch_erase(struct flash_bank *bank, unsigned int first, unsigned int last)
{
	struct wch_bank *priv = bank->driver_priv;
	priv->erased = false;
	if (first > last || (first != last && !priv->application))
		return ERROR_FLASH_SECTOR_INVALID;
	if (last >= bank->num_sectors || !wch_permitted(priv, first) || !wch_permitted(priv, last))
		return ERROR_FLASH_PROTECTED;
	struct wch_work work = {0};
	int ret = priv->h417 ? ERROR_OK : ch582_erase(bank, &work, first, last);
	for (unsigned int i = last + 1; priv->h417 && i > first; i--) {
		ret = h417_erase_one(bank, &work, i - 1);
		if (ret != ERROR_OK) {
			LOG_ERROR("Stopped erasing application sector %u", i - 1);
			break;
		}
		keep_alive();
	}
	ret = wch_restore(bank, &work, ret);
	if (ret != ERROR_OK)
		return ret;
	priv->first_erased = first;
	priv->last_erased = last;
	priv->erased = true;
	return ERROR_OK;
}

/* Stack-free code on hart 0, followed by a 2 KiB staging area. */
static int h417_run(struct target *t, uint32_t dest, uint32_t len, uint32_t page)
{
	struct reg_param params[4];
	const char *const names[] = {"a0", "a1", "a2", "a3"};
	const uint32_t values[] = {dest, len, H417_RAM + H417_BUFFER, page};
	for (unsigned int i = 0; i < ARRAY_SIZE(params); i++) {
		init_reg_param(&params[i], names[i], 32, i ? PARAM_OUT : PARAM_IN_OUT);
		buf_set_u32(params[i].value, 0, 32, values[i]);
	}
	struct riscv_algorithm algo = {.common_magic = RISCV_COMMON_MAGIC};
	int ret = target_run_algorithm(t, 0, NULL, ARRAY_SIZE(params), params,
		H417_RAM, H417_RAM + 4, 12000, &algo);
	if (ret == ERROR_OK) {
		uint32_t result = buf_get_u32(params[0].value, 0, 32);
		/* Only the separate read-only scanner is called with length zero.
		 * Require its explicit success word, never an unchanged argument. */
		if (!len && result == 3)
			ret = ERROR_FLASH_SECTOR_NOT_ERASED;
		else if (result != (len ? 0 : 0xe339e339))
			ret = ERROR_FLASH_OPERATION_FAILED;
	}
	for (unsigned int i = 0; i < ARRAY_SIZE(params); i++)
		destroy_reg_param(&params[i]);
	return ret;
}

/* The scanner runs with the controller locked. The subsequent writer
 * shares its SRAM backup and replaces the scanner before programming. */
static int h417_blank(struct flash_bank *bank, struct wch_work *work, const struct flash_sector *page)
{
	static const uint8_t scan[] = {
#include "../../../contrib/loaders/flash/ch32h417/blank.inc"
	};
	struct target *t = bank->target;
	uint8_t check[sizeof(scan)];
	uint32_t span = work->total < 128 ? sizeof(scan) : H417_BUFFER + MIN(work->total, H417_CHUNK);
	int ret = wch_save(t, work, H417_RAM, span);
	if (ret != ERROR_OK)
		return ret;
	ret = wch_stage(t, H417_RAM, scan, sizeof(scan), check);
	if (ret == ERROR_OK)
		ret = h417_preflight(bank, page->offset / 8192);
	if (ret == ERROR_OK) {
		uint32_t address = H417_CODE_BASE + page->offset;
		ret = h417_run(t, address, 0, address);
	}
	return ret;
}

static int h417_program(struct flash_bank *bank, const uint8_t *data,
		uint32_t offset, uint32_t count)
{
	static const uint8_t code[] = {
#include "../../../contrib/loaders/flash/ch32h417/program.inc"
	};
	struct target *t = bank->target;
	const struct flash_sector *page = &bank->sectors[offset / 8192];
	uint8_t check[H417_BUFFER + H417_CHUNK];
	if (sizeof(code) > H417_BUFFER)
		return ERROR_FAIL;
	int ret = target_write_buffer(t, H417_RAM, sizeof(code), code);
	for (uint32_t i = 0; ret == ERROR_OK && i < count; i += H417_CHUNK) {
		uint32_t len = MIN(count - i, H417_CHUNK);
		ret = target_write_buffer(t, H417_RAM + H417_BUFFER, len, data + i);
		if (ret == ERROR_OK)
			ret = target_read_buffer(t, H417_RAM, H417_BUFFER + len, check);
		if (ret != ERROR_OK)
			break;
		if (memcmp(code, check, sizeof(code)) || memcmp(check + H417_BUFFER, data + i, len)) {
			ret = ERROR_FLASH_OPERATION_FAILED;
			break;
		}
		/* Recheck the serial, both harts and protections after staging.
		 * Never replay a failed program command. */
		ret = h417_preflight(bank, page->offset / 8192);
		if (ret != ERROR_OK)
			break;
		ret = h417_begin(t, H417_PG);
		if (ret == ERROR_OK)
			ret = h417_run(t, H417_CODE_BASE + offset + i, len, H417_CODE_BASE + page->offset);
		ret = h417_finish(t, ret);
	}
	return ret;
}

static int ch582_write(struct flash_bank *bank, struct wch_work *work, const uint8_t *data,
		uint32_t offset, uint32_t count)
{
	uint32_t edge = MIN(count, 64U);
	int ret = wch_probe(bank);
	if (ret == ERROR_OK)
		ret = ch582_worker(bank, work, CH582_WRITE, offset, data, count, NULL);
	if (ret == ERROR_OK)
		ret = wch_compare(bank, data, offset, edge);
	if (ret == ERROR_OK)
		ret = wch_compare(bank, data + count - edge, offset + count - edge, edge);
	return ret;
}

static int h417_write_one(struct flash_bank *bank, struct wch_work *work, const uint8_t *data,
		uint32_t offset, uint32_t count, unsigned int sector)
{
	struct flash_sector *page = &bank->sectors[sector];
	int ret = h417_preflight(bank, sector);
	if (ret == ERROR_OK)
		ret = h417_blank(bank, work, page);
	if (ret == ERROR_OK)
		ret = wch_blank_edges(bank, page);
	if (ret == ERROR_OK && count < 128)
		ret = h417_preflight(bank, page->offset / 8192);
	if (ret != ERROR_OK)
		return ret;

	struct target *t = bank->target;
	page->is_erased = -1;
	if (count >= 128) {
		ret = h417_program(bank, data, offset, count);
	} else {
		ret = h417_begin(t, H417_PG);
		for (uint32_t i = 0; ret == ERROR_OK && i < count; i += 2) {
			ret = target_write_u16(t, H417_CODE_BASE + offset + i, le_to_h_u16(data + i));
			if (ret == ERROR_OK)
				ret = h417_wait(t, true);
			keep_alive();
		}
		ret = h417_finish(t, ret);
	}
	if (ret == ERROR_OK)
		ret = wch_compare(bank, data, offset, count);
	if (ret == ERROR_OK)
		page->is_erased = 0;
	return ret;
}

static int wch_write(struct flash_bank *bank, const uint8_t *data,
		uint32_t offset, uint32_t count)
{
	struct wch_bank *priv = bank->driver_priv;
	bool erased = priv->erased;
	priv->erased = false;
	if (!priv->application && !wch_permitted(priv, priv->allowed))
		return ERROR_FLASH_PROTECTED;
	if (!erased)
		return ERROR_FLASH_SECTOR_NOT_ERASED;
	if (!data || !count || ((offset | count) & (priv->h417 ? 1 : 3)))
		return ERROR_FLASH_DST_BREAKS_ALIGNMENT;
	if (offset >= bank->size || count > bank->size - offset)
		return ERROR_FLASH_DST_OUT_OF_BANK;
	uint32_t size = bank->sectors[0].size;
	unsigned int first = offset / size;
	unsigned int last = (offset + count - 1) / size;
	if (first < priv->first_erased || last > priv->last_erased || last >= bank->num_sectors ||
			!wch_permitted(priv, first) || !wch_permitted(priv, last))
		return ERROR_FLASH_DST_OUT_OF_BANK;
	struct wch_work work = {.total = count};
	int ret = priv->h417 ? ERROR_OK : ch582_write(bank, &work, data, offset, count);
	for (unsigned int i = last + 1; priv->h417 && i > first; i--) {
		uint32_t start = MAX(offset, bank->sectors[i - 1].offset);
		uint32_t end = MIN(offset + count, i * size);
		ret = h417_write_one(bank, &work, data + (start - offset), start, end - start, i - 1);
		if (ret != ERROR_OK) {
			LOG_ERROR("Stopped programming application sector %u", i - 1);
			break;
		}
		keep_alive();
	}
	return wch_restore(bank, &work, ret);
}

static int wch_info(struct flash_bank *bank, struct command_invocation *cmd)
{
	struct wch_bank *priv = bank->driver_priv;
	command_print_sameline(cmd, "%s CodeFlash, %" PRIu32 " KiB",
		priv->h417 ? "CH32H417" : "CH582M", bank->size / 1024);
	if ((!priv->application && priv->allowed == UINT_MAX) || (priv->h417 && bank->sectors[0].size != 8192))
		command_print_sameline(cmd, ", read-only");
	else if (priv->application)
		command_print_sameline(cmd, ", application including boot sector");
	else
		command_print_sameline(cmd, ", test sector %u only", priv->allowed);
	return ERROR_OK;
}

const struct flash_driver wch_rv_flash = {
	.name = "wch_rv",
	.usage = "application flash [non-boot sector | ERASE_AND_PROGRAM]",
	.flash_bank_command = wch_bank_command,
	.commands = wch_commands,
	.probe = wch_probe,
	.auto_probe = wch_probe,
	.read = wch_read,
	.verify = wch_verify,
	.erase_check = wch_erase_check,
	.erase = wch_erase,
	.write = wch_write,
	.info = wch_info,
};
