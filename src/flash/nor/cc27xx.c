// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright (C) 2025 Texas Instruments Incorporated - https://www.ti.com/
//
// CC27xx debug support, adapted from TI OpenOCD ti-v1.5.0.75
// (cc27xx.c, cc_lpf3_base.c and cc_lpf3_flash.c). The bank map uses
// CFG-AP only. Use the ROM command port for reset and single-sector
// MAIN programming. No erase, configuration writes or provisioning.

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "imp.h"
#include <helper/time_support.h>
#include <helper/crc32.h>
#include <target/arm_adi_v5.h>
#include <target/cortex_m.h>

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
	const uint32_t args[] = {FLASH_API_KEY, offset};
	ret = cc27xx_main_command(bank, PROG_MAIN, args, ARRAY_SIZE(args), data);
	if (ret != ERROR_OK)
		return ret;
	uint32_t crc = ~crc32_le(CRC32_POLY_LE, UINT32_MAX, data, count);
	const uint32_t verify[] = {offset, count, crc};
	return cc27xx_main_command(bank, VERIFY_MAIN, verify, ARRAY_SIZE(verify), NULL);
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
		.mode = COMMAND_EXEC,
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
