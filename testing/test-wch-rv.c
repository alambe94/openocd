// SPDX-License-Identifier: GPL-2.0-or-later
/* Offline controller model. Use the built OpenOCD headers and static library.
 * Keep all target and adapter traffic in this process. */
#include "config.h"
#include <flash/nor/imp.h>
#include <helper/time_support.h>
#include <jtag/drivers/wchlink.h>
#include <assert.h>
#ifdef NDEBUG
#error "Offline checks require assert"
#endif

static struct target cpu = {.state = TARGET_HALTED};
static struct target second = {.state = TARGET_HALTED, .coreid = 1};
static uint8_t flash[8192];
static uint32_t mock_status, control, mock_mask, mock_cfg, address, writes, keys;
static bool unique, corrupt, timeout, drop_eop, fail_data;
static int64_t ticks;

static int read_register(struct target *t, target_addr_t addr, uint32_t *out);
static int write_register(struct target *t, target_addr_t addr, uint32_t value);
static int program(struct target *t, target_addr_t addr, uint16_t value);
static int physical_read(struct flash_bank *bank, uint8_t *data, uint32_t off, uint32_t n);
#define wchlink_flash_ready(id, exclusive) ((id) == 0x4170052d && (!(exclusive) || unique))
#define get_target(name) (&second)
#define target_type_name(t) "riscv"
#define target_poll(t) ERROR_OK
#define target_read_u8(t, addr, val) ERROR_FAIL
#define target_read_u32 read_register
#define target_write_u32 write_register
#define target_write_u16 program
#define default_flash_read physical_read
#define timeval_ms() (ticks += 101)
#define alive_sleep(ms) ((void)0)
#define keep_alive() ((void)0)
#undef LOG_ERROR
#define LOG_ERROR(...) ((void)0)
#include "../src/flash/nor/wch_rv.c"

#define LOCKED (H417_FLOCK | H417_LOCK)
#define LAST (119U * 8192)
static int read_register(struct target *t, target_addr_t addr, uint32_t *out)
{
	assert(t == &cpu);
	switch (addr) {
	case H417_CFG: *out = mock_cfg; break;
	case H417_STATUS: *out = mock_status; break;
	case H417_CTRL: *out = control; break;
	case H417_WPR: *out = mock_mask; break;
	default: abort();
	}
	return ERROR_OK;
}

static int write_register(struct target *t, target_addr_t addr, uint32_t value)
{
	assert(t == &cpu && t->state == TARGET_HALTED && second.state == TARGET_HALTED);
	writes++;
	switch (addr) {
	case H417_KEY:
		assert(value == (keys ? 0xcdef89ab : 0x45670123));
		if (++keys == 2) {
			control &= ~H417_LOCK;
			keys = 0;
		}
		break;
	case H417_CTRL:
		if (value == (H417_FLOCK | H417_PER | H417_START)) {
			assert(control == (H417_FLOCK | H417_PER) && address == H417_CODE_BASE + LAST);
			for (size_t i = 0; i < sizeof(flash); i += 2)
				h_u16_to_le(flash + i, 0xe339);
			if (corrupt)
				flash[8191] ^= 1;
			mock_status = timeout ? 1 : drop_eop ? 0 : H417_EOP;
		} else if (value != LOCKED) {
			assert(control == H417_FLOCK);
			assert(value == (H417_FLOCK | H417_PER) || value == (H417_FLOCK | H417_PG));
		}
		control = value;
		break;
	case H417_ADDR: address = value; break;
	case H417_STATUS:
		assert(value == H417_EOP);
		mock_status &= ~value;
		break;
	default: abort();
	}
	return ERROR_OK;
}

static int program(struct target *t, target_addr_t addr, uint16_t value)
{
	assert(t == &cpu && control == (H417_FLOCK | H417_PG));
	assert(addr >= H417_CODE_BASE + LAST && addr <= H417_CODE_BASE + LAST + 8190);
	if (fail_data)
		return ERROR_FAIL;
	h_u16_to_le(flash + (addr - (H417_CODE_BASE + LAST)), value ^ corrupt);
	mock_status = H417_EOP;
	return ERROR_OK;
}

static int physical_read(struct flash_bank *bank, uint8_t *data, uint32_t off, uint32_t n)
{
	assert(bank->base == H417_CODE_BASE && off >= LAST && n <= bank->size - off);
	memcpy(data, flash + (off - LAST), n);
	return ERROR_OK;
}

int main(void)
{
	struct wch_bank priv = {.h417 = true, .allowed = 119};
	struct flash_bank b = {.driver_priv = &priv, .target = &cpu, .base = H417_CODE_BASE};
	const uint8_t data[] = {0x12, 0x34, 0x56, 0x78};
	control = LOCKED;
	mock_cfg = H417_DUAL;
	mock_mask = UINT32_MAX;
	assert(wch_probe(&b) == ERROR_OK && b.num_sectors == 120 && b.size == 0xf0000);
	assert(wch_erase(&b, 119, 119) == ERROR_FLASH_PROTECTED);
	unique = true;
	assert(wch_erase(&b, 118, 118) == ERROR_FLASH_PROTECTED);
	assert(wch_compare(&b, data, b.size - 2, 4) == ERROR_FLASH_DST_OUT_OF_BANK);
	assert(wch_compare(&b, data, b.size + 1, 0) == ERROR_FLASH_DST_OUT_OF_BANK);
	assert(wch_compare(&b, NULL, LAST, 3) == ERROR_FLASH_DST_BREAKS_ALIGNMENT);
	assert(wch_erase(&b, 0, 119) == ERROR_FLASH_SECTOR_INVALID);
	assert(wch_write(&b, data, LAST, 4) == ERROR_FLASH_SECTOR_NOT_ERASED);
	second.state = TARGET_RUNNING;
	assert(wch_erase(&b, 119, 119) == ERROR_TARGET_NOT_HALTED);
	second.state = TARGET_HALTED;
	mock_mask &= ~BIT(31);
	assert(wch_erase(&b, 119, 119) == ERROR_FLASH_PROTECTED);
	mock_mask = UINT32_MAX;
	mock_cfg = 0;
	assert(wch_erase(&b, 119, 119) == ERROR_FLASH_BANK_INVALID);
	mock_cfg = H417_DUAL;
	mock_status = H417_WRPERR;
	assert(wch_erase(&b, 119, 119) == ERROR_FLASH_PROTECTED);
	assert(writes == 0);
	mock_status = 0;
	corrupt = true;
	assert(wch_erase(&b, 119, 119) == ERROR_FLASH_SECTOR_NOT_ERASED && control == LOCKED);
	corrupt = false;
	timeout = true;
	assert(wch_erase(&b, 119, 119) == ERROR_TARGET_TIMEOUT && control == LOCKED);
	timeout = false;
	mock_status = 0;
	drop_eop = true;
	assert(wch_erase(&b, 119, 119) == ERROR_FLASH_OPERATION_FAILED && control == LOCKED);
	drop_eop = false;
	assert(wch_erase(&b, 119, 119) == ERROR_OK);
	assert(wch_write(&b, data, b.size - 2, 4) == ERROR_FLASH_DST_OUT_OF_BANK);
	assert(wch_erase(&b, 119, 119) == ERROR_OK);
	assert(wch_write(&b, data, LAST + 1, 4) == ERROR_FLASH_DST_BREAKS_ALIGNMENT);
	assert(wch_erase(&b, 119, 119) == ERROR_OK);
	assert(wch_write(&b, data, LAST, UINT32_MAX - 1) == ERROR_FLASH_DST_OUT_OF_BANK);
	assert(wch_erase(&b, 119, 119) == ERROR_OK);
	flash[0] = 0;
	assert(wch_write(&b, data, LAST, 4) == ERROR_FLASH_SECTOR_NOT_ERASED);
	assert(wch_erase(&b, 119, 119) == ERROR_OK);
	fail_data = true;
	assert(wch_write(&b, data, LAST, 4) != ERROR_OK && control == LOCKED);
	fail_data = false;
	assert(wch_erase(&b, 119, 119) == ERROR_OK);
	corrupt = true;
	assert(wch_write(&b, data, LAST, 4) == ERROR_FLASH_OPERATION_FAILED && control == LOCKED);
	corrupt = false;
	assert(wch_erase(&b, 119, 119) == ERROR_OK);
	assert(wch_write(&b, data, b.size - 4, 4) == ERROR_OK && control == LOCKED);
	assert(!memcmp(flash + 8188, data, 4));
	assert(wch_write(&b, data, LAST, 4) == ERROR_FLASH_SECTOR_NOT_ERASED);
	assert(wch_compare(&b, data, b.size - 4, 4) == ERROR_OK);
	assert(wch_erase(&b, 119, 119) == ERROR_OK);
	unique = false;
	assert(wch_write(&b, data, LAST, 4) == ERROR_FLASH_PROTECTED);
	priv.h417 = false;
	assert(wch_erase(&b, 119, 119) == ERROR_FLASH_PROTECTED);
	assert(wch_write(&b, data, LAST, 4) == ERROR_FLASH_PROTECTED);
	free(b.sectors);
	puts("PASS LinkRV offline flash transaction checks");
	return 0;
}
