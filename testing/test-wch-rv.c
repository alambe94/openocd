// SPDX-License-Identifier: GPL-2.0-or-later
/* Offline controller model. Use the built OpenOCD headers and static library.
 * Keep all target and adapter traffic in this process. */
#include "config.h"
#include <flash/nor/imp.h>
#include <helper/time_support.h>
#include <jtag/drivers/wchlink.h>
#include <assert.h>
#include <target/algorithm.h>
#include <target/riscv/riscv.h>
#ifdef NDEBUG
#error "Offline checks require assert"
#endif

static struct target cpu = {.state = TARGET_HALTED};
static struct target second = {.state = TARGET_HALTED, .coreid = 1};
static uint8_t flash[8192];
static uint32_t ch582_base;
static unsigned int erased_at[2], erased_count;
static uint32_t mock_status, control, mock_mask, mock_cfg, mock_address, writes, keys;
static bool serial_matches, corrupt, timeout, drop_eop, fail_data;
static int64_t ticks;

static int read_register(struct target *t, target_addr_t addr, uint32_t *out);
static int write_register(struct target *t, target_addr_t addr, uint32_t value);
static int program(struct target *t, target_addr_t addr, uint16_t value);
static int physical_read(struct flash_bank *bank, uint8_t *data, uint32_t off, uint32_t n);
#define wchlink_flash_ready(id, programming) ((id) == selected_id && (!(programming) || serial_matches))
#define get_target(name) (&second)
#define target_type_name(t) "riscv"
#define target_poll(t) ERROR_OK
static uint32_t selected_id = 0x4170052d;
static uint8_t ram[6144], hram[2304];
static unsigned int requests, fail_request, drop_after, corrupt_request, lose_word, silent_after;
static int bulk_result;
static unsigned int scan_count, dmi_bytes, saved_size;
static unsigned int worker_uploads, ram_restores, hram_restores;
static bool corrupt_middle, stale_scan, damage_scan_restore, damage_scan_load, damage_edge;
static int bulk_read(uint32_t addr, uint8_t *data, uint32_t count);
#define wchlink_read_code bulk_read
static bool damage_loader, damage_restore, reject_worker;
static int read_chip_byte(struct target *t, target_addr_t addr, uint8_t *val);
static int read_ram(struct target *t, target_addr_t addr, uint32_t n, uint8_t *dest);
static int write_ram(struct target *t, target_addr_t addr, uint32_t n, const uint8_t *src);
static int run_worker(struct target *t, int n, struct reg_param *params, target_addr_t entry,
		target_addr_t exit_point);
#define target_read_u8 read_chip_byte
#define target_read_buffer read_ram
#define target_write_buffer write_ram
static int start_worker(struct target *t, struct reg_param *params, target_addr_t entry);
static int wait_worker(struct target *t, struct reg_param *params, target_addr_t exit_point);
#define target_start_algorithm(t, nm, mp, nr, rp, pc, end, arch) \
	((void)(arch), assert((nr) == 5 && (end) == (pc) + 4), start_worker(t, rp, pc))
#define target_wait_algorithm(t, nm, mp, nr, rp, end, ms, arch) \
	((void)(arch), wait_worker(t, rp, end))
#define riscv_info(t) (&link_info)
static int link_write(struct target *t, uint32_t address, uint32_t value);
static int link_read(struct target *t, uint32_t *value, uint32_t address);
static struct {
	int (*dmi_write)(struct target *t, uint32_t address, uint32_t value);
	int (*dmi_read)(struct target *t, uint32_t *value, uint32_t address);
} link_info = {link_write, link_read};
#define target_run_algorithm(t, nm, mp, nr, rp, pc, end, ms, arch) \
	((void)(arch), run_worker(t, nr, rp, pc, end))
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
			assert(control == (H417_FLOCK | H417_PER) && mock_address == H417_CODE_BASE + LAST);
			for (size_t i = 0; i < sizeof(flash); i += 2)
				h_u16_to_le(flash + i, 0xe339);
			if (corrupt)
				flash[8191] ^= 1;
			if (corrupt_middle)
				flash[4096] ^= 1;
			mock_status = timeout ? 1 : drop_eop ? 0 : H417_EOP;
		} else if (value != LOCKED) {
			assert(control == H417_FLOCK);
			assert(value == (H417_FLOCK | H417_PER) || value == (H417_FLOCK | H417_PG));
		}
		control = value;
		break;
	case H417_ADDR: mock_address = value; break;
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
	dmi_bytes += n;
	if (!bank->base) {
		assert(off >= ch582_base && off < CH582_CODE_SIZE && n <= CH582_CODE_SIZE - off);
		assert(off - ch582_base <= sizeof(flash) - n);
		memcpy(data, flash + (off - ch582_base), n);
		return ERROR_OK;
	}
	assert(bank->base == H417_CODE_BASE && off >= LAST && n <= bank->size - off);
	memcpy(data, flash + (off - LAST), n);
	if (damage_edge)
		data[0] ^= 1;
	return ERROR_OK;
}

static int bulk_read(uint32_t addr, uint8_t *data, uint32_t count)
{
	assert(selected_id == 0x4170052d && addr == H417_CODE_BASE + LAST && count == 512);
	memcpy(data, flash, count);
	return bulk_result;
}

#define CH582_LAST (CH582_CODE_SIZE - 4096)
static int read_chip_byte(struct target *t, target_addr_t addr, uint8_t *val)
{
	assert(t == &cpu && selected_id == 0x82000000);
	assert(addr == 0x40001041 || addr == 0x40001044);
	*val = addr == 0x40001041 ? 0x82 : mock_cfg;
	return ERROR_OK;
}

static int read_ram(struct target *t, target_addr_t addr, uint32_t n, uint8_t *dest)
{
	if (addr == H417_RAM) {
		assert(t == &cpu && n <= sizeof(hram));
		memcpy(dest, hram, n);
		return ERROR_OK;
	}
	assert(t == &cpu && addr >= CH582_RAM && addr < CH582_RAM + sizeof(ram));
	assert(n <= sizeof(ram) - (addr - CH582_RAM));
	if (addr == CH582_RAM && n > CH582_CODE)
		saved_size = n;
	memcpy(dest, ram + (addr - CH582_RAM), n);
	return ERROR_OK;
}

static int write_ram(struct target *t, target_addr_t addr, uint32_t n, const uint8_t *src)
{
	assert(t == &cpu && t->state == TARGET_HALTED);
	if (addr == H417_RAM || addr == H417_RAM + H417_BUFFER) {
		assert(n <= sizeof(hram) - (addr - H417_RAM));
		memcpy(hram + (addr - H417_RAM), src, n);
		if (n == sizeof(hram))
			hram_restores++;
		if (n < 128 && (scan_count ? damage_scan_restore : damage_scan_load)) {
			hram[0] ^= 1;
			damage_scan_load = false;
		}
		if ((n == sizeof(hram) && damage_restore) || (n >= 128 && n < H417_BUFFER && damage_loader))
			hram[0] ^= 1;
		return ERROR_OK;
	}
	assert(addr == CH582_RAM);
	assert(n <= sizeof(ram));
	memcpy(ram, src, n);
	if (n > CH582_CODE)
		ram_restores++;
	else
		worker_uploads++;
	if ((n > CH582_CODE && damage_restore) || (n <= CH582_CODE && damage_loader))
		ram[0] ^= 1;
	return ERROR_OK;
}

static int run_worker(struct target *t, int n, struct reg_param *params,
		target_addr_t entry, target_addr_t exit_point)
{
	if (entry == H417_RAM) {
		assert(t == &cpu && t->state == TARGET_HALTED && second.state == TARGET_HALTED);
		assert(n == 4 && exit_point == entry + 4 && serial_matches);
		uint32_t addr = buf_get_u32(params[0].value, 0, 32);
		uint32_t size = buf_get_u32(params[1].value, 0, 32);
		assert(buf_get_u32(params[2].value, 0, 32) == H417_RAM + H417_BUFFER);
		assert(buf_get_u32(params[3].value, 0, 32) == H417_CODE_BASE + LAST);
		if (!size) {
			assert(addr == H417_CODE_BASE + LAST && control == LOCKED);
			scan_count++;
			if (stale_scan)
				return ERROR_OK;
			uint32_t result = 0xe339e339;
			for (size_t j = 0; j < sizeof(flash); j += 4) {
				if (le_to_h_u32(flash + j) != 0xe339e339)
					result = 3;
			}
			buf_set_u32(params[0].value, 0, 32, result);
			return ERROR_OK;
		}
		assert(control == (H417_FLOCK | H417_PG));
		assert(addr >= H417_CODE_BASE + LAST && size <= H417_CHUNK);
		assert(addr + size <= H417_CODE_BASE + LAST + sizeof(flash));
		if (!reject_worker) {
			memcpy(flash + (addr - H417_CODE_BASE - LAST), hram + H417_BUFFER, size);
			if (corrupt)
				flash[addr - H417_CODE_BASE - LAST] ^= 1;
		}
		buf_set_u32(params[0].value, 0, 32, reject_worker);
		return ERROR_OK;
	}
	abort();
}

/* Model of the running worker in contrib/loaders/flash/ch582/code.c. */
static struct {
	unsigned int op, words;
	uint32_t empty, answer, status, crc;
	bool running;
	uint32_t in[2 + 1024 + 2];
} worker_model;

static void worker_stop(uint32_t status)
{
	worker_model.running = false;
	worker_model.status = status;
	if (status)
		worker_model.answer |= status;
}

static int start_worker(struct target *t, struct reg_param *params, target_addr_t entry)
{
	assert(t == &cpu && t->state == TARGET_HALTED && entry == CH582_RAM && serial_matches);
	assert(buf_get_u32(params[3].value, 0, 32) == CH582_RAM + CH582_BUFFER);
	assert(buf_get_u32(params[4].value, 0, 32) == CH582_RAM + CH582_BUFFER);
	uint32_t a1 = buf_get_u32(params[1].value, 0, 32);
	uint32_t length = buf_get_u32(params[2].value, 0, 32);
	worker_model.op = buf_get_u32(params[0].value, 0, 32);
	worker_model.words = 0;
	worker_model.empty = a1;
	worker_model.status = 0;
	worker_model.answer = CH582_LINK_ANSWER;
	worker_model.running = worker_model.op >= CH582_ERASE;
	requests = 0;
	if (reject_worker)
		worker_stop(1);
	if (worker_model.op == CH582_CRC_DATA)
		worker_model.crc = 0x12345678;
	if (worker_model.op == CH582_CRC_CODE && a1 >= ch582_base && length <= sizeof(flash) &&
			a1 - ch582_base <= sizeof(flash) - length)
		worker_model.crc = ~crc32_le(CRC32_POLY_LE, ~0U, flash + (a1 - ch582_base), length);
	t->state = TARGET_DEBUG_RUNNING;
	return ERROR_OK;
}

static int wait_worker(struct target *t, struct reg_param *params, target_addr_t exit_point)
{
	assert(t->state == TARGET_DEBUG_RUNNING && exit_point == CH582_RAM + 4);
	if (worker_model.running)
		worker_stop(5); /* Its own timeout */
	t->state = TARGET_HALTED;
	buf_set_u32(params[0].value, 0, 32, worker_model.status);
	buf_set_u32(params[1].value, 0, 32, worker_model.crc);
	return ERROR_OK;
}

static uint32_t sector_is_blank(uint32_t offset)
{
	offset -= offset % 4096;
	for (size_t i = 0; i < 4096; i += 4) {
		if (le_to_h_u32(flash + offset + i) != 0xf3f9bda9)
			return 3;
	}
	return 0;
}

static uint32_t worker_erase(void)
{
	uint32_t offset = worker_model.in[0] - ch582_base;
	assert(worker_model.in[1] == ~worker_model.in[0]);
	assert(!(offset % 4096) && offset < sizeof(flash));
	writes++;
	if (erased_count < 2)
		erased_at[erased_count++] = offset;
	for (size_t i = 0; i < 4096; i += 4)
		h_u32_to_le(flash + offset + i, 0xf3f9bda9);
	flash[offset] ^= corrupt;
	flash[offset + 2048] ^= corrupt_middle;
	return sector_is_blank(offset);
}

static uint32_t worker_write(void)
{
	uint32_t offset = worker_model.in[0] - ch582_base, length = worker_model.in[1];
	assert(length && !((offset | length) & 3) && length <= 4096 - offset % 4096);
	assert(offset < sizeof(flash) && length <= sizeof(flash) - offset);
	uint8_t bytes[8 + 4096];
	for (unsigned int i = 0; i < 2 + length / 4; i++)
		h_u32_to_le(bytes + 4 * i, worker_model.in[i]);
	if (requests == corrupt_request)
		bytes[8] ^= 1;
	memcpy(ram + CH582_BUFFER, bytes + 8, length);
	const uint32_t *crc = &worker_model.in[2 + length / 4];
	assert(crc[0] < 0x10000 && crc[1] < 0x10000);
	if (~crc32_le(CRC32_POLY_LE, ~0U, bytes, 8 + length) != (crc[0] | crc[1] << 16))
		return 6;
	if (sector_is_blank(offset))
		return 3;
	writes++;
	memcpy(flash + offset, bytes + 8, length);
	flash[offset] ^= corrupt;
	return corrupt ? 7 : 0;
}

static int link_write(struct target *t, uint32_t address, uint32_t value)
{
	if (t->state == TARGET_HALTED) {
		assert(address == DM_DATA1 && !value);
		worker_model.answer = 0;
		return ERROR_OK;
	}
	assert(address == DM_DATA0 && worker_model.running && value != worker_model.empty);
	static unsigned int sent;
	if (lose_word && ++sent == lose_word)
		return ERROR_OK;
	if (!lose_word)
		sent = 0;
	if (!worker_model.words && value == CH582_LINK_END) {
		worker_stop(0);
		return ERROR_OK;
	}
	assert(worker_model.words < ARRAY_SIZE(worker_model.in));
	worker_model.in[worker_model.words++] = value;
	bool erase = worker_model.op == CH582_ERASE;
	if (worker_model.words < 2 || (!erase && worker_model.words < 4 + worker_model.in[1] / 4))
		return ERROR_OK;
	worker_model.words = 0;
	requests++;
	uint32_t status = requests == fail_request ? 1 : erase ? worker_erase() : worker_write();
	if (requests == drop_after)
		serial_matches = false;
	if (requests != silent_after)
		worker_model.answer += 0x100;
	if (status)
		worker_stop(status);
	return ERROR_OK;
}

static int link_read(struct target *t, uint32_t *value, uint32_t address)
{
	assert(t->state == TARGET_DEBUG_RUNNING && address == DM_DATA1);
	*value = worker_model.answer;
	return ERROR_OK;
}

static void check_ch582(void)
{
	ch582_base = CH582_LAST;
	struct wch_bank priv = {.allowed = 111};
	struct flash_bank b = {.driver_priv = &priv, .target = &cpu, .size = CH582_CODE_SIZE};
	uint8_t original[sizeof(ram)];
	const uint8_t data[256] = {0x51, 0x23, 0x41, 0x42};
	memset(ram, 0x3c, sizeof(ram));
	memcpy(original, ram, sizeof(ram));
	selected_id = 0x82000000;
	serial_matches = true;
	writes = 0;
	mock_cfg = 1;
	assert(wch_probe(&b) == ERROR_OK && b.num_sectors == 112);
	assert(wch_erase(&b, 0, 0) == ERROR_FLASH_PROTECTED);
	assert(wch_erase(&b, 110, 110) == ERROR_FLASH_PROTECTED);
	assert(wch_erase(&b, 111, 112) == ERROR_FLASH_SECTOR_INVALID);
	assert(wch_write(&b, data, CH582_LAST, 4) == ERROR_FLASH_SECTOR_NOT_ERASED);
	serial_matches = false;
	assert(wch_erase(&b, 111, 111) == ERROR_FLASH_PROTECTED);
	serial_matches = true;
	mock_cfg = 0x11;
	assert(wch_erase(&b, 111, 111) == ERROR_FLASH_PROTECTED);
	mock_cfg = 1;
	damage_loader = true;
	assert(wch_erase(&b, 111, 111) == ERROR_FLASH_OPERATION_FAILED);
	damage_loader = false;
	reject_worker = true;
	assert(wch_erase(&b, 111, 111) == ERROR_FLASH_OPERATION_FAILED);
	reject_worker = false;
	assert(!writes && !memcmp(original, ram, sizeof(ram)));
	uint32_t crc = 0;
	assert(ch582_checksum(&b, CH582_CRC_DATA, 0, 0, &crc) == ERROR_OK);
	assert(crc == 0x12345678 && !writes);
	damage_restore = true;
	assert(ch582_checksum(&b, CH582_CRC_DATA, 0, 0, &crc) == ERROR_FLASH_OPERATION_FAILED);
	damage_restore = false;
	memcpy(ram, original, sizeof(ram));
	corrupt = true;
	assert(wch_erase(&b, 111, 111) == ERROR_FLASH_SECTOR_NOT_ERASED);
	corrupt = false;
	assert(wch_erase(&b, 111, 111) == ERROR_OK);
	corrupt_middle = true;
	assert(wch_erase(&b, 111, 111) == ERROR_FLASH_SECTOR_NOT_ERASED && !priv.erased);
	corrupt_middle = false;
	/* A silent worker is not a finished one. */
	silent_after = 1;
	assert(wch_erase(&b, 111, 111) == ERROR_TARGET_TIMEOUT && !priv.erased);
	silent_after = 0;
	dmi_bytes = 0;
	assert(wch_erase(&b, 111, 111) == ERROR_OK);
	assert(dmi_bytes == 128 && saved_size == CH582_BUFFER);
	assert(wch_write(&b, data, CH582_LAST + 2, 4) == ERROR_FLASH_DST_BREAKS_ALIGNMENT);
	assert(wch_erase(&b, 111, 111) == ERROR_OK);
	assert(wch_write(&b, data, CH582_LAST + 252, 8) == ERROR_OK && requests == 1);
	assert(!memcmp(flash + 252, data, 8) && saved_size == CH582_BUFFER + CH582_SECTOR);
	assert(!memcmp(original, ram, sizeof(ram)));
	assert(wch_erase(&b, 111, 111) == ERROR_OK);
	flash[4095] ^= 1;
	writes = 0;
	assert(wch_write(&b, data, CH582_LAST, 4) == ERROR_FLASH_SECTOR_NOT_ERASED && !writes);
	assert(!memcmp(original, ram, sizeof(ram)));

	/* Corrupt or lost words must not program anything. */
	uint8_t whole[4096];
	for (unsigned int i = 0; i < sizeof(whole); i++)
		whole[i] = i * 3 + i / 256;
	assert(wch_erase(&b, 111, 111) == ERROR_OK);
	writes = 0;
	corrupt_request = 1;
	assert(wch_write(&b, whole, CH582_LAST, sizeof(whole)) == ERROR_FLASH_OPERATION_FAILED);
	corrupt_request = 0;
	assert(!writes && !sector_is_blank(0) && !memcmp(original, ram, sizeof(ram)));
	assert(wch_write(&b, whole, CH582_LAST, sizeof(whole)) == ERROR_FLASH_SECTOR_NOT_ERASED);
	assert(wch_erase(&b, 111, 111) == ERROR_OK);
	writes = 0;
	lose_word = 500;
	assert(wch_write(&b, whole, CH582_LAST, sizeof(whole)) == ERROR_TARGET_TIMEOUT);
	lose_word = 0;
	assert(!writes && !sector_is_blank(0) && !memcmp(original, ram, sizeof(ram)));
	assert(cpu.state == TARGET_HALTED);
	assert(wch_erase(&b, 111, 111) == ERROR_OK);
	corrupt = true;
	assert(wch_write(&b, whole, CH582_LAST, sizeof(whole)) == ERROR_FLASH_OPERATION_FAILED);
	corrupt = false;
	assert(!memcmp(original, ram, sizeof(ram)));

	/* The empty marker never appears in the data. */
	assert(wch_erase(&b, 111, 111) == ERROR_OK);
	h_u32_to_le(whole + 4000, 0x10000001);
	h_u32_to_le(whole, 0x10000002);
	assert(ch582_empty_marker(whole, sizeof(whole)) == 0x10000003);
	assert(wch_write(&b, whole, CH582_LAST, sizeof(whole)) == ERROR_OK && requests == 1);
	assert(worker_model.empty == 0x10000003);
	assert(!memcmp(flash, whole, sizeof(whole)) && !memcmp(original, ram, sizeof(ram)));
	assert(wch_erase(&b, 111, 111) == ERROR_OK);
	assert(wch_write(&b, whole, CH582_LAST, 4100) == ERROR_FLASH_DST_OUT_OF_BANK);
	assert(wch_erase(&b, 111, 111) == ERROR_OK);
	assert(wch_write(&b, data, CH582_CODE_SIZE - 4, 8) == ERROR_FLASH_DST_OUT_OF_BANK);
	assert(wch_erase(&b, 111, 111) == ERROR_OK);
	assert(wch_write(&b, data, CH582_CODE_SIZE - 256, sizeof(data)) == ERROR_OK);
	assert(!memcmp(flash + 4096 - 256, data, 256));
	assert(wch_write(&b, data, CH582_LAST, 4) == ERROR_FLASH_SECTOR_NOT_ERASED);
	assert(!memcmp(original, ram, sizeof(ram)));
	/* The explicit application profile can span two sectors. Keep the
	 * boot sector intact on failure in the higher-address sector. */
	ch582_base = 0;
	priv.allowed = UINT_MAX;
	assert(wch_erase(&b, 0, 1) != ERROR_OK);
	priv.application = true;
	erased_count = 0;
	assert(wch_erase(&b, 0, 112) != ERROR_OK && !erased_count);
	assert(wch_erase(&b, 1, 0) != ERROR_OK && !erased_count);
	fail_request = 1;
	assert(wch_erase(&b, 0, 1) == ERROR_FLASH_OPERATION_FAILED && !erased_count && !priv.erased);
	fail_request = 0;
	drop_after = 1;
	assert(wch_erase(&b, 0, 1) == ERROR_FLASH_PROTECTED && erased_count == 1 && !priv.erased);
	drop_after = 0;
	serial_matches = true;
	erased_count = 0;
	assert(wch_erase(&b, 0, 1) == ERROR_OK && erased_count == 2);
	assert(erased_at[0] == 4096 && erased_at[1] == 0);
	assert(wch_write(&b, data, 8192, 4) == ERROR_FLASH_DST_OUT_OF_BANK);
	assert(wch_write(&b, data, 0, 4) == ERROR_FLASH_SECTOR_NOT_ERASED);
	assert(wch_erase(&b, 0, 1) == ERROR_OK);
	assert(wch_write(&b, data, 0, UINT32_MAX - 3) == ERROR_FLASH_DST_OUT_OF_BANK);
	assert(wch_erase(&b, 0, 1) == ERROR_OK);
	fail_request = 1;
	assert(wch_write(&b, data, 4092, 8) == ERROR_FLASH_OPERATION_FAILED);
	assert(requests == 1 && le_to_h_u32(flash + 4092) == 0xf3f9bda9);
	fail_request = 0;
	assert(wch_write(&b, data, 4092, 8) == ERROR_FLASH_SECTOR_NOT_ERASED);
	assert(wch_erase(&b, 0, 1) == ERROR_OK);
	assert(wch_write(&b, data, 4092, 8) == ERROR_OK && !memcmp(flash + 4092, data, 8));
	assert(wch_erase(&b, 0, 1) == ERROR_OK);
	uint8_t two[8192];
	for (unsigned int j = 0; j < sizeof(two); j++)
		two[j] = j * 5 + j / 4096;
	worker_uploads = ram_restores = 0;
	assert(wch_write(&b, two, 0, sizeof(two)) == ERROR_OK && !memcmp(two, flash, sizeof(two)));
	assert(worker_uploads == 1 && ram_restores == 1);
	/* Verification checks every byte on the target and both ends here. */
	dmi_bytes = 0;
	assert(wch_verify(&b, two, 0, sizeof(two)) == ERROR_OK && dmi_bytes == 128);
	flash[4000] ^= 1;
	assert(wch_verify(&b, two, 0, sizeof(two)) == ERROR_FLASH_OPERATION_FAILED);
	flash[4000] ^= 1;
	assert(wch_verify(&b, two, 4, 256) == ERROR_FLASH_OPERATION_FAILED);
	assert(wch_verify(&b, two + 4, 4, 256) == ERROR_OK);
	assert(wch_verify(&b, two, CH582_CODE_SIZE - 512, 1024) == ERROR_FLASH_DST_OUT_OF_BANK);
	assert(wch_erase(&b, 0, 1) == ERROR_OK);
	/* The higher sector is complete before the boot sector starts. */
	fail_request = 2;
	assert(wch_write(&b, two, 0, 4100) == ERROR_FLASH_OPERATION_FAILED);
	assert(!memcmp(two + 4096, flash + 4096, 4) && !sector_is_blank(0));
	assert(!memcmp(original, ram, sizeof(ram)) && !priv.erased);
	fail_request = 0;
	assert(wch_erase(&b, 0, 1) == ERROR_OK);
	drop_after = 1;
	assert(wch_write(&b, two, 0, sizeof(two)) == ERROR_FLASH_PROTECTED);
	assert(requests == 1 && !sector_is_blank(0) && !memcmp(original, ram, sizeof(ram)));
	drop_after = 0;
	serial_matches = true;
	damage_restore = true;
	assert(wch_erase(&b, 0, 1) == ERROR_FLASH_OPERATION_FAILED && !priv.erased);
	assert(wch_write(&b, two, 0, 4100) == ERROR_FLASH_SECTOR_NOT_ERASED);
	damage_restore = false;
	memcpy(ram, original, sizeof(ram));
	assert(wch_erase(&b, 0, 1) == ERROR_OK);
	assert(wch_write(&b, two, 0, 4100) == ERROR_OK && !memcmp(two, flash, 4100));
	assert(!memcmp(original, ram, sizeof(ram)));
	free(b.sectors);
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
	serial_matches = true;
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
	corrupt_middle = true;
	assert(wch_erase(&b, 119, 119) == ERROR_FLASH_SECTOR_NOT_ERASED && !priv.erased);
	corrupt_middle = false;
	stale_scan = true;
	assert(wch_erase(&b, 119, 119) == ERROR_FLASH_OPERATION_FAILED && !priv.erased);
	stale_scan = false;
	damage_edge = true;
	assert(wch_erase(&b, 119, 119) == ERROR_FLASH_SECTOR_NOT_ERASED && !priv.erased);
	damage_edge = false;
	scan_count = 0;
	damage_scan_load = true;
	assert(wch_erase(&b, 119, 119) == ERROR_FLASH_OPERATION_FAILED && !priv.erased && !scan_count);
	damage_scan_load = false;
	damage_scan_restore = true;
	assert(wch_erase(&b, 119, 119) == ERROR_FLASH_OPERATION_FAILED && !priv.erased);
	damage_scan_restore = false;
	dmi_bytes = scan_count = 0;
	assert(wch_erase(&b, 119, 119) == ERROR_OK);
	assert(scan_count == 1 && dmi_bytes == 128);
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
	serial_matches = false;
	assert(wch_write(&b, data, LAST, 4) == ERROR_FLASH_PROTECTED);
	serial_matches = true;
	uint8_t pattern[H417_CHUNK + 128], sample[512];
	for (unsigned int i = 0; i < sizeof(pattern); i++)
		pattern[i] = i * 17 + i / 256;
	memset(hram, 0x73, sizeof(hram));
	assert(wch_read(&b, sample, LAST, sizeof(sample)) == ERROR_OK && !memcmp(sample, flash, sizeof(sample)));
	sample[0] ^= 1;
	assert(check_bulk_edges(&b, sample, LAST, sizeof(sample)) == ERROR_FAIL);
	sample[0] ^= 1;
	sample[511] ^= 1;
	assert(check_bulk_edges(&b, sample, LAST, sizeof(sample)) == ERROR_FAIL);
	bulk_result = ERROR_FAIL;
	assert(wch_read(&b, sample, LAST, sizeof(sample)) == ERROR_FAIL);
	bulk_result = ERROR_NOT_IMPLEMENTED;
	assert(wch_read(&b, sample, LAST, sizeof(sample)) == ERROR_OK && !memcmp(flash, sample, sizeof(sample)));
	assert(wch_erase(&b, 119, 119) == ERROR_OK);
	flash[4444] ^= 1;
	assert(wch_write(&b, pattern, LAST, 2048) == ERROR_FLASH_SECTOR_NOT_ERASED && control == LOCKED);
	assert(wch_erase(&b, 119, 119) == ERROR_OK);
	damage_loader = true;
	assert(wch_write(&b, pattern, LAST, 2048) == ERROR_FLASH_OPERATION_FAILED && control == LOCKED);
	damage_loader = false;
	assert(wch_erase(&b, 119, 119) == ERROR_OK);
	reject_worker = true;
	assert(wch_write(&b, pattern, LAST, 2048) == ERROR_FLASH_OPERATION_FAILED && control == LOCKED);
	reject_worker = false;
	assert(wch_erase(&b, 119, 119) == ERROR_OK);
	corrupt = true;
	assert(wch_write(&b, pattern, LAST, 2048) == ERROR_FLASH_OPERATION_FAILED && control == LOCKED);
	corrupt = false;
	assert(wch_erase(&b, 119, 119) == ERROR_OK);
	hram_restores = 0;
	assert(wch_write(&b, pattern, LAST, sizeof(pattern)) == ERROR_OK && control == LOCKED);
	assert(hram_restores == 1);
	assert(!memcmp(flash, pattern, sizeof(pattern)));
	for (unsigned int i = 0; i < sizeof(hram); i++)
		assert(hram[i] == 0x73);
	assert(wch_erase(&b, 119, 119) == ERROR_OK);
	priv.application = true;
	priv.allowed = UINT_MAX;
	assert(wch_erase(&b, 119, 120) != ERROR_OK);
	assert(wch_erase(&b, 119, 119) == ERROR_OK);
	assert(wch_write(&b, pattern, LAST, sizeof(pattern)) == ERROR_OK);
	assert(wch_erase(&b, 119, 119) == ERROR_OK);
	priv.application = false;
	priv.allowed = 119;
	damage_restore = true;
	assert(wch_write(&b, pattern, LAST, 2048) == ERROR_FLASH_OPERATION_FAILED && control == LOCKED);
	damage_restore = false;
	serial_matches = false;
	priv.h417 = false;
	assert(wch_erase(&b, 119, 119) == ERROR_FLASH_PROTECTED);
	assert(wch_write(&b, data, LAST, 4) == ERROR_FLASH_PROTECTED);
	free(b.sectors);
	check_ch582();
	puts("PASS LinkRV offline flash transaction checks");
	return 0;
}
