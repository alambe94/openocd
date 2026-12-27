// SPDX-License-Identifier: GPL-2.0-or-later
/* Windows host regression for a packet left in the data pipe by a prior
 * process. No physical probe or driver calls. Link like test-wch-rv.c. */
#include "config.h"
#include <jtag/interface.h>
#include <jtag/adapter.h>
#include <cfgmgr32.h>
#include <setupapi.h>
#include <assert.h>
#ifdef NDEBUG
#error "Offline checks require assert"
#endif

static unsigned int pending_packets, timeout_calls, regions, addr, left;
static uint8_t response;
static bool short_packet, bad_timeout;

static BOOL request(uint8_t *buf, DWORD size, DWORD *used);
#define DeviceIoControl(h, code, in, len, out, size, used, ov) request(out, size, used)
#define CloseHandle(h) ((void)0)
#define keep_alive() ((void)0)
#define alive_sleep(ms) ((void)0)
#undef LOG_ERROR
#undef LOG_WARNING
#define LOG_ERROR(...) ((void)0)
#define LOG_WARNING(...) ((void)0)
#include "../src/jtag/drivers/wchlink.c"

static BOOL request(uint8_t *buf, DWORD size, DWORD *used)
{
	*used = size;
	if (buf[2] == 2 && buf[9] == 0x0b) {
		assert(!response && size == 12 && buf[8] == 0x81 && buf[10] == 1 && buf[11] == 1);
		response = 0x0b;
	} else if (buf[2] == 1 && response == 0x0b) {
		buf[8] = 0x82;
		buf[9] = response;
		buf[10] = 1;
		buf[11] = bad_timeout ? 2 : 1;
		h_u32_to_le(buf + 4, 4);
		*used = short_packet ? 11 : 12;
		response = 0;
	} else if (buf[0] == 15) {
		unsigned int ms = timeout_calls++ ? 1500 : 60;
		for (int i = 8; i < 24; i += 4)
			assert(le_to_h_u32(buf + i) == ms);
	} else if (buf[0] == 1) {
		assert(buf[2] == 1 && size == 72 && buf[4] == 64);
		if (timeout_calls == 1 && !pending_packets) {
			*used = 8;
			h_u32_to_le(buf, bad_timeout ? 0 : WAIT_TIMEOUT);
			h_u32_to_le(buf + 4, 0);
			return TRUE;
		}
		if (timeout_calls == 1) {
			pending_packets--;
			memset(buf + 8, 0xaa, 64);
		} else {
			assert(timeout_calls == 2 && left >= 64);
			for (int j = 0; j < 64; j += 4)
				h_u32_to_be(buf + 8 + j, addr + j);
			left -= 64;
			addr += 64;
			if (short_packet)
				(*used)--;
		}
	} else if (buf[2] == 2) {
		assert(!pending_packets && timeout_calls == 2 && !response && buf[8] == 0x81);
		response = buf[9];
		if (response == 3) {
			assert(!left && buf[10] == 8);
			addr = be_to_h_u32(buf + 11);
			left = be_to_h_u32(buf + 15);
			assert(left <= 16384);
			regions++;
		} else {
			assert(response == 2 && buf[11] == 0x0c && left);
		}
	} else {
		assert(buf[2] == 1 && response);
		buf[8] = 0x82;
		buf[9] = response;
		buf[10] = 1;
		buf[11] = response == 3 ? 1 : 0x0c;
		h_u32_to_le(buf + 4, 4);
		*used = 12;
		response = 0;
	}
	h_u32_to_le(buf, 0);
	return TRUE;
}

static void start_case(void)
{
	attached = bulk_supported = true;
	chip_id = 0x4170052d;
	link_handle = (HANDLE)(uintptr_t)1;
	bound_path = _wcsdup(L"mock");
	pending_packets = timeout_calls = regions = left = 0;
	bad_timeout = short_packet = false;
}

int main(void)
{
	uint8_t data[16384 + 64];
	const uint32_t base = 0x08000000;
	start_case();
	pending_packets = 1;
	assert(wchlink_read_code(base, data, sizeof(data)) == ERROR_OK);
	assert(!pending_packets && !left && regions == 2);
	for (unsigned int i = 0; i < sizeof(data); i += 4)
		assert(le_to_h_u32(data + i) == base + i);
	assert(wchlink_read_code(base, data, 64) == ERROR_OK && timeout_calls == 2);
	assert(wchlink_read_code(base + 1, data, 64) == ERROR_FAIL);
	assert(wchlink_read_code(base + 0xf0000, data, 64) == ERROR_FAIL);
	short_packet = true;
	assert(wchlink_read_code(base, data, 64) == ERROR_FAIL && !attached);
	start_case();
	bad_timeout = true;
	assert(wchlink_read_code(base, data, 64) == ERROR_FAIL && !regions && !attached);
	start_case();
	pending_packets = 40;
	assert(wchlink_read_code(base, data, 64) == ERROR_FAIL && !regions && !attached);
	start_case();
	chip_id = 0x82000000;
	assert(wchlink_read_code(base, data, 64) == ERROR_FAIL && !timeout_calls);
	bulk_supported = false;
	assert(wchlink_read_code(base, data, 64) == ERROR_NOT_IMPLEMENTED && !timeout_calls);
	link_close();
	start_case();
	assert(link_reset_run() == ERROR_OK && !response);
	bad_timeout = true;
	assert(link_reset_run() == ERROR_FAIL && !response);
	link_close();
	start_case();
	short_packet = true;
	assert(link_reset_run() == ERROR_FAIL && !attached && !response);
	puts("PASS LinkRV bulk pipe synchronization, framing, reset and failure checks");
	return 0;
}
