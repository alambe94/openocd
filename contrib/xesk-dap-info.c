// SPDX-License-Identifier: GPL-2.0-or-later
/* Probe-only exercise of the actual transport, including nonblocking reads.
 * In a configured MinGW tree, build with
 * gcc -DHAVE_CONFIG_H -I. -Isrc -Ijimtcl contrib/xesk-dap-info.c -lwinusb -lcfgmgr32 -o dap-info.exe
 * Usage: dap-info.exe 5|6 [serial]
 */
#include "config.h"
#include <helper/system.h>
#include <helper/log.h>
#include <jtag/adapter.h>
#include "jtag/drivers/cmsis_dap.h"

static int number;
int cmsis_dap_usb_get_interface(void)
{
	return number;
}

const char *adapter_usb_get_location(void)
{
	return NULL;
}

#undef LOG_ERROR
#undef LOG_INFO
#define LOG_ERROR(...) do { fprintf(stderr, __VA_ARGS__); fputc('\n', stderr); } while (0)
#define LOG_INFO(...) LOG_ERROR(__VA_ARGS__)
#include "../src/jtag/drivers/cmsis_dap_winusb.c"

int main(int argc, char **argv)
{
	if ((argc != 2 && argc != 3) || (strcmp(argv[1], "5") && strcmp(argv[1], "6")))
		return 2;
	number = argv[1][0] - '0';
	struct cmsis_dap dap = {0};
	uint16_t vids[] = {0x1209, 0}, pids[] = {3, 0};
	const struct cmsis_dap_backend *backend = &cmsis_dap_winusb_backend;
	if (backend->open(&dap, vids, pids, argv[2]) != ERROR_OK)
		return 1;
	int result = 1;
	for (int i = 0; i < 100; i++) {
		dap.command[0] = 0;
		dap.command[1] = 3;
		if (backend->write(&dap, 2, 1000) != ERROR_OK)
			goto done;
		int n = backend->read(&dap, 1000, CMSIS_DAP_NON_BLOCKING);
		if (n == 0)
			n = backend->read(&dap, 1000, CMSIS_DAP_BLOCKING);
		if (n < 3 || dap.response[0] || !dap.response[1] || dap.response[1] + 2 > n)
			goto done;
		if (!i)
			printf("MI_%02d %.*s\n", number, (int)dap.response[1], (char *)dap.response + 2);
		Sleep(40);
	}
	puts("100 serial reads passed");
	result = 0;
done:
	backend->close(&dap);
	return result;
}
