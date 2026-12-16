// SPDX-License-Identifier: GPL-2.0-or-later
/* From a configured MinGW tree:
 * gcc -DHAVE_CONFIG_H -I. -Isrc -Ijimtcl -Wall -Wextra -Werror -Wno-unused-parameter \
 *   contrib/test-xesk-winusb.c -o test-winusb.exe && ./test-winusb.exe
 */
#include "config.h"
#include <helper/system.h>
#include <helper/log.h>
#include <jtag/adapter.h>
#include <cfgmgr32.h>
#include <winusb.h>
#include <assert.h>
#include "jtag/drivers/cmsis_dap.h"

static int lane = 5;
static int opened[7];
static unsigned int cancelled;
static bool ready;
static bool busy;
static bool duplicate;
static const wchar_t fixture_paths[] =
	L"\\\\?\\USB#VID_1209&PID_0003&MI_00#0#{guid}\0"
	L"\\\\?\\USB#VID_1209&PID_0003&MI_06#1#{guid}\0"
	L"\\\\?\\usb#vid_1209&pid_0003&mi_05#1#{guid}\0"
	L"\\\\?\\usb#vid_1209&pid_0003&mi_05#2#{guid}\0";

int cmsis_dap_usb_get_interface(void)
{
	return lane;
}

const char *adapter_usb_get_location(void)
{
	return NULL;
}

static HANDLE fake_open(const wchar_t *path)
{
	int n = wcsstr(path, L"mi_05#") ? 5 : wcsstr(path, L"MI_06#") ? 6 : 0;
	assert(n && lane == n);
	if (busy || opened[n])
		return INVALID_HANDLE_VALUE;
	opened[n]++;
	return (HANDLE)&opened[n];
}

static BOOL fake_read(UCHAR *data, OVERLAPPED *ov)
{
	data[0] = 0x42;
	if (ready)
		SetEvent(ov->hEvent);
	SetLastError(ERROR_IO_PENDING);
	return FALSE;
}

static BOOL fake_write(UCHAR *data, ULONG size, ULONG *count)
{
	assert(*data == 0x55);
	*count = size;
	return TRUE;
}

static BOOL fake_close(HANDLE h)
{
	if (h == &opened[5] || h == &opened[6]) {
		(*(int *)h)--;
		return TRUE;
	}
	return CloseHandle(h);
}

#undef LOG_ERROR
#undef LOG_INFO
#define LOG_ERROR(...) do { if (0) printf(__VA_ARGS__); } while (0)
#define LOG_INFO(...) LOG_ERROR(__VA_ARGS__)
#define CM_Get_Device_Interface_List_SizeW(n,g,d,f) ((void)(g), *(n) = ARRAY_SIZE(fixture_paths), CR_SUCCESS)
#define CM_Get_Device_Interface_ListW(g,d,p,n,f) (memcpy(p, fixture_paths, sizeof(fixture_paths)), CR_SUCCESS)
#define CM_Locate_DevNodeW(n,id,f) (*(n) = (id)[wcslen(id)-1] - L'0', CR_SUCCESS)
#define CM_Get_Parent(p,n,f) (*(p) = (n), CR_SUCCESS)
#define CM_Get_Device_IDW(p,id,n,f) (wcscpy(id, (p) == 1 || duplicate ? L"usb\\xESK1" : L"usb\\xESK2"), CR_SUCCESS)
#define CreateFileW(p,...) fake_open(p)
#define CloseHandle fake_close
#define WinUsb_Initialize(f,u) (*(u) = (f), TRUE)
#define WinUsb_Free(u) ((void)(u))
#define WinUsb_QueryInterfaceSettings(u,a,d) ((void)(u), (d)->bInterfaceNumber = lane, (d)->bNumEndpoints = 2, TRUE)
#define WinUsb_QueryPipe(u,a,i,p) ((p)->PipeType = UsbdPipeTypeBulk, (p)->PipeId = (i) ? 0x81 : 1, TRUE)
#define WinUsb_SetPipePolicy(u,p,t,s,v) ((void)(u), (void)(v), TRUE)
#define WinUsb_ReadPipe(u,p,b,s,c,o) fake_read(b,o)
#define WinUsb_WritePipe(u,p,b,s,c,o) fake_write(b,s,c)
#define CancelIoEx(f,o) (++cancelled)
#define WinUsb_GetOverlappedResult(u,o,c,w) fake_result(c)

static BOOL fake_result(ULONG *count)
{
	*count = 1;
	return TRUE;
}

#include "../src/jtag/drivers/cmsis_dap_winusb.c"

int main(void)
{
	uint16_t vids[] = {0x1209, 0}, pids[] = {3, 0};
	struct cmsis_dap a = {0}, b = {0};
	/* Two matching serials require a selector. */
	assert(win_open(&a, vids, pids, NULL) == ERROR_FAIL);
	assert(win_open(&a, vids, pids, "unknown") == ERROR_FAIL);
	duplicate = true;
	assert(win_open(&a, vids, pids, "xesk1") == ERROR_FAIL);
	duplicate = false;
	busy = true;
	assert(win_open(&a, vids, pids, "xesk1") == ERROR_FAIL);
	busy = false;
	assert(win_open(&a, vids, pids, "xesk1") == ERROR_OK);
	lane = 6;
	assert(win_open(&b, vids, pids, NULL) == ERROR_OK);
	assert(opened[5] && opened[6] && !opened[0]);
	assert(win_read(&a, 10, CMSIS_DAP_NON_BLOCKING) == 0);
	a.command[0] = 0x55;
	assert(win_write(&a, 1, 100) == ERROR_OK);
	SetEvent(a.bdata->rx.hEvent);
	assert(win_read(&a, 10, CMSIS_DAP_BLOCKING) == 1 && *a.response == 0x42);
	assert(win_read(&b, 1, CMSIS_DAP_BLOCKING) == ERROR_TIMEOUT_REACHED);
	assert(cancelled == 1);
	win_free(&a);
	assert(win_alloc(&a, 512) == ERROR_OK);
	ready = true;
	assert(win_read(&a, 10, CMSIS_DAP_BLOCKING) == 1);
	ready = false;
	assert(win_read(&b, 10, CMSIS_DAP_NON_BLOCKING) == 0);
	win_close(&b);
	assert(cancelled == 2 && !opened[6] && opened[5]);
	win_close(&a);
	assert(!opened[5]);
	lane = 0;
	assert(!cmsis_dap_winusb_match(vids, pids));
	puts("WinUSB simulation passed");
	return 0;
}
