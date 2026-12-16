// SPDX-License-Identifier: GPL-2.0-or-later
/* CMSIS-DAP v2 on an individual xESK WinUSB function. */
#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include <helper/system.h>
#include <helper/log.h>
#include <jtag/adapter.h>
#include <cfgmgr32.h>
#include <winusb.h>
#include "cmsis_dap.h"

static GUID dap_guid = {0xcdb3b5ad, 0x293b, 0x4663,
	{0xaa, 0x36, 0x1a, 0xae, 0x46, 0x46, 0x37, 0x76}};

struct cmsis_dap_backend_data {
	HANDLE file;
	WINUSB_INTERFACE_HANDLE usb;
	UCHAR in;
	UCHAR out;
	/* Nonblocking reads must not write into the next outgoing command. */
	OVERLAPPED rx;
	bool pending;
	uint8_t *buffer;
};

bool cmsis_dap_winusb_match(const uint16_t vids[], const uint16_t pids[])
{
	int number = cmsis_dap_usb_get_interface();
	return vids[0] == 0x1209 && pids[0] == 0x0003 && !vids[1] && !pids[1] &&
		(number == 5 || number == 6);
}

/* Use the composite parent's serial before opening any USB handles. */
static bool parent_serial(const wchar_t *path, char *serial, size_t size)
{
	wchar_t id[MAX_DEVICE_ID_LEN];
	const wchar_t *end = wcsrchr(path, L'#');
	if (!end || end < path + 4 || (size_t)(end - path - 4) >= ARRAY_SIZE(id))
		return false;
	size_t len = end - path - 4;
	for (size_t i = 0; i < len; i++)
		id[i] = path[i + 4] == L'#' ? L'\\' : path[i + 4];
	id[len] = 0;

	DEVINST node, parent;
	if (CM_Locate_DevNodeW(&node, id, 0) != CR_SUCCESS ||
			CM_Get_Parent(&parent, node, 0) != CR_SUCCESS ||
			CM_Get_Device_IDW(parent, id, ARRAY_SIZE(id), 0) != CR_SUCCESS)
		return false;
	const wchar_t *s = wcsrchr(id, L'\\');
	return s && !_wcsnicmp(s + 1, L"xESK", 4) &&
		WideCharToMultiByte(CP_UTF8, 0, s + 1, -1, serial, size, NULL, NULL) > 0;
}

static const wchar_t *select_path(const wchar_t *paths, int number,
		const char *required, struct cmsis_dap_usb_info *info)
{
	const wchar_t *prefix = number == 5 ? L"\\\\?\\usb#vid_1209&pid_0003&mi_05#" :
		L"\\\\?\\usb#vid_1209&pid_0003&mi_06#";
	const wchar_t *found = NULL;
	for (const wchar_t *p = paths; *p; p += wcslen(p) + 1) {
		char serial[sizeof(info->serial)];
		if (_wcsnicmp(p, prefix, wcslen(prefix)) ||
				!parent_serial(p, serial, sizeof(serial)) ||
				(required && strcasecmp(required, serial)))
			continue;
		if (found) {
			LOG_ERROR("Multiple xESK probes match MI_%02d. Set adapter serial.", number);
			return NULL;
		}
		strcpy(info->serial, serial);
		found = p;
	}
	return found;
}

static void win_cancel(struct cmsis_dap *dap)
{
	struct cmsis_dap_backend_data *b = dap->bdata;
	if (!b->pending)
		return;
	/* Wait even if the transfer completed during cancellation. */
	ULONG count;
	CancelIoEx(b->file, &b->rx);
	WinUsb_GetOverlappedResult(b->usb, &b->rx, &count, TRUE);
	b->pending = false;
}

static void win_free(struct cmsis_dap *dap)
{
	win_cancel(dap);
	free(dap->packet_buffer);
	dap->packet_buffer = NULL;
	dap->command = NULL;
	dap->response = NULL;
	dap->bdata->buffer = NULL;
}

static int win_alloc(struct cmsis_dap *dap, unsigned int size)
{
	if (size != 512 && size != 1024) {
		LOG_ERROR("Unexpected xESK DAP packet size %u", size);
		return ERROR_FAIL;
	}
	dap->packet_buffer = calloc(2, size);
	if (!dap->packet_buffer)
		return ERROR_FAIL;
	dap->packet_size = size;
	dap->packet_buffer_size = size;
	dap->packet_usable_size = size - 1;
	dap->command = dap->packet_buffer;
	dap->response = dap->packet_buffer;
	dap->bdata->buffer = dap->packet_buffer + size;
	return ERROR_OK;
}

static void win_close(struct cmsis_dap *dap)
{
	struct cmsis_dap_backend_data *b = dap->bdata;
	win_free(dap);
	if (b->rx.hEvent)
		CloseHandle(b->rx.hEvent);
	if (b->usb)
		WinUsb_Free(b->usb);
	if (b->file != INVALID_HANDLE_VALUE)
		CloseHandle(b->file);
	free(b);
	dap->bdata = NULL;
}

static bool find_pipes(struct cmsis_dap_backend_data *b, int number)
{
	USB_INTERFACE_DESCRIPTOR desc;
	if (!WinUsb_QueryInterfaceSettings(b->usb, 0, &desc) || desc.bInterfaceNumber != number)
		return false;
	for (UCHAR i = 0; i < desc.bNumEndpoints; i++) {
		WINUSB_PIPE_INFORMATION pipe;
		if (!WinUsb_QueryPipe(b->usb, 0, i, &pipe))
			return false;
		if (pipe.PipeType != UsbdPipeTypeBulk)
			continue;
		UCHAR *slot = pipe.PipeId & 0x80 ? &b->in : &b->out;
		if (*slot)
			return false;
		*slot = pipe.PipeId;
	}
	return b->in && b->out;
}

static int win_open(struct cmsis_dap *dap, const uint16_t vids[], const uint16_t pids[],
		const char *serial)
{
	if (!cmsis_dap_winusb_match(vids, pids) || adapter_usb_get_location()) {
		LOG_ERROR("WinUSB requires xESK 1209:0003, interface 5 or 6, and no USB location");
		return ERROR_FAIL;
	}
	ULONG size;
	if (CM_Get_Device_Interface_List_SizeW(&size, &dap_guid, NULL, 0) != CR_SUCCESS ||
			!size || size > 1048576)
		return ERROR_FAIL;
	wchar_t *paths = calloc(size, sizeof(*paths));
	if (!paths)
		return ERROR_FAIL;
	int number = cmsis_dap_usb_get_interface();
	const wchar_t *path = NULL;
	if (CM_Get_Device_Interface_ListW(&dap_guid, NULL, paths, size, 0) == CR_SUCCESS)
		path = select_path(paths, number, serial, &dap->usb);
	if (!path) {
		LOG_ERROR("WinUSB could not select a unique xESK MI_%02d", number);
		free(paths);
		return ERROR_FAIL;
	}

	struct cmsis_dap_backend_data *b = calloc(1, sizeof(*b));
	if (!b) {
		free(paths);
		return ERROR_FAIL;
	}
	dap->bdata = b;
	b->file = CreateFileW(path, GENERIC_READ | GENERIC_WRITE, 0, NULL,
			OPEN_EXISTING, FILE_FLAG_OVERLAPPED, NULL);
	DWORD error = GetLastError();
	free(paths);
	if (b->file == INVALID_HANDLE_VALUE) {
		LOG_ERROR("WinUSB MI_%02d open failed (%lu)", number, error);
		goto fail;
	}
	b->rx.hEvent = CreateEventW(NULL, TRUE, FALSE, NULL);
	if (!b->rx.hEvent || !WinUsb_Initialize(b->file, &b->usb) || !find_pipes(b, number)) {
		LOG_ERROR("WinUSB MI_%02d initialization or endpoint discovery failed", number);
		goto fail;
	}
	/* DAP_Info replies are short. Resize after negotiating the packet size. */
	if (win_alloc(dap, 1024) != ERROR_OK)
		goto fail;
	LOG_INFO("WinUSB xESK %s MI_%02d", dap->usb.serial, number);
	return ERROR_OK;
fail:
	win_close(dap);
	return ERROR_FAIL;
}

static int win_write(struct cmsis_dap *dap, int len, int timeout_ms)
{
	struct cmsis_dap_backend_data *b = dap->bdata;
	ULONG count, timeout = timeout_ms;
	if (len <= 0 || (unsigned int)len > dap->packet_size ||
			!WinUsb_SetPipePolicy(b->usb, b->out, PIPE_TRANSFER_TIMEOUT, sizeof(timeout), &timeout) ||
			!WinUsb_WritePipe(b->usb, b->out, dap->command, len, &count, NULL) ||
			count != (ULONG)len) {
		LOG_ERROR("WinUSB DAP write failed or incomplete");
		return ERROR_FAIL;
	}
	return ERROR_OK;
}

static int win_read(struct cmsis_dap *dap, int timeout_ms, enum cmsis_dap_blocking blocking)
{
	struct cmsis_dap_backend_data *b = dap->bdata;
	if (!b->pending) {
		HANDLE event = b->rx.hEvent;
		memset(&b->rx, 0, sizeof(b->rx));
		b->rx.hEvent = event;
		ResetEvent(event);
		if (!WinUsb_ReadPipe(b->usb, b->in, b->buffer, dap->packet_size, NULL, &b->rx) &&
				GetLastError() != ERROR_IO_PENDING)
			return ERROR_FAIL;
		b->pending = true;
	}
	DWORD result = WaitForSingleObject(b->rx.hEvent,
			blocking == CMSIS_DAP_NON_BLOCKING ? 0 : timeout_ms);
	if (result == WAIT_TIMEOUT && blocking == CMSIS_DAP_NON_BLOCKING)
		return 0;
	if (result != WAIT_OBJECT_0) {
		win_cancel(dap);
		return result == WAIT_TIMEOUT ? ERROR_TIMEOUT_REACHED : ERROR_FAIL;
	}
	ULONG count;
	b->pending = false;
	if (!WinUsb_GetOverlappedResult(b->usb, &b->rx, &count, TRUE) ||
			!count || count > dap->packet_size)
		return ERROR_FAIL;
	memcpy(dap->response, b->buffer, count);
	memset(dap->response + count, 0, dap->packet_size - count);
	return count;
}

const struct cmsis_dap_backend cmsis_dap_winusb_backend = {
	.name = "winusb",
	.open = win_open,
	.close = win_close,
	.read = win_read,
	.write = win_write,
	.packet_buffer_alloc = win_alloc,
	.packet_buffer_free = win_free,
	.cancel_all = win_cancel,
};
