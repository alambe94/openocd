// SPDX-License-Identifier: GPL-2.0-or-later
/* WCH-LinkRV on the Windows WCHLink_A64 driver. Protocol references:
 * https://github.com/ch32-rs/wlink/tree/9418db9b754cc0a3b32d8a5016fb6d8d8d59150b
 * (docs/protocol and src/usb_device/wch_link_driver.rs).
 *
 * The probe controls the physical SDI link. Expose only the single-tap
 * DTM operations used by the stock RISC-V 0.13 target, not raw JTAG.
 */
#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include <jtag/interface.h>
#include <jtag/adapter.h>
#include <cfgmgr32.h>
#include <setupapi.h>
#include "wchlink.h"

#define LINK_IOCTL 0x00223cdc
#define LINK_HEADER 8
#define LINK_PACKET 64
#define LINK_CH582 0x07
#define LINK_CH32H41X 0xc6

static const GUID link_class = {0xf8d5edca, 0xb647, 0x4e9c,
	{0x9b, 0xd3, 0xa5, 0xbd, 0x23, 0x28, 0xd5, 0x5c}};

static HANDLE link_handle = INVALID_HANDLE_VALUE;
static bool attached;
static uint8_t family;
static uint32_t chip_id;
static wchar_t *bound_path;
static unsigned int ir;
static uint8_t pending[6];

static void link_close(void)
{
	if (link_handle != INVALID_HANDLE_VALUE)
		CloseHandle(link_handle);
	link_handle = INVALID_HANDLE_VALUE;
	attached = false;
	chip_id = 0;
	free(bound_path);
	bound_path = NULL;
}

/* Match the real USB parent of MI_00. Reject ambiguous enumerations and
 * never open a link by its ordinal. Recheck the path after CreateFile. */
static wchar_t *link_path(const char *serial)
{
	const wchar_t child[] = L"USB\\VID_1A86&PID_8010&MI_00\\";
	const wchar_t parent[] = L"USB\\VID_1A86&PID_8010\\";
	HDEVINFO devices = SetupDiGetClassDevsW(&link_class, NULL, NULL, DIGCF_PRESENT | DIGCF_DEVICEINTERFACE);
	if (devices == INVALID_HANDLE_VALUE)
		return NULL;

	wchar_t *found = NULL;
	bool complete = false;
	for (DWORD i = 0; ; i++) {
		SP_DEVICE_INTERFACE_DATA intf = {.cbSize = sizeof(intf)};
		if (!SetupDiEnumDeviceInterfaces(devices, NULL, &link_class, i, &intf)) {
			complete = GetLastError() == ERROR_NO_MORE_ITEMS;
			break;
		}
		SP_DEVINFO_DATA dev = {.cbSize = sizeof(dev)};
		DWORD size = 0;
		SetupDiGetDeviceInterfaceDetailW(devices, &intf, NULL, 0, &size, NULL);
		if (size < sizeof(SP_DEVICE_INTERFACE_DETAIL_DATA_W) || size > 65536)
			break;
		SP_DEVICE_INTERFACE_DETAIL_DATA_W *detail = calloc(1, size);
		if (!detail)
			break;
		detail->cbSize = sizeof(*detail);
		wchar_t id[MAX_DEVICE_ID_LEN];
		DEVINST node;
		char actual[MAX_DEVICE_ID_LEN];
		if (!SetupDiGetDeviceInterfaceDetailW(devices, &intf, detail, size, NULL, &dev) ||
				CM_Get_Device_IDW(dev.DevInst, id, ARRAY_SIZE(id), 0) != CR_SUCCESS ||
				_wcsnicmp(id, child, wcslen(child)) ||
				CM_Get_Parent(&node, dev.DevInst, 0) != CR_SUCCESS ||
				CM_Get_Device_IDW(node, id, ARRAY_SIZE(id), 0) != CR_SUCCESS ||
				_wcsnicmp(id, parent, wcslen(parent)) ||
				!WideCharToMultiByte(CP_UTF8, 0, id + wcslen(parent), -1,
					actual, sizeof(actual), NULL, NULL)) {
			free(detail);
			break;
		}
		if (!strcasecmp(actual, serial)) {
			if (found) {
				free(detail);
				break;
			}
			found = _wcsdup(detail->DevicePath);
			if (!found) {
				free(detail);
				break;
			}
		}
		free(detail);
	}
	SetupDiDestroyDeviceInfoList(devices);
	if (!complete) {
		free(found);
		return NULL;
	}
	return found;
}

static bool link_ioctl(uint8_t *data, DWORD send, DWORD receive, DWORD *used)
{
	if (link_handle != INVALID_HANDLE_VALUE &&
			DeviceIoControl(link_handle, LINK_IOCTL, data, send, data, receive, used, NULL))
		return true;
	LOG_ERROR("LinkRV driver I/O failed (%lu)", (unsigned long)GetLastError());
	link_close();
	return false;
}

/* The driver numbers pipes from zero. Use only command pipe 1, never
 * the bulk loader pipe. A failed or truncated exchange poisons the session. */
static int exchange(uint8_t opcode, const uint8_t *payload, size_t size,
		uint8_t *reply, size_t expected)
{
	uint8_t buf[LINK_HEADER + LINK_PACKET] = {0};
	DWORD used = 0;
	if (size > LINK_PACKET - 3 || expected > LINK_PACKET - 3)
		return ERROR_FAIL;
	buf[2] = 2;
	buf[4] = size + 3;
	buf[8] = 0x81;
	buf[9] = opcode;
	buf[10] = size;
	memcpy(buf + 11, payload, size);
	if (!link_ioctl(buf, LINK_HEADER + 3 + size, LINK_HEADER + 3 + size, &used) ||
			used != LINK_HEADER + 3 + size || le_to_h_u32(buf) != 0 ||
			le_to_h_u32(buf + 4) != size + 3) {
		LOG_ERROR("LinkRV short write for %02x", opcode);
		goto fail;
	}
	memset(buf, 0, sizeof(buf));
	buf[2] = 1;
	buf[4] = LINK_PACKET;
	if (!link_ioctl(buf, LINK_HEADER, sizeof(buf), &used))
		return ERROR_FAIL;
	if (used != LINK_HEADER + 3 + expected || le_to_h_u32(buf) != 0 ||
			le_to_h_u32(buf + 4) != 3 + expected ||
			buf[8] != 0x82 || buf[9] != opcode || buf[10] != expected) {
		LOG_ERROR("LinkRV reply to %02x: %lu bytes, header %02x %02x %02x",
			opcode, (unsigned long)used, buf[8], buf[9], buf[10]);
		goto fail;
	}
	if (expected)
		memcpy(reply, buf + 11, expected);
	return ERROR_OK;
fail:
	link_close();
	return ERROR_FAIL;
}

static int link_open(void)
{
	const char *serial = adapter_get_required_serial();
	if (!serial || !*serial) {
		LOG_ERROR("LinkRV requires adapter serial");
		return ERROR_FAIL;
	}
	wchar_t *path = link_path(serial);
	if (!path) {
		LOG_ERROR("No unique LinkRV interface for %s", serial);
		return ERROR_FAIL;
	}
	link_handle = CreateFileW(path, GENERIC_READ | GENERIC_WRITE, 0,
		NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
	wchar_t *check = link_path(serial);
	bool valid = check && !_wcsicmp(check, path);
	free(check);
	bound_path = path;
	if (link_handle == INVALID_HANDLE_VALUE || !valid) {
		LOG_ERROR("Could not bind LinkRV %s", serial);
		goto fail;
	}
	DWORD used;
	uint8_t timeouts[24] = {0x0f, 0, 0, 0, 16};
	for (unsigned int i = 8; i < sizeof(timeouts); i += 4)
		h_u32_to_le(timeouts + i, 1500);
	if (!link_ioctl(timeouts, sizeof(timeouts), sizeof(timeouts), &used))
		goto fail;

	uint8_t info[4];
	uint8_t request = 1;
	if (exchange(0x0d, &request, 1, info, sizeof(info)) != ERROR_OK)
		goto fail;
	LOG_INFO("LinkRV serial %s, firmware bytes %02x %02x, variant %02x",
		serial, info[0], info[1], info[2]);
	return ERROR_OK;
fail:
	link_close();
	return ERROR_FAIL;
}

/* A second probe is independent. Recheck only the selected USB parent
 * and the path bound to our still-open exclusive handle. Never auto-reopen. */
bool wchlink_flash_ready(uint32_t expected_chip, bool programming)
{
	if (!attached || !bound_path || link_handle == INVALID_HANDLE_VALUE || chip_id != expected_chip)
		return false;
	if (!programming)
		return true;
	const char *serial = adapter_get_required_serial();
	if (!serial || !*serial)
		return false;
	wchar_t *path = link_path(serial);
	bool valid = path && !_wcsicmp(bound_path, path);
	free(path);
	if (!valid)
		LOG_ERROR("Cannot confirm the bound LinkRV serial and interface");
	return valid;
}

static int link_quit(void)
{
	int result = ERROR_OK;
	if (attached) {
		uint8_t end = 0xff;
		uint8_t ack;
		result = exchange(0x0d, &end, 1, &ack, 1);
	}
	link_close();
	return result;
}

static int link_init(void)
{
	if (!family) {
		LOG_ERROR("Specify wchlink family ch582 or ch32h417");
		return ERROR_FAIL;
	}
	if (link_open() != ERROR_OK)
		return ERROR_FAIL;

	uint8_t speed[] = {1, 1}; /* Initial LinkRV auto-detection at 6 MHz */
	uint8_t ack;
	if (exchange(0x0c, speed, 2, &ack, 1) != ERROR_OK || ack != 1) {
		LOG_ERROR("LinkRV speed selection failed");
		link_close();
		return ERROR_FAIL;
	}
	uint8_t request = 2;
	uint8_t chip[5];
	if (exchange(0x0d, &request, 1, chip, sizeof(chip)) != ERROR_OK)
		return ERROR_FAIL;
	attached = true;
	LOG_INFO("LinkRV SDI family %02x chip %08" PRIx32, chip[0], be_to_h_u32(chip + 1));
	if (chip[0] != family || (family == LINK_CH582 && chip[1] != 0x82) ||
			(family == LINK_CH32H41X && (be_to_h_u32(chip + 1) >> 20) != 0x417)) {
		LOG_ERROR("Unexpected LinkRV chip family");
		link_quit();
		return ERROR_FAIL;
	}
	chip_id = be_to_h_u32(chip + 1);
	ir = 0;
	memset(pending, 0, sizeof(pending));
	return ERROR_OK;
}

/* A DMI transaction completes within one LinkRV request. The virtual
 * 7-bit DTM returns that result on the following DR scan. Never replay
 * writes after a failed transfer. */
static int link_scan(struct scan_command *scan)
{
	uint8_t *bits = NULL;
	int n = jtag_build_buffer(scan, &bits);
	if (!bits)
		return ERROR_FAIL;
	int ret = ERROR_FAIL;
	if (scan->ir_scan && n == 5) {
		ir = bits[0] & 31;
		bits[0] = 1;
	} else if (!scan->ir_scan && ir == 0x10 && n == 32) {
		uint32_t control = le_to_h_u32(bits);
		if (control & ~BIT(16))
			goto done;
		if (control & BIT(16))
			memset(pending, 0, sizeof(pending));
		h_u32_to_le(bits, 1 | (7 << 4));
	} else if (!scan->ir_scan && ir == 0x11 && n == 41) {
		uint8_t req[6];
		req[0] = buf_get_u32(bits, 34, 7);
		h_u32_to_be(req + 1, buf_get_u32(bits, 2, 32));
		req[5] = bits[0] & 3;
		/* QingKe echoes unimplemented hartsel bits and CH582 never
		 * reports ANYNONEXISTENT. Constrain the all-ones discovery
		 * write to the physical selectors. Never invent read data. */
		if (req[0] == 0x10 && req[5] == 2) {
			uint32_t ctrl = be_to_h_u32(req + 1);
			uint32_t selectors = 0x03ffffc0;
			uint32_t implemented = family == LINK_CH582 ? 0 : BIT(16);
			if (ctrl == (selectors | BIT(26) | 1))
				h_u32_to_be(req + 1, implemented | 1);
			else if (ctrl & ((selectors & ~implemented) | BIT(26) | BIT(29) | BIT(1)))
				goto done;
		}
		memcpy(bits, pending, sizeof(pending));
		/* LinkRV returns failed with valid ABSTRACTCS on a
		 * rejected abstract command. Allow the following W1C. */
		if (!(pending[0] & 3) || ((pending[0] & 3) == 2 && buf_get_u32(pending, 34, 7) == 0x16)) {
			memset(pending, 0, sizeof(pending));
			if (req[5]) {
				uint8_t resp[6];
				if (req[5] == 3 || exchange(8, req, 6, resp, 6) != ERROR_OK)
					goto done;
				if (resp[0] != req[0] || (resp[5] != 0 && resp[5] != 2 && resp[5] != 3)) {
					LOG_ERROR("Unexpected DMI response %02x/%02x for %02x", resp[0], resp[5], req[0]);
					link_close();
					goto done;
				}
				buf_set_u32(pending, 0, 2, resp[5]);
				buf_set_u32(pending, 2, 32, be_to_h_u32(resp + 1));
				buf_set_u32(pending, 34, 7, resp[0]);
			}
		}
	} else {
		LOG_ERROR("Unsupported LinkRV scan IR %02x length %d", ir, n);
		goto done;
	}
	ret = jtag_read_buffer(bits, scan);
done:
	free(bits);
	return ret;
}

static int link_queue(struct jtag_command *cmd)
{
	for (; cmd; cmd = cmd->next) {
		if (!attached)
			return ERROR_FAIL;
		switch (cmd->type) {
		case JTAG_SCAN:
			if (link_scan(cmd->cmd.scan) != ERROR_OK)
				return ERROR_FAIL;
			break;
		case JTAG_TLR_RESET:
			ir = 0;
			memset(pending, 0, sizeof(pending));
			break;
		case JTAG_RUNTEST:
		case JTAG_STABLECLOCKS:
			/* SDI transacts synchronously, no TCK to clock here. */
			break;
		case JTAG_SLEEP:
			jtag_sleep(cmd->cmd.sleep->us);
			break;
		default:
			return ERROR_FAIL;
		}
	}
	return ERROR_OK;
}

COMMAND_HANDLER(link_family_command)
{
	if (CMD_ARGC != 1)
		return ERROR_COMMAND_SYNTAX_ERROR;
	if (!strcmp(CMD_ARGV[0], "ch582"))
		family = LINK_CH582;
	else if (!strcmp(CMD_ARGV[0], "ch32h417"))
		family = LINK_CH32H41X;
	else
		return ERROR_COMMAND_ARGUMENT_INVALID;
	return ERROR_OK;
}

COMMAND_HANDLER(link_probe_command)
{
	if (CMD_ARGC || link_handle != INVALID_HANDLE_VALUE)
		return ERROR_COMMAND_SYNTAX_ERROR;
	int result = link_open();
	link_close();
	return result;
}

static const struct command_registration link_commands[] = {
	{
		.name = "family",
		.mode = COMMAND_CONFIG,
		.handler = link_family_command,
		.usage = "ch582|ch32h417",
		.help = "Require a specific LinkRV chip family on attach",
	},
	{
		.name = "probe",
		.mode = COMMAND_CONFIG,
		.handler = link_probe_command,
		.usage = "",
		.help = "Read the selected LinkRV probe version without attaching a target",
	},
	COMMAND_REGISTRATION_DONE
};

static const struct command_registration link_handlers[] = {
	{
		.name = "wchlink",
		.mode = COMMAND_ANY,
		.chain = link_commands,
		.usage = "",
		.help = "WCH-LinkRV SDI debug",
	},
	COMMAND_REGISTRATION_DONE
};

static int link_reset(int trst, int srst)
{
	/* There is no physical JTAG reset line. Reject reset requests. */
	return trst || srst ? ERROR_FAIL : ERROR_OK;
}

static struct jtag_interface link_jtag = {
	.execute_queue = link_queue,
};

struct adapter_driver wchlink_adapter_driver = {
	.name = "wchlink",
	.transport_ids = TRANSPORT_JTAG,
	.transport_preferred_id = TRANSPORT_JTAG,
	.commands = link_handlers,
	.init = link_init,
	.quit = link_quit,
	.reset = link_reset,
	.jtag_ops = &link_jtag,
};
