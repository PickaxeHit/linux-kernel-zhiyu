/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef NVT_NT36526E_REPORT_H
#define NVT_NT36526E_REPORT_H

#include <linux/types.h>

#define NVT_TOUCH_SLOTS		10
#define NVT_POINT_SIZE		6
#define NVT_REPORT_CHECKSUM	64
#define NVT_RECOVERY_FRAMES	11

static inline bool nvt_report_checksum_valid(const u8 *report)
{
	u8 checksum = 0;
	int i;

	for (i = 0; i <= NVT_REPORT_CHECKSUM; i++)
		checksum += report[i];

	return checksum == 0;
}

/* Bits 7:3 identify a contact. States 1 and 2 are down and moving. */
static inline int nvt_touch_slot(u8 header)
{
	unsigned int id = header >> 3;
	unsigned int state = header & 7;

	if (!id || id > NVT_TOUCH_SLOTS || (state != 1 && state != 2))
		return -1;

	return id - 1;
}

/* Firmware watchdog markers from the stock nvt_ts_work_func(). */
static inline bool nvt_report_has_recovery_marker(const u8 *report)
{
	int i;

	for (i = 0; i < NVT_POINT_SIZE; i++)
		if (report[i] != 0xfd && report[i] != 0xfe)
			return false;

	return true;
}

static inline bool nvt_report_has_handshake(const u8 *report)
{
	int i;

	for (i = 0; i < NVT_POINT_SIZE; i++)
		if (report[i] != 0x77)
			return false;

	return true;
}

#endif
