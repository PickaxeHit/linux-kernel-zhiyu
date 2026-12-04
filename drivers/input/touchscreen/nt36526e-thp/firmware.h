/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef _NT36526E_THP_FIRMWARE_H
#define _NT36526E_THP_FIRMWARE_H

#include <linux/types.h>

struct firmware;
struct regmap;

#define NVT_HOST_CMD	0x130950
#define NVT_FW_STATE	0x130960

int nvt_thp_set_charger(struct regmap *map, bool online);
int nvt_thp_enter_sleep(struct regmap *map);

struct nvt_thp_partition {
	u32 offset;
	u32 address;
	u32 length;
	u32 crc;
};

struct nvt_thp_firmware {
	struct nvt_thp_partition *partitions;
	unsigned int count;
};

int nvt_thp_parse_firmware(const u8 *data, size_t size,
			   struct nvt_thp_firmware *image);
void nvt_thp_free_firmware(struct nvt_thp_firmware *image);
int nvt_thp_boot_firmware_reinit(struct regmap *map,
				 const struct firmware *firmware,
				 const struct nvt_thp_firmware *image,
				 u16 *payload_length);
int nvt_thp_boot_firmware(struct regmap *map, const struct firmware *firmware,
			  const struct nvt_thp_firmware *image, u16 *payload_length);
/* Last host command written and the command byte last read back. */
struct nvt_thp_command_status {
	u8 sub_command;
	u8 status;
};

int nvt_thp_apply_host_commands(struct regmap *map, struct nvt_thp_command_status *last);

#endif
