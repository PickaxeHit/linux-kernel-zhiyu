// SPDX-License-Identifier: GPL-2.0-only
/*
 * Lenovo TB378FC (Xiaoxin Pad Pro GT 13) Magnetic Pogo-Pin Keyboard & Touchpad
 *
 * Clean-room serdev driver derived from hardware protocol analysis of the
 * stock TB378FC UART Pogo keyboard controller on QUPv3 SE2 (921600 8N1).
 */

#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>
#include <linux/random.h>
#include <linux/serdev.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#if IS_ENABLED(CONFIG_DRM)
#include <drm/drm_panel.h>
#endif

#define DRV_NAME			"lenovo-pogo-keyboard"
#define LENOVO_KB_BAUDRATE		921600

#define LENOVO_KB_VENDOR_ID		0x17ef
#define LENOVO_KB_PRODUCT_ID		0x62b2
#define LENOVO_KB_VERSION		0x0010

#define LENOVO_KB_MAX_RAW_LEN		256
#define LENOVO_KB_MAX_FRAME_LEN		(LENOVO_KB_MAX_RAW_LEN * 2 + 8)

/* PPP-style UART framing */
#define PPP_FLAG			0x7e
#define PPP_ADDR			0xff
#define PPP_ESC				0x7d
#define PPP_ESC_XOR			0x20

/* Keyboard MCU protocol opcodes */
#define CMD_KBD_REPORT			0x11
#define CMD_CUSKEY_REPORT		0x12
#define CMD_TOUCHPAD_REPORT		0x13
#define CMD_KB_ENABLE_STATE		0x15
#define CMD_CONNECT_NOTIFY		0x16

#define CMD_MCU_ACK_MIN			0x6a
#define CMD_MCU_ACK_MAX			0x85

/* Host -> MCU command IDs ([0x6a, len, subcmd, sublen, ...]) */
#define HOST_CMD_HEADER			0x6a
#define HOST_CMD_ACK_HEADER		0x6b
#define SUBCMD_TP_ENABLE		0x21
#define SUBCMD_CAPS_LED			0x27
#define SUBCMD_MUTE_LED			0x28
#define SUBCMD_MICMUTE_LED		0x29
#define SUBCMD_FNLOCK			0x2a
#define SUBCMD_RESTORE_LEDS		0x2b
#define SUBCMD_TP_AUTOSLEEP		0x33
#define SUBCMD_SW_POWER			0x36

#define LENOVO_TP_MAX_SLOTS		4
#define LENOVO_TP_MAX_X			3211
#define LENOVO_TP_MAX_Y			1879
#define LENOVO_TP_PKT_MAX		32

#define LENOVO_CMD_TIMEOUT_MS		200
#define LENOVO_CMD_RETRIES		5
#define LENOVO_PLUG_DEBOUNCE_MS		50
#define LENOVO_POWER_OFF_WAIT_MS	30

enum {
	KB_BIT_CONNECTED = 0,
	KB_BIT_LCD_ON,
	KB_BIT_CAPS_LED,
	KB_BIT_MUTE_LED,
	KB_BIT_MICMUTE_LED,
	KB_BIT_TP_ENABLED,
	KB_BIT_TP_AUTOSLEEP,
	KB_BIT_FNLOCK,
	KB_BIT_OTA_ACTIVE,
};

/* 64-byte scrambling dictionary shared with keyboard MCU */
static const u8 lenovo_scram_dict[64] = {
	0xb8, 0x02, 0xd9, 0x57, 0xc6, 0x48, 0xc2, 0x13,
	0xd7, 0xa6, 0x30, 0xbf, 0x40, 0xd3, 0x07, 0xce,
	0xc3, 0xab, 0xfa, 0x51, 0x62, 0x18, 0xbd, 0x84,
	0x7d, 0xca, 0xe0, 0xcf, 0xf2, 0xac, 0xbc, 0x12,
	0xf5, 0x14, 0xd0, 0x72, 0xdc, 0x1a, 0x50, 0x00,
	0x00, 0x32, 0xd1, 0x7b, 0x33, 0xb6, 0x10, 0xdd,
	0x6a, 0x21, 0xeb, 0x7e, 0x52, 0x5b, 0x3d, 0x9f,
	0x85, 0xcb, 0x1f, 0x66, 0x73, 0x96, 0xa1, 0x60,
};

/* USB HID Keyboard/Keypad usage page (0x07) -> Linux keycodes */
static const u8 lenovo_hid_keymap[256] = {
	  0,   0,   0,   0,  30,  48,  46,  32,
	 18,  33,  34,  35,  23,  36,  37,  38,
	 50,  49,  24,  25,  16,  19,  31,  20,
	 22,  47,  17,  45,  21,  44,   2,   3,
	  4,   5,   6,   7,   8,   9,  10,  11,
	 28,   1,  14,  15,  57,  12,  13,  26,
	 27,  43,  43,  39,  40,  41,  51,  52,
	 53,  58,  59,  60,  61,  62,  63,  64,
	 65,  66,  67,  68,  87,  88,  99,  70,
	119, 110, 102, 104, 111, 107, 109, 106,
	105, 108, 103,  69,  98,  55,  74,  78,
	 96,  79,  80,  81,  75,  76,  77,  71,
	 72,  73,  82,  83,  86, 127, 116, 117,
	183, 184, 185, 186, 187, 188, 189, 190,
	191, 192, 193, 194, 134, 138, 130, 132,
	128, 129, 131, 137, 133, 135, 136, 113,
	115, 114, 240, 240, 240, 121, 240,  89,
	 93, 124,  92,  94,  95, 240, 240, 240,
	122, 123,  90,  91,  85, 240, 240, 240,
	240, 240, 240, 240, 111, 240, 240, 240,
	240, 240, 240, 240, 240, 240, 240, 240,
	240, 240, 240, 240, 240, 240, 240, 240,
	240, 240, 240, 240, 240, 240, 179, 180,
	240, 240, 240, 240, 240, 240, 240, 240,
	240, 240, 240, 240, 240, 240, 240, 240,
	240, 240, 240, 240, 240, 240, 240, 240,
	240, 240, 240, 240, 240, 240, 240, 240,
	111, 240, 240, 240, 240, 240, 240, 240,
	 29,  42,  56, 125,  97,  54, 100, 126,
	164, 166, 165, 163, 161, 115, 114, 113,
	150, 158, 159, 128, 136, 177, 178, 176,
	142, 152, 173, 140, 240, 240, 240, 240,
};

static const u8 lenovo_hid_modifiers[8] = {
	KEY_LEFTCTRL,
	KEY_LEFTSHIFT,
	KEY_LEFTALT,
	KEY_LEFTMETA,
	KEY_RIGHTCTRL,
	KEY_RIGHTSHIFT,
	KEY_RIGHTALT,
	KEY_RIGHTMETA,
};

struct lenovo_cuskey_entry {
	u16 hid_usage;
	u16 linux_key;
	u32 msc_scan;
};

static const struct lenovo_cuskey_entry lenovo_cuskeys[] = {
	{ 0x00e2, KEY_MUTE,		0x000c00e2 },
	{ 0x00ea, KEY_VOLUMEDOWN,	0x000c00ea },
	{ 0x00e9, KEY_VOLUMEUP,		0x000c00e9 },
	{ 0x0224, KEY_BACK,		0x000c0224 },
	{ 0x0070, KEY_BRIGHTNESSDOWN,	0x000c0070 },
	{ 0x006f, KEY_BRIGHTNESSUP,	0x000c006f },
	{ 0x038e, KEY_SCREENLOCK,	0x000c038e },
	{ 0x0390, KEY_LANGUAGE,		0x000c0390 },
	{ 0x0391, KEY_MICMUTE,		0x000c0391 },
	{ 0x0392, KEY_TOUCHPAD_TOGGLE,	0x000c0392 },
	{ 0x0393, KEY_SEARCH,		0x000c0393 },
	{ 0x0394, KEY_FULL_SCREEN,	0x000c0394 },
	{ 0x0395, KEY_SCALE,		0x000c0395 },
	{ 0x0397, KEY_SWITCHVIDEOMODE,	0x000c0397 },
	{ 0x0398, KEY_PROG1,		0x000c0398 },
	{ 0x0399, KEY_PROG2,		0x000c0399 },
	{ 0x039a, KEY_FN_ESC,		0x000c039a },
	{ 0x039b, KEY_CONFIG,		0x000c039b },
	{ 0x039c, KEY_PROG4,		0x000c039c },
	{ 0x039d, KEY_PROG3,		0x000c039d },
};

enum ppp_rx_state {
	PPP_STATE_WAIT_FLAG = 0,
	PPP_STATE_WAIT_ADDR,
	PPP_STATE_IN_FRAME,
};

struct lenovo_pogo_kb {
	struct serdev_device *serdev;
	struct device *dev;

	struct gpio_desc *power_en_gpio;
	struct gpio_desc *plug_gpio;
	struct gpio_desc *wake_gpio;
	int plug_irq;
	int wake_irq;
	bool plug_irq_wake;
	bool wake_irq_wake;
	bool serdev_open;

#if IS_ENABLED(CONFIG_DRM)
	struct drm_panel_follower panel_follower;
	bool panel_follower_registered;
#endif

	struct workqueue_struct *wq;
	struct delayed_work hall_work;
	struct work_struct connect_work;
	struct work_struct lcd_work;
	struct work_struct capsled_work;
	struct work_struct restore_work;

	struct mutex state_lock;
	struct mutex tx_lock;

	/* Serial reports and input device publication. */
	spinlock_t input_lock;
	struct input_dev *kb_dev;
	struct input_dev *tp_dev;

	unsigned long flags;
	bool fw_init_pending;
	bool kb_enable_state;

	/* Last HID reports for diff tracking */
	u8 prev_kbd[8];
	u16 prev_cuskey[2];
	u8 prev_tp[LENOVO_TP_PKT_MAX];

	/* RX PPP frame assembler */
	enum ppp_rx_state rx_state;
	u8 rx_raw[LENOVO_KB_MAX_RAW_LEN];
	size_t rx_len;

	/* Synchronous host -> MCU command/ACK state */
	spinlock_t cmd_lock;
	struct completion cmd_done;
	bool cmd_waiting;
	/* The sender owns this buffer while cmd_waiting is set. */
	const u8 *cmd_request;
	size_t cmd_echo_len;
	u8 cmd_resp[LENOVO_KB_MAX_RAW_LEN];
	size_t cmd_resp_len;
};

static u8 lenovo_scram(u8 *out, const u8 *in, size_t len)
{
	u8 key_idx;
	size_t i;

	key_idx = get_random_u8() & 0x7f;
	for (i = 0; i < len; i++)
		out[i] = in[i] ^ lenovo_scram_dict[(key_idx + i) & 0x3f];

	return key_idx;
}

static void lenovo_disscram(u8 *out, const u8 *in, size_t len, u8 key_idx)
{
	size_t i;

	for (i = 0; i < len; i++)
		out[i] = in[i] ^ lenovo_scram_dict[(key_idx + i) & 0x3f];
}

static size_t lenovo_ppp_append_escaped(u8 *dst, size_t pos, u8 byte, u8 *csum)
{
	if (byte == PPP_ESC || byte == PPP_FLAG) {
		u8 esc_b = byte ^ PPP_ESC_XOR;

		dst[pos++] = PPP_ESC;
		dst[pos++] = esc_b;
		if (csum)
			*csum += (u8)(PPP_ESC + esc_b);
	} else {
		dst[pos++] = byte;
		if (csum)
			*csum += byte;
	}
	return pos;
}

static int lenovo_ppp_encode(const u8 *payload, size_t len, u8 key_idx,
			     u8 *out, size_t out_max)
{
	size_t pos = 0;
	u8 csum = 0;
	size_t i;

	if (!len || len > LENOVO_KB_MAX_RAW_LEN - 2)
		return -EINVAL;
	if (out_max < len * 2 + 7)
		return -ENOSPC;

	out[pos++] = PPP_FLAG;
	out[pos++] = PPP_FLAG;
	out[pos++] = PPP_ADDR;

	pos = lenovo_ppp_append_escaped(out, pos, key_idx, &csum);

	for (i = 0; i < len; i++)
		pos = lenovo_ppp_append_escaped(out, pos, payload[i], &csum);

	pos = lenovo_ppp_append_escaped(out, pos, csum, NULL);
	out[pos++] = PPP_FLAG;

	return pos;
}

static int lenovo_ppp_decode(const u8 *frame, size_t frame_len,
			     u8 *out_plain, size_t out_max)
{
	u8 unesc[LENOVO_KB_MAX_RAW_LEN];
	u8 wire_contrib[LENOVO_KB_MAX_RAW_LEN];
	size_t i, ulen = 0;
	bool esc = false;
	u8 sum = 0;

	if (frame_len < 4 || frame[0] != PPP_FLAG || frame[1] != PPP_ADDR ||
	    frame[frame_len - 1] != PPP_FLAG)
		return -EINVAL;

	for (i = 2; i < frame_len - 1; i++) {
		u8 b = frame[i];
		u8 w;

		if (esc) {
			if (b != (PPP_ESC ^ PPP_ESC_XOR) &&
			    b != (PPP_FLAG ^ PPP_ESC_XOR))
				return -EPROTO;
			w = (u8)(PPP_ESC + b);
			b ^= PPP_ESC_XOR;
			esc = false;
		} else if (b == PPP_ESC) {
			esc = true;
			continue;
		} else {
			w = b;
		}

		if (ulen >= sizeof(unesc))
			return -EMSGSIZE;
		wire_contrib[ulen] = w;
		unesc[ulen++] = b;
	}

	if (esc || ulen < 3)
		return -EPROTO;

	for (i = 0; i < ulen - 1; i++)
		sum += wire_contrib[i];

	if (sum != unesc[ulen - 1])
		return -EBADMSG;

	/* unesc[0] = key_idx, unesc[1..ulen-2] = scrambled payload */
	if (ulen - 2 > out_max)
		return -ENOSPC;

	lenovo_disscram(out_plain, &unesc[1], ulen - 2, unesc[0]);
	return ulen - 2;
}

static int lenovo_kb_transfer(struct lenovo_pogo_kb *kb, const u8 *tx_data,
			      size_t tx_len, bool verify_echo,
			      u8 *rx_buf, size_t *rx_len)
{
	u8 scram[LENOVO_KB_MAX_RAW_LEN];
	u8 frame[LENOVO_KB_MAX_FRAME_LEN];
	unsigned long flags;
	u8 key_idx;
	int flen, ret, attempt;

	if (!kb->serdev_open || !tx_len || tx_len > LENOVO_KB_MAX_RAW_LEN - 2)
		return -EINVAL;

	mutex_lock(&kb->tx_lock);

	for (attempt = 0; attempt < LENOVO_CMD_RETRIES; attempt++) {
		key_idx = lenovo_scram(scram, tx_data, tx_len);
		flen = lenovo_ppp_encode(scram, tx_len, key_idx, frame,
					 sizeof(frame));
		if (flen < 0) {
			ret = flen;
			goto out_unlock;
		}

		spin_lock_irqsave(&kb->cmd_lock, flags);
		reinit_completion(&kb->cmd_done);
		kb->cmd_request = tx_data;
		kb->cmd_echo_len = verify_echo ? tx_len : 0;
		kb->cmd_resp_len = 0;
		kb->cmd_waiting = true;
		spin_unlock_irqrestore(&kb->cmd_lock, flags);

		ret = serdev_device_write(kb->serdev, frame, flen,
					  msecs_to_jiffies(LENOVO_CMD_TIMEOUT_MS));
		if (ret < 0 || ret < flen) {
			spin_lock_irqsave(&kb->cmd_lock, flags);
			kb->cmd_waiting = false;
			spin_unlock_irqrestore(&kb->cmd_lock, flags);
			msleep(50);
			continue;
		}

		if (wait_for_completion_timeout(&kb->cmd_done,
						msecs_to_jiffies(LENOVO_CMD_TIMEOUT_MS))) {
			if (rx_buf && rx_len) {
				spin_lock_irqsave(&kb->cmd_lock, flags);
				*rx_len = kb->cmd_resp_len;
				if (*rx_len)
					memcpy(rx_buf, kb->cmd_resp, *rx_len);
				spin_unlock_irqrestore(&kb->cmd_lock, flags);
			}
			ret = 0;
			goto out_unlock;
		}

		spin_lock_irqsave(&kb->cmd_lock, flags);
		kb->cmd_waiting = false;
		spin_unlock_irqrestore(&kb->cmd_lock, flags);
		msleep(50);
	}

	ret = -ETIMEDOUT;

out_unlock:
	mutex_unlock(&kb->tx_lock);
	return ret;
}

static int lenovo_kb_set_software_power(struct lenovo_pogo_kb *kb, bool active)
{
	u8 cmd[5] = { HOST_CMD_HEADER, 0x03, SUBCMD_SW_POWER, 0x01, active ? 0x00 : 0x01 };
	u8 resp[LENOVO_KB_MAX_RAW_LEN];
	size_t rlen = 0;
	int i, ret = -EIO;

	for (i = 0; i < 3; i++) {
		ret = lenovo_kb_transfer(kb, cmd, sizeof(cmd), false, resp, &rlen);
		if (!ret && rlen >= 5 &&
		    resp[0] == HOST_CMD_ACK_HEADER &&
		    resp[1] == 0x03 &&
		    resp[2] == SUBCMD_SW_POWER &&
		    resp[3] == 0x01 &&
		    resp[4] == cmd[4])
			return 0;
	}

	return ret ? ret : -EIO;
}

static int lenovo_kb_send_led_cmd(struct lenovo_pogo_kb *kb, u8 subcmd, bool on)
{
	u8 cmd[5] = { HOST_CMD_HEADER, 0x03, subcmd, 0x01, on ? 0x01 : 0x00 };

	return lenovo_kb_transfer(kb, cmd, sizeof(cmd), false, NULL, NULL);
}

static int lenovo_kb_set_tp_autosleep(struct lenovo_pogo_kb *kb, bool enable)
{
	u8 cmd[6] = {
		HOST_CMD_HEADER, 0x04, SUBCMD_TP_AUTOSLEEP, 0x02,
		enable ? 0x01 : 0x00,
		enable ? 0x05 : 0x00,
	};
	int ret;

	if (!test_bit(KB_BIT_CONNECTED, &kb->flags) ||
	    !test_bit(KB_BIT_LCD_ON, &kb->flags) ||
	    test_bit(KB_BIT_OTA_ACTIVE, &kb->flags))
		return 0;

	/* The stock driver requires the MCU to echo this command verbatim. */
	ret = lenovo_kb_transfer(kb, cmd, sizeof(cmd), true, NULL, NULL);
	if (ret)
		dev_warn_ratelimited(kb->dev, "failed to configure touchpad autosleep: %d\n",
				     ret);

	return ret;
}

static void lenovo_kb_restore_settings(struct lenovo_pogo_kb *kb)
{
	u8 cmd[8] = {
		HOST_CMD_HEADER, 0x06, SUBCMD_RESTORE_LEDS, 0x04,
		test_bit(KB_BIT_CAPS_LED, &kb->flags) ? 1 : 0,
		0x00,
		test_bit(KB_BIT_MUTE_LED, &kb->flags) ? 1 : 0,
		test_bit(KB_BIT_MICMUTE_LED, &kb->flags) ? 1 : 0,
	};
	int ret;

	ret = lenovo_kb_transfer(kb, cmd, sizeof(cmd), false, NULL, NULL);
	if (!ret && test_bit(KB_BIT_FNLOCK, &kb->flags))
		lenovo_kb_send_led_cmd(kb, SUBCMD_FNLOCK, true);

	lenovo_kb_set_tp_autosleep(kb, test_bit(KB_BIT_TP_AUTOSLEEP, &kb->flags));
}

static void lenovo_kb_release_all_keys(struct lenovo_pogo_kb *kb)
{
	struct input_dev *kdev;
	unsigned long bit;

	guard(spinlock_irqsave)(&kb->input_lock);
	kdev = kb->kb_dev;
	if (!kdev)
		return;

	for_each_set_bit(bit, kdev->key, KEY_CNT)
		input_report_key(kdev, bit, 0);
	input_sync(kdev);
	memset(kb->prev_kbd, 0, sizeof(kb->prev_kbd));
	memset(kb->prev_cuskey, 0, sizeof(kb->prev_cuskey));
}

static int lenovo_kb_input_event(struct input_dev *dev, unsigned int type,
				 unsigned int code, int value)
{
	struct lenovo_pogo_kb *kb = input_get_drvdata(dev);

	if (type == EV_MSC)
		return 0;

	if (type != EV_LED)
		return -EINVAL;

	if (code == LED_CAPSL) {
		assign_bit(KB_BIT_CAPS_LED, &kb->flags, !!value);
		if (test_bit(KB_BIT_LCD_ON, &kb->flags) &&
		    test_bit(KB_BIT_CONNECTED, &kb->flags))
			queue_work(kb->wq, &kb->capsled_work);
	}

	return 0;
}

static void lenovo_kb_report_kbd(struct lenovo_pogo_kb *kb, const u8 *pkt,
				 size_t len)
{
	struct input_dev *kdev = kb->kb_dev;
	const u8 *rep;
	int i, j;

	/* pkt[0]=0x11, pkt[1]=len(0x08), pkt[2..9]=8-byte HID boot report */
	if (!kdev || len < 10)
		return;

	rep = &pkt[2];

	/* Ignore HID ErrorRollOver (0x01) packets to preserve key state */
	for (i = 2; i < 8; i++) {
		if (rep[i] == 0x01)
			return;
	}

	/* Modifiers in rep[0] */
	for (i = 0; i < 8; i++) {
		bool old_v = (kb->prev_kbd[0] >> i) & 1;
		bool new_v = (rep[0] >> i) & 1;

		if (old_v != new_v)
			input_report_key(kdev, lenovo_hid_modifiers[i], new_v);
	}

	/* Released keys (present in prev_kbd[2..7], absent in rep[2..7]) */
	for (i = 2; i < 8; i++) {
		u8 code = kb->prev_kbd[i];
		bool found = false;

		if (code <= 3)
			continue;

		for (j = 2; j < 8; j++) {
			if (rep[j] == code) {
				found = true;
				break;
			}
		}
		if (!found && code < ARRAY_SIZE(lenovo_hid_keymap)) {
			u8 lkey = lenovo_hid_keymap[code];

			if (lkey != KEY_UNKNOWN && lkey)
				input_report_key(kdev, lkey, 0);
		}
	}

	/* Pressed keys (present in rep[2..7], absent in prev_kbd[2..7]) */
	for (i = 2; i < 8; i++) {
		u8 code = rep[i];
		bool found = false;

		if (code <= 3)
			continue;

		for (j = 2; j < 8; j++) {
			if (kb->prev_kbd[j] == code) {
				found = true;
				break;
			}
		}
		if (!found && code < ARRAY_SIZE(lenovo_hid_keymap)) {
			u8 lkey = lenovo_hid_keymap[code];

			if (lkey != KEY_UNKNOWN && lkey)
				input_report_key(kdev, lkey, 1);
		}
	}

	input_sync(kdev);
	memcpy(kb->prev_kbd, rep, 8);
}

static void lenovo_kb_emit_cuskey(struct input_dev *kdev, u16 usage, int pressed)
{
	size_t i;

	for (i = 0; i < ARRAY_SIZE(lenovo_cuskeys); i++) {
		if (lenovo_cuskeys[i].hid_usage == usage) {
			input_event(kdev, EV_MSC, MSC_SCAN,
				    lenovo_cuskeys[i].msc_scan);
			input_report_key(kdev, lenovo_cuskeys[i].linux_key,
					 pressed);
			return;
		}
	}

	input_event(kdev, EV_MSC, MSC_SCAN, 0x000c0000U | usage);
	input_report_key(kdev, KEY_UNKNOWN, pressed);
}

static void lenovo_kb_report_cuskey(struct lenovo_pogo_kb *kb, const u8 *pkt,
				    size_t len)
{
	struct input_dev *kdev = kb->kb_dev;
	u16 cur[2];
	int i, j;

	/* pkt[0]=0x12, pkt[1]=len(0x04), pkt[2..5]=two le16 consumer usages */
	if (!kdev || len < 6)
		return;

	cur[0] = pkt[2] | (pkt[3] << 8);
	cur[1] = pkt[4] | (pkt[5] << 8);

	/* Releases */
	for (i = 0; i < 2; i++) {
		u16 u = kb->prev_cuskey[i];
		bool found = false;

		if (!u)
			continue;
		for (j = 0; j < 2; j++) {
			if (cur[j] == u) {
				found = true;
				break;
			}
		}
		if (!found)
			lenovo_kb_emit_cuskey(kdev, u, 0);
	}

	/* Presses */
	for (i = 0; i < 2; i++) {
		u16 u = cur[i];
		bool found = false;

		if (!u)
			continue;
		for (j = 0; j < 2; j++) {
			if (kb->prev_cuskey[j] == u) {
				found = true;
				break;
			}
		}
		if (!found)
			lenovo_kb_emit_cuskey(kdev, u, 1);
	}

	input_sync(kdev);
	kb->prev_cuskey[0] = cur[0];
	kb->prev_cuskey[1] = cur[1];
}

static void lenovo_kb_report_touchpad(struct lenovo_pogo_kb *kb, const u8 *pkt,
				      size_t len)
{
	struct input_dev *tdev = kb->tp_dev;
	size_t data_len;
	int nfingers, i;
	u8 len_byte, btns;

	/* pkt[0]=0x13, pkt[1]=len(1+5*N), pkt[2]=btns, pkt[3..]=N*5 finger data */
	if (!tdev || len < 3)
		return;

	len_byte = pkt[1];
	nfingers = (len_byte >= 6) ? (len_byte - 1) / 5 : 0;
	if (nfingers > LENOVO_TP_MAX_SLOTS)
		nfingers = LENOVO_TP_MAX_SLOTS;

	data_len = 2 + (size_t)nfingers * 5;
	if (1 + data_len > len || data_len > sizeof(kb->prev_tp))
		return;

	if (memcmp(kb->prev_tp, &pkt[1], data_len) == 0)
		return;

	memcpy(kb->prev_tp, &pkt[1], data_len);
	btns = pkt[2];

	for (i = 0; i < nfingers; i++) {
		const u8 *f = &pkt[3 + i * 5];
		u8 status = f[0];
		int slot = status >> 4;
		bool down = !!(status & BIT(0));
		bool valid_finger = !!(status & BIT(2));
		u16 x = f[1] | (f[2] << 8);
		u16 y = f[3] | (f[4] << 8);

		if (slot >= LENOVO_TP_MAX_SLOTS)
			continue;

		input_mt_slot(tdev, slot);
		if (!down) {
			if (!valid_finger)
				input_mt_report_slot_state(tdev, MT_TOOL_PALM, true);
			input_mt_report_slot_state(tdev, MT_TOOL_FINGER, false);
		} else {
			input_mt_report_slot_state(tdev,
						   valid_finger ? MT_TOOL_FINGER : MT_TOOL_PALM,
						   true);
			input_report_abs(tdev, ABS_MT_POSITION_X, x);
			input_report_abs(tdev, ABS_MT_POSITION_Y, y);
		}
	}

	input_report_key(tdev, BTN_LEFT, !!(btns & (BIT(0) | BIT(1))));
	input_mt_sync_frame(tdev);
	input_sync(tdev);
}

static void lenovo_kb_handle_packet(struct lenovo_pogo_kb *kb, const u8 *pkt,
				    size_t len)
{
	unsigned long flags;
	u8 cmd;

	if (!len)
		return;

	cmd = pkt[0];
	switch (cmd) {
	case CMD_KBD_REPORT:
		scoped_guard(spinlock_irqsave, &kb->input_lock)
			lenovo_kb_report_kbd(kb, pkt, len);
		break;
	case CMD_CUSKEY_REPORT:
		scoped_guard(spinlock_irqsave, &kb->input_lock)
			lenovo_kb_report_cuskey(kb, pkt, len);
		break;
	case CMD_TOUCHPAD_REPORT:
		scoped_guard(spinlock_irqsave, &kb->input_lock)
			lenovo_kb_report_touchpad(kb, pkt, len);
		break;
	case CMD_KB_ENABLE_STATE:
		if (len >= 5)
			kb->kb_enable_state = !!pkt[4];
		break;
	case CMD_CONNECT_NOTIFY:
		if (len >= 3) {
			if (!test_bit(KB_BIT_CONNECTED, &kb->flags)) {
				dev_info(kb->dev, "pogo keyboard plug in (0x%02x)\n", pkt[2]);
				queue_work(kb->wq, &kb->connect_work);
			} else if (pkt[2] == 0x01) {
				dev_info(kb->dev, "pogo keyboard reset/re-init, restoring state\n");
				queue_work(kb->wq, &kb->restore_work);
			} else if (pkt[2] == 0x03 && kb->fw_init_pending) {
				dev_info(kb->dev, "pogo firmware init done, restoring LEDs\n");
				kb->fw_init_pending = false;
				queue_work(kb->wq, &kb->restore_work);
			}
		}
		break;
	case 0x75:
		if (len >= 3 && pkt[2] == 0x03)
			kb->fw_init_pending = true;
		break;
	case 0x6a:
	case 0x6b:
	case 0x70:
	case 0x71:
	case 0x83:
		spin_lock_irqsave(&kb->cmd_lock, flags);
		if (kb->cmd_waiting &&
		    (cmd == kb->cmd_request[0] ||
		     cmd == (u8)(kb->cmd_request[0] + 1)) &&
		    (!kb->cmd_echo_len ||
		     (len == kb->cmd_echo_len && !memcmp(pkt, kb->cmd_request, len)))) {
			size_t copy_len = min(len, sizeof(kb->cmd_resp));

			memcpy(kb->cmd_resp, pkt, copy_len);
			kb->cmd_resp_len = copy_len;
			kb->cmd_waiting = false;
			complete(&kb->cmd_done);
		}
		spin_unlock_irqrestore(&kb->cmd_lock, flags);
		break;
	default:
		if (cmd < CMD_MCU_ACK_MIN || cmd > CMD_MCU_ACK_MAX)
			dev_dbg(kb->dev, "unhandled cmd 0x%02x len=%zu\n", cmd, len);
		break;
	}
}

static size_t lenovo_kb_receive_buf(struct serdev_device *serdev,
				    const u8 *data, size_t count)
{
	struct lenovo_pogo_kb *kb = serdev_device_get_drvdata(serdev);
	u8 plain[LENOVO_KB_MAX_RAW_LEN];
	size_t i;
	int plen;

	for (i = 0; i < count; i++) {
		u8 b = data[i];

		switch (kb->rx_state) {
		case PPP_STATE_WAIT_FLAG:
			if (b == PPP_FLAG) {
				kb->rx_raw[0] = PPP_FLAG;
				kb->rx_len = 1;
				kb->rx_state = PPP_STATE_WAIT_ADDR;
			}
			break;
		case PPP_STATE_WAIT_ADDR:
			if (b == PPP_FLAG) {
				/* Stay on leading 0x7e until 0xff follows */
				break;
			} else if (b == PPP_ADDR) {
				kb->rx_raw[1] = PPP_ADDR;
				kb->rx_len = 2;
				kb->rx_state = PPP_STATE_IN_FRAME;
			} else {
				kb->rx_len = 0;
				kb->rx_state = PPP_STATE_WAIT_FLAG;
			}
			break;
		case PPP_STATE_IN_FRAME:
			if (kb->rx_len >= sizeof(kb->rx_raw)) {
				kb->rx_len = 0;
				kb->rx_state = PPP_STATE_WAIT_FLAG;
				break;
			}
			kb->rx_raw[kb->rx_len++] = b;
			if (b == PPP_FLAG) {
				if (kb->rx_len <= 4) {
					/* Back-to-back flag: treat as new frame start */
					kb->rx_raw[0] = PPP_FLAG;
					kb->rx_len = 1;
					kb->rx_state = PPP_STATE_WAIT_ADDR;
					break;
				}
				plen = lenovo_ppp_decode(kb->rx_raw, kb->rx_len,
							 plain, sizeof(plain));
				if (plen > 0)
					lenovo_kb_handle_packet(kb, plain, plen);
				kb->rx_len = 0;
				kb->rx_state = PPP_STATE_WAIT_FLAG;
			}
			break;
		}
	}

	return count;
}

static const struct serdev_device_ops lenovo_kb_serdev_ops = {
	.receive_buf = lenovo_kb_receive_buf,
	.write_wakeup = serdev_device_write_wakeup,
};

static int lenovo_kb_register_inputs(struct lenovo_pogo_kb *kb)
{
	struct input_dev *kdev, *tdev;
	size_t i;
	int ret;

	if (!kb->kb_dev) {
		kdev = input_allocate_device();
		if (!kdev)
			return -ENOMEM;

		kdev->name = "Lenovo Keyboard Pack For Yoga Tab Keyboard";
		kdev->phys = "input/lenovo_kb";
		kdev->id.bustype = BUS_HOST;
		kdev->id.vendor = LENOVO_KB_VENDOR_ID;
		kdev->id.product = LENOVO_KB_PRODUCT_ID;
		kdev->id.version = LENOVO_KB_VERSION;
		kdev->dev.parent = kb->dev;
		kdev->event = lenovo_kb_input_event;
		input_set_drvdata(kdev, kb);

		__set_bit(EV_KEY, kdev->evbit);
		__set_bit(EV_MSC, kdev->evbit);
		__set_bit(EV_LED, kdev->evbit);
		__set_bit(MSC_SCAN, kdev->mscbit);
		__set_bit(LED_CAPSL, kdev->ledbit);

		for (i = 4; i < ARRAY_SIZE(lenovo_hid_keymap); i++) {
			if (lenovo_hid_keymap[i] &&
			    lenovo_hid_keymap[i] != KEY_UNKNOWN)
				__set_bit(lenovo_hid_keymap[i], kdev->keybit);
		}
		for (i = 0; i < ARRAY_SIZE(lenovo_hid_modifiers); i++)
			__set_bit(lenovo_hid_modifiers[i], kdev->keybit);
		for (i = 0; i < ARRAY_SIZE(lenovo_cuskeys); i++) {
			if (lenovo_cuskeys[i].linux_key != KEY_UNKNOWN)
				__set_bit(lenovo_cuskeys[i].linux_key,
					  kdev->keybit);
		}
		__set_bit(KEY_UNKNOWN, kdev->keybit);
		input_enable_softrepeat(kdev, 0, 0);

		ret = input_register_device(kdev);
		if (ret) {
			input_free_device(kdev);
			return ret;
		}
		scoped_guard(spinlock_irqsave, &kb->input_lock)
			kb->kb_dev = kdev;
	}

	if (!kb->tp_dev) {
		tdev = input_allocate_device();
		if (!tdev)
			return -ENOMEM;

		tdev->name = "Lenovo Keyboard Pack For Yoga Tab Touchpad";
		tdev->phys = "input/lenovo_touchpad";
		tdev->id.bustype = BUS_HOST;
		tdev->id.vendor = LENOVO_KB_VENDOR_ID;
		tdev->id.product = LENOVO_KB_PRODUCT_ID;
		tdev->id.version = LENOVO_KB_VERSION;
		tdev->dev.parent = kb->dev;
		input_set_drvdata(tdev, kb);

		__set_bit(EV_KEY, tdev->evbit);
		__set_bit(EV_ABS, tdev->evbit);
		__set_bit(BTN_LEFT, tdev->keybit);
		__set_bit(BTN_TOUCH, tdev->keybit);
		__set_bit(INPUT_PROP_BUTTONPAD, tdev->propbit);

		input_set_abs_params(tdev, ABS_MT_POSITION_X, 0,
				     LENOVO_TP_MAX_X, 0, 0);
		input_set_abs_params(tdev, ABS_MT_POSITION_Y, 0,
				     LENOVO_TP_MAX_Y, 0, 0);
		input_set_abs_params(tdev, ABS_X, 0, LENOVO_TP_MAX_X, 0, 0);
		input_set_abs_params(tdev, ABS_Y, 0, LENOVO_TP_MAX_Y, 0, 0);
		input_set_abs_params(tdev, ABS_MT_TOOL_TYPE, 0, MT_TOOL_MAX,
				     0, 0);
		input_abs_set_res(tdev, ABS_X, 32);
		input_abs_set_res(tdev, ABS_Y, 32);
		input_abs_set_res(tdev, ABS_MT_POSITION_X, 32);
		input_abs_set_res(tdev, ABS_MT_POSITION_Y, 32);

		ret = input_mt_init_slots(tdev, LENOVO_TP_MAX_SLOTS,
					  INPUT_MT_POINTER | INPUT_MT_DROP_UNUSED);
		if (ret) {
			input_free_device(tdev);
			return ret;
		}

		ret = input_register_device(tdev);
		if (ret) {
			input_free_device(tdev);
			return ret;
		}
		scoped_guard(spinlock_irqsave, &kb->input_lock)
			kb->tp_dev = tdev;
	}

	return 0;
}

static void lenovo_kb_unregister_inputs(struct lenovo_pogo_kb *kb)
{
	struct input_dev *tdev, *kdev;

	scoped_guard(spinlock_irqsave, &kb->input_lock) {
		tdev = kb->tp_dev;
		kdev = kb->kb_dev;
		kb->tp_dev = NULL;
		kb->kb_dev = NULL;
		memset(kb->prev_kbd, 0, sizeof(kb->prev_kbd));
		memset(kb->prev_cuskey, 0, sizeof(kb->prev_cuskey));
		memset(kb->prev_tp, 0, sizeof(kb->prev_tp));
	}

	if (tdev)
		input_unregister_device(tdev);
	if (kdev)
		input_unregister_device(kdev);
}

static void lenovo_kb_hall_work_fn(struct work_struct *work)
{
	struct lenovo_pogo_kb *kb = container_of(work, struct lenovo_pogo_kb,
						 hall_work.work);
	bool plugged;

	mutex_lock(&kb->state_lock);
	plugged = gpiod_get_value_cansleep(kb->plug_gpio) > 0;

	if (plugged) {
		dev_info(kb->dev, "pogo keyboard attached, powering on\n");
		gpiod_set_value_cansleep(kb->power_en_gpio, 1);
	} else {
		dev_info(kb->dev, "pogo keyboard detached, powering off\n");
		gpiod_set_value_cansleep(kb->power_en_gpio, 0);
		msleep(LENOVO_POWER_OFF_WAIT_MS);
		clear_bit(KB_BIT_CONNECTED, &kb->flags);
		lenovo_kb_unregister_inputs(kb);
	}
	mutex_unlock(&kb->state_lock);
}

static void lenovo_kb_connect_work_fn(struct work_struct *work)
{
	struct lenovo_pogo_kb *kb = container_of(work, struct lenovo_pogo_kb,
						 connect_work);
	int ret;

	mutex_lock(&kb->state_lock);
	if (gpiod_get_value_cansleep(kb->plug_gpio) <= 0) {
		mutex_unlock(&kb->state_lock);
		return;
	}

	ret = lenovo_kb_register_inputs(kb);
	if (!ret) {
		set_bit(KB_BIT_CONNECTED, &kb->flags);
		if (test_bit(KB_BIT_LCD_ON, &kb->flags))
			lenovo_kb_restore_settings(kb);
	} else {
		dev_err(kb->dev, "failed to register input devices: %d\n", ret);
	}
	mutex_unlock(&kb->state_lock);
}

static void lenovo_kb_lcd_work_fn(struct work_struct *work)
{
	struct lenovo_pogo_kb *kb = container_of(work, struct lenovo_pogo_kb,
						 lcd_work);

	mutex_lock(&kb->state_lock);
	if (test_bit(KB_BIT_OTA_ACTIVE, &kb->flags) ||
	    !test_bit(KB_BIT_CONNECTED, &kb->flags)) {
		mutex_unlock(&kb->state_lock);
		return;
	}

	if (test_bit(KB_BIT_LCD_ON, &kb->flags)) {
		if (lenovo_kb_set_software_power(kb, true))
			dev_warn(kb->dev, "failed to wake keyboard MCU\n");
		lenovo_kb_restore_settings(kb);
	} else {
		lenovo_kb_release_all_keys(kb);
		if (lenovo_kb_set_software_power(kb, false))
			dev_warn(kb->dev, "failed to sleep keyboard MCU\n");
	}
	mutex_unlock(&kb->state_lock);
}

static void lenovo_kb_capsled_work_fn(struct work_struct *work)
{
	struct lenovo_pogo_kb *kb = container_of(work, struct lenovo_pogo_kb,
						 capsled_work);

	lenovo_kb_send_led_cmd(kb, SUBCMD_CAPS_LED,
			       test_bit(KB_BIT_CAPS_LED, &kb->flags));
}

static void lenovo_kb_restore_work_fn(struct work_struct *work)
{
	struct lenovo_pogo_kb *kb = container_of(work, struct lenovo_pogo_kb,
						 restore_work);

	mutex_lock(&kb->state_lock);
	if (test_bit(KB_BIT_CONNECTED, &kb->flags) &&
	    test_bit(KB_BIT_LCD_ON, &kb->flags)) {
		lenovo_kb_release_all_keys(kb);
		lenovo_kb_restore_settings(kb);
	}
	mutex_unlock(&kb->state_lock);
}

static irqreturn_t lenovo_kb_plug_irq(int irq, void *data)
{
	struct lenovo_pogo_kb *kb = data;

	pm_wakeup_event(kb->dev, 2000);
	mod_delayed_work(kb->wq, &kb->hall_work,
			 msecs_to_jiffies(LENOVO_PLUG_DEBOUNCE_MS));
	return IRQ_HANDLED;
}

static irqreturn_t lenovo_kb_wake_irq(int irq, void *data)
{
	struct lenovo_pogo_kb *kb = data;

	pm_wakeup_event(kb->dev, 1000);
	return IRQ_HANDLED;
}

#if IS_ENABLED(CONFIG_DRM)
static int lenovo_kb_panel_enabled(struct drm_panel_follower *follower)
{
	struct lenovo_pogo_kb *kb = container_of(follower, struct lenovo_pogo_kb,
						 panel_follower);

	set_bit(KB_BIT_LCD_ON, &kb->flags);
	pm_wakeup_event(kb->dev, 1000);
	queue_work(kb->wq, &kb->lcd_work);
	return 0;
}

static int lenovo_kb_panel_disabling(struct drm_panel_follower *follower)
{
	struct lenovo_pogo_kb *kb = container_of(follower, struct lenovo_pogo_kb,
						 panel_follower);

	clear_bit(KB_BIT_LCD_ON, &kb->flags);
	queue_work(kb->wq, &kb->lcd_work);
	return 0;
}

static const struct drm_panel_follower_funcs lenovo_kb_panel_funcs = {
	.panel_enabled = lenovo_kb_panel_enabled,
	.panel_disabling = lenovo_kb_panel_disabling,
};
#endif

static ssize_t connected_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct lenovo_pogo_kb *kb = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", test_bit(KB_BIT_CONNECTED, &kb->flags));
}
static DEVICE_ATTR_RO(connected);

static ssize_t plug_status_show(struct device *dev, struct device_attribute *attr,
				char *buf)
{
	struct lenovo_pogo_kb *kb = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", gpiod_get_value_cansleep(kb->plug_gpio) > 0);
}
static DEVICE_ATTR_RO(plug_status);

static ssize_t fnlock_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct lenovo_pogo_kb *kb = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", test_bit(KB_BIT_FNLOCK, &kb->flags));
}

static ssize_t fnlock_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct lenovo_pogo_kb *kb = dev_get_drvdata(dev);
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;

	assign_bit(KB_BIT_FNLOCK, &kb->flags, val);
	if (test_bit(KB_BIT_CONNECTED, &kb->flags) &&
	    test_bit(KB_BIT_LCD_ON, &kb->flags))
		lenovo_kb_send_led_cmd(kb, SUBCMD_FNLOCK, val);

	return count;
}
static DEVICE_ATTR_RW(fnlock);

static ssize_t touchpad_enable_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct lenovo_pogo_kb *kb = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", test_bit(KB_BIT_TP_ENABLED, &kb->flags));
}

static ssize_t touchpad_enable_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct lenovo_pogo_kb *kb = dev_get_drvdata(dev);
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;

	assign_bit(KB_BIT_TP_ENABLED, &kb->flags, val);
	if (test_bit(KB_BIT_CONNECTED, &kb->flags))
		lenovo_kb_send_led_cmd(kb, SUBCMD_TP_ENABLE, val);

	return count;
}
static DEVICE_ATTR_RW(touchpad_enable);

static ssize_t touchpad_autosleep_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct lenovo_pogo_kb *kb = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", test_bit(KB_BIT_TP_AUTOSLEEP, &kb->flags));
}

static ssize_t touchpad_autosleep_store(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t count)
{
	struct lenovo_pogo_kb *kb = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	guard(mutex)(&kb->state_lock);
	ret = lenovo_kb_set_tp_autosleep(kb, enable);
	if (ret)
		return ret;

	assign_bit(KB_BIT_TP_AUTOSLEEP, &kb->flags, enable);
	return count;
}
static DEVICE_ATTR_RW(touchpad_autosleep);

static struct attribute *lenovo_kb_attrs[] = {
	&dev_attr_connected.attr,
	&dev_attr_plug_status.attr,
	&dev_attr_fnlock.attr,
	&dev_attr_touchpad_enable.attr,
	&dev_attr_touchpad_autosleep.attr,
	NULL,
};
ATTRIBUTE_GROUPS(lenovo_kb);

static void lenovo_kb_shutdown(struct lenovo_pogo_kb *kb)
{
	/* The UART can still deliver ACKs while pending work finishes. */
	disable_delayed_work_sync(&kb->hall_work);
	disable_work_sync(&kb->connect_work);
	disable_work_sync(&kb->lcd_work);
	disable_work_sync(&kb->restore_work);
	disable_work_sync(&kb->capsled_work);

	serdev_device_close(kb->serdev);
	kb->serdev_open = false;
	gpiod_set_value_cansleep(kb->power_en_gpio, 0);
	lenovo_kb_unregister_inputs(kb);
	device_init_wakeup(kb->dev, false);
	destroy_workqueue(kb->wq);
}

static int lenovo_kb_probe(struct serdev_device *serdev)
{
	struct device *dev = &serdev->dev;
	struct lenovo_pogo_kb *kb;
	int ret;

	kb = devm_kzalloc(dev, sizeof(*kb), GFP_KERNEL);
	if (!kb)
		return -ENOMEM;

	kb->serdev = serdev;
	kb->dev = dev;
	serdev_device_set_drvdata(serdev, kb);

	mutex_init(&kb->state_lock);
	mutex_init(&kb->tx_lock);
	spin_lock_init(&kb->input_lock);
	spin_lock_init(&kb->cmd_lock);
	init_completion(&kb->cmd_done);

	/* Default LCD active until panel follower reports otherwise */
	set_bit(KB_BIT_LCD_ON, &kb->flags);
	set_bit(KB_BIT_TP_ENABLED, &kb->flags);

	kb->power_en_gpio = devm_gpiod_get(dev, "power-en", GPIOD_OUT_LOW);
	if (IS_ERR(kb->power_en_gpio))
		return dev_err_probe(dev, PTR_ERR(kb->power_en_gpio),
				     "failed to get power-en GPIO\n");

	kb->plug_gpio = devm_gpiod_get(dev, "plug", GPIOD_IN);
	if (IS_ERR(kb->plug_gpio))
		return dev_err_probe(dev, PTR_ERR(kb->plug_gpio),
				     "failed to get plug GPIO\n");

	kb->wake_gpio = devm_gpiod_get(dev, "uart-wake", GPIOD_IN);
	if (IS_ERR(kb->wake_gpio))
		return dev_err_probe(dev, PTR_ERR(kb->wake_gpio),
				     "failed to get uart-wake GPIO\n");

	kb->plug_irq = gpiod_to_irq(kb->plug_gpio);
	if (kb->plug_irq < 0)
		return kb->plug_irq;

	kb->wake_irq = gpiod_to_irq(kb->wake_gpio);
	if (kb->wake_irq < 0)
		return kb->wake_irq;

	kb->wq = alloc_ordered_workqueue("lenovo_pogo_kb", 0);
	if (!kb->wq)
		return -ENOMEM;

	INIT_DELAYED_WORK(&kb->hall_work, lenovo_kb_hall_work_fn);
	INIT_WORK(&kb->connect_work, lenovo_kb_connect_work_fn);
	INIT_WORK(&kb->lcd_work, lenovo_kb_lcd_work_fn);
	INIT_WORK(&kb->capsled_work, lenovo_kb_capsled_work_fn);
	INIT_WORK(&kb->restore_work, lenovo_kb_restore_work_fn);

	device_init_wakeup(dev, true);

	serdev_device_set_client_ops(serdev, &lenovo_kb_serdev_ops);
	ret = serdev_device_open(serdev);
	if (ret) {
		device_init_wakeup(dev, false);
		destroy_workqueue(kb->wq);
		return dev_err_probe(dev, ret, "failed to open serdev\n");
	}
	kb->serdev_open = true;

	serdev_device_set_baudrate(serdev, LENOVO_KB_BAUDRATE);
	serdev_device_set_flow_control(serdev, false);
	serdev_device_set_parity(serdev, SERDEV_PARITY_NONE);

#if IS_ENABLED(CONFIG_DRM)
	if (device_property_present(dev, "panel")) {
		kb->panel_follower.funcs = &lenovo_kb_panel_funcs;
		ret = drm_panel_add_follower(dev, &kb->panel_follower);
		if (ret) {
			dev_err_probe(dev, ret,
				      "failed to register panel follower\n");
			goto err_close;
		}
		kb->panel_follower_registered = true;
	}
#endif

	ret = devm_request_threaded_irq(dev, kb->plug_irq, NULL,
					lenovo_kb_plug_irq,
					IRQF_TRIGGER_RISING |
					IRQF_TRIGGER_FALLING |
					IRQF_ONESHOT,
					"lenovo-kb-plug", kb);
	if (ret)
		goto err_follower;

	ret = devm_request_threaded_irq(dev, kb->wake_irq, NULL,
					lenovo_kb_wake_irq,
					IRQF_TRIGGER_FALLING |
					IRQF_ONESHOT |
					IRQF_NO_AUTOEN,
					"lenovo-kb-wake", kb);
	if (ret) {
		devm_free_irq(dev, kb->plug_irq, kb);
		goto err_follower;
	}

	/* Trigger initial plug check if keyboard is already attached at boot */
	queue_delayed_work(kb->wq, &kb->hall_work, msecs_to_jiffies(20));

	return 0;

err_follower:
#if IS_ENABLED(CONFIG_DRM)
	if (kb->panel_follower_registered) {
		drm_panel_remove_follower(&kb->panel_follower);
		kb->panel_follower_registered = false;
	}
#endif
err_close:
	lenovo_kb_shutdown(kb);
	return ret;
}

static void lenovo_kb_remove(struct serdev_device *serdev)
{
	struct lenovo_pogo_kb *kb = serdev_device_get_drvdata(serdev);

#if IS_ENABLED(CONFIG_DRM)
	if (kb->panel_follower_registered)
		drm_panel_remove_follower(&kb->panel_follower);
#endif
	devm_free_irq(kb->dev, kb->plug_irq, kb);
	lenovo_kb_shutdown(kb);
}

static int lenovo_kb_suspend(struct device *dev)
{
	struct lenovo_pogo_kb *kb = dev_get_drvdata(dev);

	if (device_may_wakeup(dev)) {
		if (gpiod_get_value_cansleep(kb->plug_gpio) > 0) {
			kb->wake_irq_wake = !enable_irq_wake(kb->wake_irq);
			if (kb->wake_irq_wake)
				enable_irq(kb->wake_irq);
		}
		kb->plug_irq_wake = !enable_irq_wake(kb->plug_irq);
	}
	return 0;
}

static int lenovo_kb_resume(struct device *dev)
{
	struct lenovo_pogo_kb *kb = dev_get_drvdata(dev);

	if (device_may_wakeup(dev)) {
		if (kb->plug_irq_wake) {
			disable_irq_wake(kb->plug_irq);
			kb->plug_irq_wake = false;
		}
		if (kb->wake_irq_wake) {
			disable_irq(kb->wake_irq);
			disable_irq_wake(kb->wake_irq);
			kb->wake_irq_wake = false;
		}
	}
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(lenovo_kb_pm_ops, lenovo_kb_suspend,
				lenovo_kb_resume);

static const struct of_device_id lenovo_kb_of_match[] = {
	{ .compatible = "lenovo,tb378fc-pogo-keyboard" },
	{}
};
MODULE_DEVICE_TABLE(of, lenovo_kb_of_match);

static struct serdev_device_driver lenovo_kb_driver = {
	.probe = lenovo_kb_probe,
	.remove = lenovo_kb_remove,
	.driver = {
		.name = DRV_NAME,
		.of_match_table = lenovo_kb_of_match,
		.pm = pm_sleep_ptr(&lenovo_kb_pm_ops),
		.dev_groups = lenovo_kb_groups,
	},
};
module_serdev_device_driver(lenovo_kb_driver);

MODULE_DESCRIPTION("Lenovo TB378FC Pogo-Pin Keyboard and Touchpad driver");
MODULE_LICENSE("GPL");
