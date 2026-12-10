/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_QCOM_WCD939X_USBSS_H
#define __LINUX_SOC_QCOM_WCD939X_USBSS_H

#include <linux/types.h>

#if IS_REACHABLE(CONFIG_TYPEC_MUX_WCD939X_USBSS)
int wcd939x_usbss_audio_config(bool active);
int wcd939x_usbss_zdet_prepare(bool enable, u8 saved[4]);
#else
static inline int wcd939x_usbss_audio_config(bool active)
{
	return 0;
}

static inline int wcd939x_usbss_zdet_prepare(bool enable, u8 saved[4])
{
	return 0;
}
#endif

#endif /* __LINUX_SOC_QCOM_WCD939X_USBSS_H */
