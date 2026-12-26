/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_SASHIMIPLUS_H
#define _LINUX_SASHIMIPLUS_H

#include <linux/types.h>

extern bool sashimiplus_disable_thermal;
extern bool sashimiplus_disable_wifi_limit;
extern bool sashimiplus_touch_boost;
extern bool wq_power_efficient;

void sashimiplus_apply_touch_boost(bool enable);

#endif /* _LINUX_SASHIMIPLUS_H */
