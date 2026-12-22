/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * CPM power-management firmware of Google Tensor G6 (Malibu)
 */

#ifndef __LINUX_SOC_GOOGLE_MBU_CPM_H
#define __LINUX_SOC_GOOGLE_MBU_CPM_H

#include <linux/types.h>

struct device;
struct mbu_cpm;

#define MBU_CPM_MAX_LEVELS	32

/**
 * struct mbu_cpm_opp - one performance level of a DVFS domain
 * @freq_mhz: frequency
 * @volt_mv: voltage, or 0 if the firmware does not tell
 * @supported: whether this chip can use the level
 */
struct mbu_cpm_opp {
	u32 freq_mhz;
	u32 volt_mv;
	bool supported;
};

typedef void (*mbu_cpm_power_fn)(void *data, u32 domain);

struct mbu_cpm *mbu_cpm_get(struct device *dev);

int mbu_cpm_get_opps(struct mbu_cpm *cpm, const char *domain,
		     struct mbu_cpm_opp opps[MBU_CPM_MAX_LEVELS]);

int mbu_cpm_mbfs_lookup(struct mbu_cpm *cpm, const char *path, u32 *handle);
int mbu_cpm_mbfs_read(struct mbu_cpm *cpm, u32 handle, u64 *val);
int mbu_cpm_mbfs_write(struct mbu_cpm *cpm, u32 handle, u64 val);

void mbu_cpm_set_power_handler(struct mbu_cpm *cpm, mbu_cpm_power_fn fn, void *data);

#endif /* __LINUX_SOC_GOOGLE_MBU_CPM_H */
