// SPDX-License-Identifier: GPL-2.0-only
/*
 * CPM power domains of Google Tensor G6 (Malibu)
 *
 * The SoC is divided into subsystems (SSWRP), which the CPM firmware powers.
 * Each one has a file in the CPM's file system. Writing 1 votes for the domain
 * to be on, and 0 takes the vote back. If nothing has to be switched, the write
 * is done at once. If not, it returns -EAGAIN, and the CPM sends a message when
 * it has finished. The file reads as 1 only from then on.
 *
 * Access to a domain that is off is a fatal bus error. So whenever the CPM does
 * not confirm that a domain is on, it counts as off, and its devices do not
 * probe or resume.
 *
 * The files, numbers and flags follow Google's GPL-2.0 driver and Devicetree,
 * google-modules/soc/rdo/power-controller/power_controller_main.c and
 * malibu-power-domains.dtsi, Copyright 2023-2025 Google LLC. Theirs panics if
 * the message does not come. It also leaves some domains off after a system
 * resume until they are used, which is not done here.
 */

#include <linux/array_size.h>
#include <linux/completion.h>
#include <linux/container_of.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/jiffies.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/soc/google/mbu-cpm.h>

#include <dt-bindings/power/google,mbu-cpm.h>

#define MBU_CPM_PD_COUNT	(MBU_CPM_PD_TPU + 1)
#define MBU_CPM_PD_TIMEOUT_MS	3000

/* What a file reads as. The first two can be written. */
#define VOTE_OFF		0
#define VOTE_ON			1
#define VOTE_PENDING		2

struct mbu_cpm_pd_desc {
	const char *name;
	const char *path;
	unsigned int flags;
};

struct mbu_cpm_pd {
	struct generic_pm_domain genpd;
	struct device *dev;
	struct mbu_cpm *cpm;
	u32 handle;
	struct completion done;		/* the CPM has sent its message */
};

struct mbu_cpm_pds {
	struct genpd_onecell_data onecell;
	struct generic_pm_domain *domains[MBU_CPM_PD_COUNT];
};

#define MBU_CPM_PD(_name, _file, _flags) {		\
	.name = "sswrp_" _name,				\
	.path = "syspm/clients/vm1/" _file,		\
	.flags = _flags,				\
}

/* Only the domains that mbu.dtsi has devices in. The others are left alone. */
static const struct mbu_cpm_pd_desc mbu_cpm_pd_descs[MBU_CPM_PD_COUNT] = {
	[MBU_CPM_PD_AURDSP] = MBU_CPM_PD("aurdsp", "aurdsp.v", 0),
	[MBU_CPM_PD_CODEC_3P] = MBU_CPM_PD("codec_3p", "codec_3p.v", 0),
	[MBU_CPM_PD_DPU] = MBU_CPM_PD("dpu", "dpu.v", 0),
	[MBU_CPM_PD_G2D] = MBU_CPM_PD("g2d", "g2d.v", 0),
	[MBU_CPM_PD_GCV] = MBU_CPM_PD("gcv", "gcv.v", 0),
	[MBU_CPM_PD_GPU] = MBU_CPM_PD("gpu", "gpu.v", 0),
	[MBU_CPM_PD_HSIO_N] = MBU_CPM_PD("hsio_n", "hsio_n.v", 0),
	/* It has the UFS storage, which Google's driver keeps on as well */
	[MBU_CPM_PD_HSIO_S] = MBU_CPM_PD("hsio_s", "hsio_s.v", GENPD_FLAG_ALWAYS_ON),
	[MBU_CPM_PD_ISPBE] = MBU_CPM_PD("ispbe", "ispbe.v", 0),
	[MBU_CPM_PD_ISPFE] = MBU_CPM_PD("ispfe", "ispfe.v", 0),
	[MBU_CPM_PD_PCIE] = MBU_CPM_PD("pcie", "pcie.v", 0),
	[MBU_CPM_PD_TPU] = MBU_CPM_PD("tpu", "tpu.v", GENPD_FLAG_ACTIVE_WAKEUP),
};

/* Interrupt context */
static void mbu_cpm_pd_switched(void *data, u32 domain)
{
	struct mbu_cpm_pds *pds = data;

	if (domain < MBU_CPM_PD_COUNT && pds->domains[domain])
		complete(&container_of(pds->domains[domain], struct mbu_cpm_pd, genpd)->done);
}

/*
 * Wait until the CPM has carried out a vote. The message alone does not prove
 * it: it can belong to an earlier vote that we gave up on.
 */
static int mbu_cpm_pd_wait(struct mbu_cpm_pd *pd, u64 vote)
{
	unsigned long end = jiffies + msecs_to_jiffies(MBU_CPM_PD_TIMEOUT_MS);
	unsigned long now = jiffies;
	bool message;
	u64 val;
	int ret;

	do {
		message = wait_for_completion_timeout(&pd->done, end - now);
		ret = mbu_cpm_mbfs_read(pd->cpm, pd->handle, &val);
		if (ret)
			return ret;
		if (val == vote) {
			if (!message)
				dev_warn(pd->dev, "%s: no message from the CPM\n",
					 pd->genpd.name);
			return 0;
		}
		now = jiffies;
	} while (message && time_before(now, end));

	return -ETIMEDOUT;
}

static int mbu_cpm_pd_power_on(struct generic_pm_domain *genpd)
{
	struct mbu_cpm_pd *pd = container_of(genpd, struct mbu_cpm_pd, genpd);
	int ret;

	reinit_completion(&pd->done);
	ret = mbu_cpm_mbfs_write(pd->cpm, pd->handle, VOTE_ON);
	if (ret == -EAGAIN)
		ret = mbu_cpm_pd_wait(pd, VOTE_ON);
	if (ret) {
		dev_err(pd->dev, "%s: cannot power on: %d\n", genpd->name, ret);
		/* If it still comes on later, nobody would turn it off again */
		mbu_cpm_mbfs_write(pd->cpm, pd->handle, VOTE_OFF);
	}

	return ret;
}

static int mbu_cpm_pd_power_off(struct generic_pm_domain *genpd)
{
	struct mbu_cpm_pd *pd = container_of(genpd, struct mbu_cpm_pd, genpd);
	bool accepted;
	u64 val;
	int ret;

	reinit_completion(&pd->done);
	ret = mbu_cpm_mbfs_write(pd->cpm, pd->handle, VOTE_OFF);
	accepted = ret == -EAGAIN;
	if (accepted)
		ret = mbu_cpm_pd_wait(pd, VOTE_OFF);
	if (!ret)
		return 0;

	dev_err(pd->dev, "%s: cannot power off: %d\n", genpd->name, ret);

	/*
	 * An error tells genpd that the domain is still on, and it would not
	 * vote again before the next use. So return one only if the CPM has
	 * refused, and says that our vote still counts.
	 */
	if (!accepted && ret != -ETIMEDOUT &&
	    !mbu_cpm_mbfs_read(pd->cpm, pd->handle, &val) && val == VOTE_ON)
		return ret;

	return 0;
}

static int mbu_cpm_pd_create(struct device *dev, struct mbu_cpm *cpm,
			     struct mbu_cpm_pds *pds, unsigned int id)
{
	const struct mbu_cpm_pd_desc *desc = &mbu_cpm_pd_descs[id];
	struct mbu_cpm_pd *pd;
	u64 val;
	int ret;

	pd = devm_kzalloc(dev, sizeof(*pd), GFP_KERNEL);
	if (!pd)
		return -ENOMEM;

	pd->dev = dev;
	pd->cpm = cpm;
	init_completion(&pd->done);
	pd->genpd.name = desc->name;
	pd->genpd.flags = desc->flags;
	pd->genpd.power_on = mbu_cpm_pd_power_on;
	pd->genpd.power_off = mbu_cpm_pd_power_off;

	ret = mbu_cpm_mbfs_lookup(cpm, desc->path, &pd->handle);
	if (ret)
		return ret;
	ret = mbu_cpm_mbfs_read(cpm, pd->handle, &val);
	if (ret)
		return ret;

	/* From here on, mbu_cpm_pd_switched() finds it */
	pds->domains[id] = &pd->genpd;

	/* genpd wants these to be on already */
	if (val != VOTE_ON && (desc->flags & GENPD_FLAG_ALWAYS_ON)) {
		ret = mbu_cpm_pd_power_on(&pd->genpd);
		if (ret) {
			/* Not -ETIMEDOUT: the CPM does answer */
			ret = -EIO;
			goto err_forget;
		}
		val = VOTE_ON;
	}

	ret = pm_genpd_init(&pd->genpd, NULL, val != VOTE_ON);
	if (ret)
		goto err_forget;

	return 0;

err_forget:
	pds->domains[id] = NULL;
	return ret;
}

static int mbu_cpm_pd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mbu_cpm *cpm = dev_get_drvdata(dev->parent);
	struct mbu_cpm_pds *pds;
	unsigned int i;
	int ret;

	pds = devm_kzalloc(dev, sizeof(*pds), GFP_KERNEL);
	if (!pds)
		return -ENOMEM;
	pds->onecell.domains = pds->domains;
	pds->onecell.num_domains = MBU_CPM_PD_COUNT;

	mbu_cpm_set_power_handler(cpm, mbu_cpm_pd_switched, pds);

	for (i = 0; i < MBU_CPM_PD_COUNT; i++) {
		if (!mbu_cpm_pd_descs[i].name)
			continue;

		ret = mbu_cpm_pd_create(dev, cpm, pds, i);
		if (!ret)
			continue;

		dev_err(dev, "%s: not usable: %d\n", mbu_cpm_pd_descs[i].name, ret);
		/* The others may be fine, unless it is the CPM that is stuck */
		if (ret == -ETIMEDOUT || ret == -EBUSY || ret == -ENOMEM)
			goto err_remove;
	}

	ret = of_genpd_add_provider_onecell(dev->parent->of_node, &pds->onecell);
	if (ret)
		goto err_remove;

	return 0;

err_remove:
	mbu_cpm_set_power_handler(cpm, NULL, NULL);
	for (i = 0; i < MBU_CPM_PD_COUNT; i++)
		if (pds->domains[i])
			pm_genpd_remove(pds->domains[i]);
	return ret;
}

static struct platform_driver mbu_cpm_pd_driver = {
	.probe = mbu_cpm_pd_probe,
	.driver = {
		.name = "google-mbu-cpm-pd",
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mbu_cpm_pd_driver);

#if IS_ENABLED(CONFIG_GOOGLE_MBU_CPM_PD_KUNIT_TEST)
#include "mbu-cpm-pd-test.c"
#endif
