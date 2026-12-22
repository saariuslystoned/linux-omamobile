// SPDX-License-Identifier: GPL-2.0-only
/*
 * GPU performance states of Google Tensor G6 (Malibu)
 *
 * A state machine (PFSM) next to the GPU switches its clock and voltage between
 * performance levels. Level 0 is the fastest. The frequency of each level
 * differs between chips, so it is read from the CPM firmware.
 *
 * With each level goes a vote for the performance of the memory controller and
 * the fabric. The vote registers are in the middle of the block of a separate
 * device, the IRM, which owns that address range.
 *
 * All these registers can be accessed only while the GPU's power domain is on.
 * Runtime PM tells this driver when that is. The GPU is the consumer of this
 * clock, so its device link resumes this device before the GPU. The clock
 * operations never power up anything: a rate that is set while the domain is
 * off takes effect when it comes on.
 *
 * Register names and the sequence follow Google's GPL-2.0 driver,
 * google-modules/soc/rdo/lpcm/gpu/gpu_pf_state.c, Copyright (C) 2023 Google LLC.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk-provider.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/soc/google/mbu-cpm.h>
#include <linux/units.h>

#define PFSM_CONFIG			0x0
#define PFSM_CONFIG_SW_MODE		BIT(0)
#define PFSM_CONFIG_LEVEL		GENMASK(5, 1)
#define PFSM_START			0x4
#define PFSM_STATUS			0x8
#define PFSM_STATUS_LEVEL		GENMASK(4, 0)
#define PFSM_STATUS_VALID		BIT(5)
#define PFSM_STATUS_BUSY		BIT(6)
#define PFSM_STATUS_PFSM_ERR		BIT(8)
#define PFSM_STATUS_SEQ_ERR		BIT(9)
#define PFSM_STATUS_ERR			(PFSM_STATUS_PFSM_ERR | PFSM_STATUS_SEQ_ERR)

/* The BUSY bit can drop out for a moment. Trust only this many reads in a row. */
#define PFSM_STATUS_READS		4
#define PFSM_POLL_US			10
#define PFSM_TIMEOUT_US			2000

#define FABRIC_VOTE			0x1c
#define FABRIC_VOTE_VALID		BIT(15)
#define FABRIC_VOTE_FABHBW		GENMASK(11, 8)
#define FABRIC_VOTE_MEMSS		GENMASK(7, 4)
#define FABRIC_VOTE_GMC			GENMASK(3, 0)
#define FABRIC_VOTE_TRIGGER		0x24	/* 0x40 on Tensor G5 */

struct mbu_gpu_vote {
	u32 fabhbw;
	u32 memss;
	u32 gmc;
};

struct mbu_gpu_pf {
	struct device *dev;
	struct clk_hw hw;
	void __iomem *pfsm;
	void __iomem *fabric;

	int num_levels;
	int slowest;			/* level */
	struct mbu_cpm_opp opps[MBU_CPM_MAX_LEVELS];
	struct mbu_gpu_vote votes[MBU_CPM_MAX_LEVELS];

	struct mutex lock;		/* registers and the fields below */
	bool powered;
	int level;			/* wanted */
};

static unsigned long mbu_gpu_level_rate(struct mbu_gpu_pf *pf, int level)
{
	return pf->opps[level].freq_mhz * HZ_PER_MHZ;
}

/* Several reads in one: BUSY if any of them has it, VALID only if all have it */
static u32 mbu_gpu_pfsm_status(struct mbu_gpu_pf *pf)
{
	u32 busy = 0, valid = PFSM_STATUS_VALID, status = 0;
	int i;

	for (i = 0; i < PFSM_STATUS_READS; i++) {
		status = readl(pf->pfsm + PFSM_STATUS);
		busy |= status & PFSM_STATUS_BUSY;
		valid &= status;
	}

	return (status & ~(PFSM_STATUS_BUSY | PFSM_STATUS_VALID)) | busy | valid;
}

static int mbu_gpu_pfsm_set_level(struct mbu_gpu_pf *pf, int level)
{
	u32 status;
	int ret;

	ret = read_poll_timeout(mbu_gpu_pfsm_status, status,
				(status & (PFSM_STATUS_BUSY | PFSM_STATUS_VALID)) ==
				PFSM_STATUS_VALID,
				PFSM_POLL_US, PFSM_TIMEOUT_US, false, pf);
	if (ret) {
		dev_err(pf->dev, "not ready for level %d, status %#x\n", level, status);
		return ret;
	}

	/* Asking for the level it is at leaves the state machine busy forever */
	if (FIELD_GET(PFSM_STATUS_LEVEL, status) == level)
		return 0;

	writel(PFSM_CONFIG_SW_MODE | FIELD_PREP(PFSM_CONFIG_LEVEL, level),
	       pf->pfsm + PFSM_CONFIG);
	writel(1, pf->pfsm + PFSM_START);

	ret = read_poll_timeout(mbu_gpu_pfsm_status, status,
				!(status & PFSM_STATUS_BUSY) &&
				((status & PFSM_STATUS_ERR) ||
				 ((status & PFSM_STATUS_VALID) &&
				  FIELD_GET(PFSM_STATUS_LEVEL, status) == level)),
				PFSM_POLL_US, PFSM_TIMEOUT_US, false, pf);
	if (!ret && (status & PFSM_STATUS_ERR))
		ret = -EIO;
	if (ret)
		dev_err(pf->dev, "switch to level %d failed, status %#x\n", level, status);

	return ret;
}

static void mbu_gpu_vote_level(struct mbu_gpu_pf *pf, int level)
{
	const struct mbu_gpu_vote *vote = &pf->votes[level];

	writel(FABRIC_VOTE_VALID |
	       FIELD_PREP(FABRIC_VOTE_FABHBW, vote->fabhbw) |
	       FIELD_PREP(FABRIC_VOTE_MEMSS, vote->memss) |
	       FIELD_PREP(FABRIC_VOTE_GMC, vote->gmc),
	       pf->fabric + FABRIC_VOTE);
	writel(1, pf->fabric + FABRIC_VOTE_TRIGGER);
}

static int mbu_gpu_set_level(struct mbu_gpu_pf *pf, int level)
{
	int ret;

	ret = mbu_gpu_pfsm_set_level(pf, level);
	if (!ret)
		mbu_gpu_vote_level(pf, level);

	return ret;
}

static int mbu_gpu_pf_set_rate(struct clk_hw *hw, unsigned long rate,
			       unsigned long parent_rate)
{
	struct mbu_gpu_pf *pf = container_of(hw, struct mbu_gpu_pf, hw);
	int level, ret;

	for (level = 0; level < pf->num_levels; level++)
		if (pf->opps[level].supported && mbu_gpu_level_rate(pf, level) == rate)
			break;
	if (level == pf->num_levels)
		return -EINVAL;

	/* Runtime suspend takes the lock too, so the domain stays on */
	guard(mutex)(&pf->lock);

	if (pf->powered) {
		ret = mbu_gpu_set_level(pf, level);
		if (ret)
			return ret;
	}
	pf->level = level;

	return 0;
}

static int mbu_gpu_pf_determine_rate(struct clk_hw *hw, struct clk_rate_request *req)
{
	struct mbu_gpu_pf *pf = container_of(hw, struct mbu_gpu_pf, hw);
	unsigned long rate = 0;
	int level;

	/* The slowest one that is fast enough, or else the fastest */
	for (level = pf->num_levels - 1; level >= 0; level--) {
		if (!pf->opps[level].supported)
			continue;
		rate = mbu_gpu_level_rate(pf, level);
		if (rate >= req->rate)
			break;
	}
	req->rate = rate;

	return 0;
}

static unsigned long mbu_gpu_pf_recalc_rate(struct clk_hw *hw, unsigned long parent_rate)
{
	struct mbu_gpu_pf *pf = container_of(hw, struct mbu_gpu_pf, hw);

	guard(mutex)(&pf->lock);

	return mbu_gpu_level_rate(pf, pf->level);
}

static const struct clk_ops mbu_gpu_pf_clk_ops = {
	.set_rate = mbu_gpu_pf_set_rate,
	.determine_rate = mbu_gpu_pf_determine_rate,
	.recalc_rate = mbu_gpu_pf_recalc_rate,
};

/*
 * Neither callback reports a failed switch. The error would keep the GPU from
 * powering up or down, and it can run at the wrong rate.
 */
static int mbu_gpu_pf_runtime_suspend(struct device *dev)
{
	struct mbu_gpu_pf *pf = dev_get_drvdata(dev);

	guard(mutex)(&pf->lock);

	/* The IRM is not in the GPU's domain, so the vote outlives it */
	mbu_gpu_vote_level(pf, pf->slowest);
	pf->powered = false;

	return 0;
}

static int mbu_gpu_pf_runtime_resume(struct device *dev)
{
	struct mbu_gpu_pf *pf = dev_get_drvdata(dev);

	guard(mutex)(&pf->lock);

	pf->powered = true;
	mbu_gpu_set_level(pf, pf->level);

	return 0;
}

static DEFINE_RUNTIME_DEV_PM_OPS(mbu_gpu_pf_pm_ops, mbu_gpu_pf_runtime_suspend,
				 mbu_gpu_pf_runtime_resume, NULL);

static int mbu_gpu_pf_get_levels(struct mbu_gpu_pf *pf)
{
	static const char prop[] = "google,pf-state-rates";
	const int cols = sizeof(pf->votes[0]) / sizeof(u32);
	struct device *dev = pf->dev;
	int cells, rows, levels, i, ret;
	struct mbu_cpm *cpm;

	cells = of_property_count_u32_elems(dev->of_node, prop);
	if (cells <= 0 || cells % cols || cells > MBU_CPM_MAX_LEVELS * cols)
		return dev_err_probe(dev, -EINVAL, "%s: bad size\n", prop);
	rows = cells / cols;
	ret = of_property_read_u32_array(dev->of_node, prop, &pf->votes[0].fabhbw, cells);
	if (ret)
		return ret;
	for (i = 0; i < rows; i++)
		if (max3(pf->votes[i].fabhbw, pf->votes[i].memss, pf->votes[i].gmc) > 0xf)
			return dev_err_probe(dev, -EINVAL, "%s: bad vote for level %d\n",
					     prop, i);

	cpm = mbu_cpm_get(dev);
	if (IS_ERR(cpm))
		return dev_err_probe(dev, PTR_ERR(cpm), "no CPM\n");
	levels = mbu_cpm_get_opps(cpm, "gpu", pf->opps);
	if (levels < 0)
		return dev_err_probe(dev, levels, "no frequency table\n");

	/* A level is of use only if both its rate and its vote are known */
	pf->num_levels = min(levels, rows);
	if (levels != rows)
		dev_warn(dev, "%d levels, but votes for %d\n", levels, rows);

	for (i = 0, levels = 0; i < pf->num_levels; i++) {
		if (!pf->opps[i].supported)
			continue;
		pf->slowest = i;
		levels++;
	}
	if (!levels)
		return dev_err_probe(dev, -EINVAL, "no usable level\n");

	return 0;
}

static int mbu_gpu_pf_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_init_data init = {
		.name = "gpu_pf_state",
		.ops = &mbu_gpu_pf_clk_ops,
	};
	struct mbu_gpu_pf *pf;
	struct resource *res;
	int ret;

	/* Without it, the first access would be a fatal bus error */
	if (!dev->pm_domain)
		return dev_err_probe(dev, -ENODEV, "no power domain\n");

	pf = devm_kzalloc(dev, sizeof(*pf), GFP_KERNEL);
	if (!pf)
		return -ENOMEM;

	pf->dev = dev;
	mutex_init(&pf->lock);
	platform_set_drvdata(pdev, pf);

	pf->pfsm = devm_platform_ioremap_resource_byname(pdev, "pfsm-ns");
	if (IS_ERR(pf->pfsm))
		return PTR_ERR(pf->pfsm);

	/* Not requested: this range is inside that of the IRM */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "fabric_vote");
	if (!res || resource_size(res) < FABRIC_VOTE_TRIGGER + sizeof(u32))
		return dev_err_probe(dev, -EINVAL, "bad fabric_vote registers\n");
	pf->fabric = devm_ioremap(dev, res->start, resource_size(res));
	if (!pf->fabric)
		return -ENOMEM;

	ret = mbu_gpu_pf_get_levels(pf);
	if (ret)
		return ret;
	pf->level = pf->slowest;

	pf->hw.init = &init;
	ret = devm_clk_hw_register(dev, &pf->hw);
	if (ret)
		return ret;

	/*
	 * Only now: if runtime PM was on already, the clock core would resume
	 * this device around every operation.
	 */
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &pf->hw);
}

static const struct of_device_id mbu_gpu_pf_of_match[] = {
	{ .compatible = "google,mbu-gpu-pf-state" },
	{ }
};
MODULE_DEVICE_TABLE(of, mbu_gpu_pf_of_match);

static struct platform_driver mbu_gpu_pf_driver = {
	.probe = mbu_gpu_pf_probe,
	.driver = {
		.name = "google-mbu-gpu-pf-state",
		.of_match_table = mbu_gpu_pf_of_match,
		.pm = pm_ptr(&mbu_gpu_pf_pm_ops),
	},
};
module_platform_driver(mbu_gpu_pf_driver);

MODULE_DESCRIPTION("GPU performance states of Google Tensor G6");
MODULE_LICENSE("GPL");
