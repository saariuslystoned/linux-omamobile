// SPDX-License-Identifier: GPL-2.0-only
/*
 * GPU core logic power domain of Google Tensor G6 (Malibu)
 *
 * The GPU has two power domains. The outer one (sswrp_gpu) has the GPU's SMMU,
 * interrupt aggregators and performance state controller, and belongs to the
 * CPM firmware. The core logic is inside it and has a register of its own.
 *
 * The values and the acknowledgment follow Google's GPL-2.0 driver,
 * google-modules/soc/rdo/power-controller/gpu_core_logic.c,
 * Copyright 2023 Google LLC.
 */

#include <linux/bits.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>

#define GPU_CONTROL_ON			0x0
#define GPU_CONTROL_OFF			0x8
#define GPU_CONTROL_ACK			GENMASK(1, 0)
#define GPU_CONTROL_TIMEOUT_US		10000

struct mbu_gpu_core_logic {
	struct generic_pm_domain genpd;
	struct device *dev;
	void __iomem *control;
};

static int mbu_gpu_core_logic_set(struct generic_pm_domain *genpd, u32 val)
{
	struct mbu_gpu_core_logic *pd =
		container_of(genpd, struct mbu_gpu_core_logic, genpd);
	u32 status;
	int ret;

	writel(val, pd->control);
	/* This is much shorter than a trip through the scheduler: do not sleep */
	ret = readl_poll_timeout(pd->control, status, status & GPU_CONTROL_ACK,
				 0, GPU_CONTROL_TIMEOUT_US);
	if (ret)
		dev_err(pd->dev, "no acknowledgment of %#x, status %#x\n", val, status);

	return ret;
}

static int mbu_gpu_core_logic_power_on(struct generic_pm_domain *genpd)
{
	return mbu_gpu_core_logic_set(genpd, GPU_CONTROL_ON);
}

static int mbu_gpu_core_logic_power_off(struct generic_pm_domain *genpd)
{
	return mbu_gpu_core_logic_set(genpd, GPU_CONTROL_OFF);
}

static int mbu_gpu_core_logic_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mbu_gpu_core_logic *pd;
	int ret;

	/* Without the outer domain, the first access would be a fatal bus error */
	if (!dev->pm_domain)
		return dev_err_probe(dev, -ENODEV, "no parent power domain\n");

	pd = devm_kzalloc(dev, sizeof(*pd), GFP_KERNEL);
	if (!pd)
		return -ENOMEM;

	pd->dev = dev;
	pd->control = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(pd->control))
		return PTR_ERR(pd->control);

	/*
	 * This device is in the parent domain as well. Let it suspend, or the
	 * parent could never power off.
	 */
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	pd->genpd.name = "gpu_core_logic";
	pd->genpd.power_on = mbu_gpu_core_logic_power_on;
	pd->genpd.power_off = mbu_gpu_core_logic_power_off;
	ret = pm_genpd_init(&pd->genpd, NULL, true);
	if (ret)
		return ret;

	/* Before anybody can use the domain */
	ret = pm_genpd_add_subdomain(pd_to_genpd(dev->pm_domain), &pd->genpd);
	if (ret)
		goto err_remove;

	ret = of_genpd_add_provider_simple(dev->of_node, &pd->genpd);
	if (ret)
		goto err_unlink;

	return 0;

err_unlink:
	pm_genpd_remove_subdomain(pd_to_genpd(dev->pm_domain), &pd->genpd);
err_remove:
	pm_genpd_remove(&pd->genpd);
	return ret;
}

static const struct of_device_id mbu_gpu_core_logic_of_match[] = {
	{ .compatible = "google,mbu-gpu-core-logic-pd" },
	{ }
};

static struct platform_driver mbu_gpu_core_logic_driver = {
	.probe = mbu_gpu_core_logic_probe,
	.driver = {
		.name = "google-mbu-gpu-core-logic",
		.of_match_table = mbu_gpu_core_logic_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mbu_gpu_core_logic_driver);
