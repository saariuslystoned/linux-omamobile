// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google SGIA interrupt aggregator
 *
 * An SGIA block merges up to 32 interrupt lines into a summary interrupt. The
 * summary goes to a GIC SPI or to a line of another SGIA; Google Tensor G6
 * (Malibu) chains them up to three deep.
 *
 * There are two types:
 *
 * - level: STATUS follows the input lines. The device behind a line has to
 *   deassert it.
 * - pulse: STATUS latches each input pulse until it is cleared by writing 1.
 *   A pulse that arrives while its STATUS bit is still set is latched in
 *   OVERFLOW instead, which is cleared the same way.
 *
 * The output is level high for both types.
 */

#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqchip/chained_irq.h>
#include <linux/irqdomain.h>
#include <linux/mod_devicetable.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/spinlock.h>

#define SGIA_STATUS		0x00
#define SGIA_OVERFLOW		0x04	/* pulse type only */
#define SGIA_ENABLE		0x08	/* set once; lines are gated by UNMASK */
#define SGIA_UNMASK		0x0c	/* 1 = forward the line */
/* 0x10 is a software trigger for testing. genirq resends in software. */

#define SGIA_NR_LINES		32

struct sgia_type {
	const struct irq_chip	*chip;
	irq_flow_handler_t	flow_handler;
	unsigned int		trigger;
	bool			latched;
};

struct sgia {
	void __iomem		*base;
	const struct sgia_type	*type;
	raw_spinlock_t		lock;	/* protects unmask and SGIA_UNMASK */
	u32			unmask;	/* copy of SGIA_UNMASK, for resume */
};

static void sgia_irq_mask(struct irq_data *d)
{
	struct sgia *sgia = irq_data_get_irq_chip_data(d);

	guard(raw_spinlock_irqsave)(&sgia->lock);
	WRITE_ONCE(sgia->unmask, sgia->unmask & ~BIT(irqd_to_hwirq(d)));
	writel_relaxed(sgia->unmask, sgia->base + SGIA_UNMASK);
}

static void sgia_irq_unmask(struct irq_data *d)
{
	struct sgia *sgia = irq_data_get_irq_chip_data(d);

	guard(raw_spinlock_irqsave)(&sgia->lock);
	WRITE_ONCE(sgia->unmask, sgia->unmask | BIT(irqd_to_hwirq(d)));
	writel_relaxed(sgia->unmask, sgia->base + SGIA_UNMASK);
}

static void sgia_irq_ack(struct irq_data *d)
{
	struct sgia *sgia = irq_data_get_irq_chip_data(d);
	u32 bit = BIT(irqd_to_hwirq(d));

	writel_relaxed(bit, sgia->base + SGIA_STATUS);
	writel_relaxed(bit, sgia->base + SGIA_OVERFLOW);
	/*
	 * The clears must reach the SGIA before the handler looks at its device.
	 * If they were still posted, they could wipe out a pulse that arrives
	 * after the handler has looked.
	 */
	readl(sgia->base + SGIA_STATUS);
}

static int sgia_irq_set_type(struct irq_data *d, unsigned int type)
{
	struct sgia *sgia = irq_data_get_irq_chip_data(d);

	return type == sgia->type->trigger ? IRQ_SET_MASK_OK : -EINVAL;
}

/*
 * All lines share the CPU of the summary interrupt. When a line has a different
 * affinity (the SMMUv3 PMU sets one), genirq redirects it to the right CPU, and
 * calls .irq_pre_redirect first so that the summary interrupt can deassert.
 *
 * For the pulse type this means the line is acked twice, here and in
 * handle_edge_irq(). Both come before the handler runs, so no event is lost.
 */
static const struct irq_chip sgia_level_chip = {
	.name			= "SGIA-level",
	.irq_mask		= sgia_irq_mask,
	.irq_unmask		= sgia_irq_unmask,
	.irq_set_type		= sgia_irq_set_type,
	.irq_set_affinity	= irq_chip_redirect_set_affinity,
	.irq_pre_redirect	= sgia_irq_mask,
	.flags			= IRQCHIP_SKIP_SET_WAKE | IRQCHIP_MASK_ON_SUSPEND,
};

static const struct irq_chip sgia_pulse_chip = {
	.name			= "SGIA-pulse",
	.irq_mask		= sgia_irq_mask,
	.irq_unmask		= sgia_irq_unmask,
	.irq_ack		= sgia_irq_ack,
	.irq_set_type		= sgia_irq_set_type,
	.irq_set_affinity	= irq_chip_redirect_set_affinity,
	.irq_pre_redirect	= sgia_irq_ack,
	.flags			= IRQCHIP_SKIP_SET_WAKE | IRQCHIP_MASK_ON_SUSPEND,
};

static const struct sgia_type sgia_level = {
	.chip		= &sgia_level_chip,
	.flow_handler	= handle_level_irq,
	.trigger	= IRQ_TYPE_LEVEL_HIGH,
};

static const struct sgia_type sgia_pulse = {
	.chip		= &sgia_pulse_chip,
	.flow_handler	= handle_edge_irq,
	.trigger	= IRQ_TYPE_EDGE_RISING,
	.latched	= true,
};

static int sgia_domain_translate(struct irq_domain *domain, struct irq_fwspec *fwspec,
				 unsigned long *hwirq, unsigned int *type)
{
	struct sgia *sgia = domain->host_data;

	if (fwspec->param_count != 1 || fwspec->param[0] >= SGIA_NR_LINES)
		return -EINVAL;

	*hwirq = fwspec->param[0];
	*type = sgia->type->trigger;
	return 0;
}

static int sgia_domain_map(struct irq_domain *domain, unsigned int virq, irq_hw_number_t hwirq)
{
	struct sgia *sgia = domain->host_data;

	irq_set_chip_data(virq, sgia);
	irq_set_chip_and_handler(virq, sgia->type->chip, sgia->type->flow_handler);
	return 0;
}

static const struct irq_domain_ops sgia_domain_ops = {
	.translate	= sgia_domain_translate,
	.map		= sgia_domain_map,
};

static void sgia_handle_summary_irq(struct irq_desc *desc)
{
	struct irq_domain *domain = irq_desc_get_handler_data(desc);
	struct irq_chip *chip = irq_desc_get_chip(desc);
	struct sgia *sgia = domain->host_data;
	unsigned long pending;
	unsigned int line;

	chained_irq_enter(chip, desc);

	pending = readl_relaxed(sgia->base + SGIA_STATUS);
	if (sgia->type->latched)
		pending |= readl_relaxed(sgia->base + SGIA_OVERFLOW);
	pending &= READ_ONCE(sgia->unmask);

	for_each_set_bit(line, &pending, SGIA_NR_LINES)
		generic_handle_demux_domain_irq(domain, line);

	chained_irq_exit(chip, desc);
}

static void sgia_restore(struct sgia *sgia)
{
	guard(raw_spinlock_irqsave)(&sgia->lock);
	writel_relaxed(~0, sgia->base + SGIA_ENABLE);
	writel_relaxed(sgia->unmask, sgia->base + SGIA_UNMASK);
}

static int sgia_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct irq_domain *domain;
	int *summary_irqs;
	struct sgia *sgia;
	int i, nr_irqs;

	sgia = devm_kzalloc(dev, sizeof(*sgia), GFP_KERNEL);
	if (!sgia)
		return -ENOMEM;

	raw_spin_lock_init(&sgia->lock);
	sgia->type = device_get_match_data(dev);

	sgia->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(sgia->base))
		return PTR_ERR(sgia->base);

	/* Some blocks have several summary interrupts. Any can signal any line. */
	nr_irqs = platform_irq_count(pdev);
	if (nr_irqs < 0)
		return dev_err_probe(dev, nr_irqs, "failed to count summary interrupts\n");
	if (!nr_irqs)
		return dev_err_probe(dev, -EINVAL, "no summary interrupt\n");

	summary_irqs = devm_kcalloc(dev, nr_irqs, sizeof(*summary_irqs), GFP_KERNEL);
	if (!summary_irqs)
		return -ENOMEM;

	for (i = 0; i < nr_irqs; i++) {
		summary_irqs[i] = platform_get_irq(pdev, i);
		if (summary_irqs[i] < 0)
			return summary_irqs[i];
	}

	/* Start with every line masked, and drop pulses latched before Linux. */
	sgia_restore(sgia);
	if (sgia->type->latched) {
		writel_relaxed(~0, sgia->base + SGIA_STATUS);
		writel_relaxed(~0, sgia->base + SGIA_OVERFLOW);
	}

	domain = irq_domain_create_linear(dev_fwnode(dev), SGIA_NR_LINES, &sgia_domain_ops, sgia);
	if (!domain)
		return dev_err_probe(dev, -ENOMEM, "failed to create IRQ domain\n");

	platform_set_drvdata(pdev, sgia);

	for (i = 0; i < nr_irqs; i++)
		irq_set_chained_handler_and_data(summary_irqs[i], sgia_handle_summary_irq, domain);

	return 0;
}

/*
 * The registers are lost when the block's power domain goes off. The domain
 * stays on while the driver is bound, because the driver does not enable runtime
 * PM, but system suspend still turns it off. genpd turns it back on in the noirq
 * phase, which is later than syscore resume, so restore the registers here.
 *
 * STATUS is left alone: it may hold the interrupt that woke the system.
 */
static int sgia_resume_noirq(struct device *dev)
{
	sgia_restore(dev_get_drvdata(dev));
	return 0;
}

static DEFINE_NOIRQ_DEV_PM_OPS(sgia_pm_ops, NULL, sgia_resume_noirq);

static const struct of_device_id sgia_of_match[] = {
	{ .compatible = "google,level-sgia", .data = &sgia_level },
	{ .compatible = "google,pulse-sgia", .data = &sgia_pulse },
	{ }
};

static struct platform_driver sgia_driver = {
	.probe	= sgia_probe,
	.driver	= {
		.name			= "google-sgia",
		.of_match_table		= sgia_of_match,
		.pm			= pm_sleep_ptr(&sgia_pm_ops),
		.suppress_bind_attrs	= true,
	},
};
builtin_platform_driver(sgia_driver);
