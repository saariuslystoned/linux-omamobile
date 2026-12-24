// SPDX-License-Identifier: GPL-2.0-only
/*
 * Watchdogs of Google Tensor G6 (Malibu)
 *
 * The SoC has two of them next to the CPUs. When the first one expires, the
 * secure firmware saves the call stack of every CPU. When the second one does,
 * a microcontroller resets the SoC.
 *
 * The registers and the sequences follow Google's GPL-2.0 driver,
 * google-modules/soc/rdo/watchdog/google_wdt.c, Copyright 2023 Google LLC.
 * Unlike that one, this driver does not start a watchdog by itself. It only
 * takes over one that the bootloader has left running.
 */

#include <kunit/static_stub.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/spinlock.h>
#include <linux/watchdog.h>

#define WDT_ID				0x00
#define WDT_ID_VALUE			0x574454	/* "WDT" */
#define WDT_CONTROL			0x08
#define WDT_CONTROL_EXPIRY_ACTION	BIT(3)
#define WDT_CONTROL_UNLOCKED		BIT(2)
#define WDT_CONTROL_ENABLE		BIT(0)
/* Counts down to 0. A write restarts it from there. */
#define WDT_VALUE			0x0c
/* The two registers above only take writes after the first of these keys */
#define WDT_KEY				0x10
#define WDT_KEY_UNLOCK			0xc0ffee
#define WDT_KEY_LOCK			0x0

#define WDT_DEFAULT_TIMEOUT_S		30

struct mbu_wdt {
	struct watchdog_device wdd;
	void __iomem *base;
	unsigned long rate;
	u32 expiry_action;
	/* Keeps others out while the registers are unlocked */
	spinlock_t lock;
};

static u32 mbu_wdt_read(struct mbu_wdt *wdt, unsigned int reg)
{
	KUNIT_STATIC_STUB_REDIRECT(mbu_wdt_read, wdt, reg);
	return readl(wdt->base + reg);
}

static void mbu_wdt_write(struct mbu_wdt *wdt, unsigned int reg, u32 val)
{
	KUNIT_STATIC_STUB_REDIRECT(mbu_wdt_write, wdt, reg, val);
	writel(val, wdt->base + reg);
}

static void mbu_wdt_reload(struct mbu_wdt *wdt)
{
	u64 ticks = (u64)wdt->wdd.timeout * wdt->rate;

	/* The watchdog core pings in between if a timeout does not fit */
	mbu_wdt_write(wdt, WDT_VALUE, min_t(u64, ticks, U32_MAX));
}

static int mbu_wdt_start(struct watchdog_device *wdd)
{
	struct mbu_wdt *wdt = watchdog_get_drvdata(wdd);
	u32 control;

	guard(spinlock_irqsave)(&wdt->lock);

	mbu_wdt_write(wdt, WDT_KEY, WDT_KEY_UNLOCK);
	/* First, so that it does not start with an old value */
	mbu_wdt_reload(wdt);
	control = mbu_wdt_read(wdt, WDT_CONTROL) & ~WDT_CONTROL_EXPIRY_ACTION;
	if (wdt->expiry_action)
		control |= WDT_CONTROL_EXPIRY_ACTION;
	mbu_wdt_write(wdt, WDT_CONTROL, control | WDT_CONTROL_ENABLE);
	mbu_wdt_write(wdt, WDT_KEY, WDT_KEY_LOCK);

	return 0;
}

static int mbu_wdt_stop(struct watchdog_device *wdd)
{
	struct mbu_wdt *wdt = watchdog_get_drvdata(wdd);
	u32 control;

	guard(spinlock_irqsave)(&wdt->lock);

	mbu_wdt_write(wdt, WDT_KEY, WDT_KEY_UNLOCK);
	control = mbu_wdt_read(wdt, WDT_CONTROL);
	mbu_wdt_write(wdt, WDT_CONTROL, control & ~WDT_CONTROL_ENABLE);
	mbu_wdt_write(wdt, WDT_KEY, WDT_KEY_LOCK);

	return 0;
}

static int mbu_wdt_ping(struct watchdog_device *wdd)
{
	struct mbu_wdt *wdt = watchdog_get_drvdata(wdd);

	guard(spinlock_irqsave)(&wdt->lock);

	mbu_wdt_write(wdt, WDT_KEY, WDT_KEY_UNLOCK);
	mbu_wdt_reload(wdt);
	mbu_wdt_write(wdt, WDT_KEY, WDT_KEY_LOCK);

	return 0;
}

static int mbu_wdt_set_timeout(struct watchdog_device *wdd, unsigned int timeout)
{
	wdd->timeout = timeout;

	return mbu_wdt_ping(wdd);
}

static const struct watchdog_info mbu_wdt_info = {
	.identity = "Google Tensor G6 watchdog",
	.options = WDIOF_KEEPALIVEPING | WDIOF_MAGICCLOSE | WDIOF_SETTIMEOUT,
};

static const struct watchdog_ops mbu_wdt_ops = {
	.owner = THIS_MODULE,
	.start = mbu_wdt_start,
	.stop = mbu_wdt_stop,
	.ping = mbu_wdt_ping,
	.set_timeout = mbu_wdt_set_timeout,
};

/* A write without the right key is dropped silently. Find out now. */
static int mbu_wdt_check_key(struct mbu_wdt *wdt)
{
	bool unlocked, locked;

	mbu_wdt_write(wdt, WDT_KEY, WDT_KEY_UNLOCK);
	unlocked = mbu_wdt_read(wdt, WDT_CONTROL) & WDT_CONTROL_UNLOCKED;
	mbu_wdt_write(wdt, WDT_KEY, WDT_KEY_LOCK);
	locked = !(mbu_wdt_read(wdt, WDT_CONTROL) & WDT_CONTROL_UNLOCKED);

	return unlocked && locked ? 0 : -EIO;
}

static int mbu_wdt_init(struct mbu_wdt *wdt, struct device *dev)
{
	struct watchdog_device *wdd = &wdt->wdd;
	u32 id;
	int ret;

	spin_lock_init(&wdt->lock);

	/* The rate is a divisor below, and the core counts in milliseconds */
	if (wdt->rate < MSEC_PER_SEC)
		return dev_err_probe(dev, -EINVAL, "clock rate %lu Hz\n", wdt->rate);

	id = mbu_wdt_read(wdt, WDT_ID);
	if (id != WDT_ID_VALUE)
		return dev_err_probe(dev, -ENODEV, "not a watchdog, id %#x\n", id);

	ret = mbu_wdt_check_key(wdt);
	if (ret)
		return dev_err_probe(dev, ret, "registers do not unlock\n");

	wdd->info = &mbu_wdt_info;
	wdd->ops = &mbu_wdt_ops;
	wdd->parent = dev;
	wdd->min_timeout = 1;
	wdd->max_hw_heartbeat_ms = div_u64((u64)U32_MAX * MSEC_PER_SEC, wdt->rate);
	wdd->timeout = WDT_DEFAULT_TIMEOUT_S;
	watchdog_init_timeout(wdd, 0, dev);
	watchdog_set_nowayout(wdd, WATCHDOG_NOWAYOUT);
	watchdog_set_drvdata(wdd, wdt);

	if (mbu_wdt_read(wdt, WDT_CONTROL) & WDT_CONTROL_ENABLE) {
		/* There is no telling how much time is left: restart it now */
		mbu_wdt_start(wdd);
		set_bit(WDOG_HW_RUNNING, &wdd->status);
		dev_info(dev, "left running by the bootloader, taking over\n");
	} else {
		dev_info(dev, "not running\n");
	}

	return 0;
}

static int mbu_wdt_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mbu_wdt *wdt;
	struct clk *clk;
	int ret;

	wdt = devm_kzalloc(dev, sizeof(*wdt), GFP_KERNEL);
	if (!wdt)
		return -ENOMEM;

	wdt->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(wdt->base))
		return PTR_ERR(wdt->base);

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "no clock\n");
	wdt->rate = clk_get_rate(clk);

	ret = device_property_read_u32(dev, "google,expiry-action", &wdt->expiry_action);
	if (ret)
		return dev_err_probe(dev, ret, "no google,expiry-action\n");

	ret = mbu_wdt_init(wdt, dev);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, wdt);

	return devm_watchdog_register_device(dev, &wdt->wdd);
}

/*
 * Nobody pings during suspend. The ping worker may still run after this, but
 * a ping does not start the watchdog.
 */
static int mbu_wdt_suspend(struct device *dev)
{
	struct mbu_wdt *wdt = dev_get_drvdata(dev);

	if (watchdog_hw_running(&wdt->wdd))
		mbu_wdt_stop(&wdt->wdd);

	return 0;
}

static int mbu_wdt_resume(struct device *dev)
{
	struct mbu_wdt *wdt = dev_get_drvdata(dev);

	if (watchdog_hw_running(&wdt->wdd))
		mbu_wdt_start(&wdt->wdd);

	return 0;
}

static DEFINE_NOIRQ_DEV_PM_OPS(mbu_wdt_pm_ops, mbu_wdt_suspend, mbu_wdt_resume);

static const struct of_device_id mbu_wdt_of_match[] = {
	{ .compatible = "google,mbu-wdt" },
	{ }
};
MODULE_DEVICE_TABLE(of, mbu_wdt_of_match);

static struct platform_driver mbu_wdt_driver = {
	.probe = mbu_wdt_probe,
	.driver = {
		.name = "google-mbu-wdt",
		.of_match_table = mbu_wdt_of_match,
		.pm = pm_sleep_ptr(&mbu_wdt_pm_ops),
		/* A running one would reset the SoC without its driver */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(mbu_wdt_driver);

MODULE_DESCRIPTION("Google Tensor G6 watchdog driver");
MODULE_LICENSE("GPL");

#if IS_ENABLED(CONFIG_GOOGLE_MBU_WATCHDOG_KUNIT_TEST)
#include "mbu_wdt_test.c"
#endif
