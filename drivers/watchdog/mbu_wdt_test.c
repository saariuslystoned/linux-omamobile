// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the watchdog driver in mbu_wdt.c
 *
 * mbu_wdt.c includes this file. A model of the registers takes the place of
 * the hardware. Like the hardware, it drops what is written while it is locked.
 */

#include <kunit/device.h>
#include <kunit/static_stub.h>
#include <kunit/test.h>
#include <linux/delay.h>

#define FAKE_RATE		38400000
/* Bits that the driver does not know */
#define FAKE_CONTROL		(BIT(4) | BIT(1))
#define FAKE_REGS_SIZE		0x14

struct wdt_test {
	struct device *dev;
	struct mbu_wdt wdt;

	u32 id;
	u32 key;			/* that unlocks */
	u32 control;
	u32 value;
	unsigned int writes;		/* to control and value, that got through */
	unsigned int dropped;		/* and those that did not */
	bool stays_unlocked;
	bool value_written;		/* since the last key */
	bool started_with_old_value;
};

static u32 fake_read(struct mbu_wdt *wdt, unsigned int reg)
{
	struct kunit *test = kunit_get_current_test();
	struct wdt_test *t = test->priv;

	switch (reg) {
	case WDT_ID:
		return t->id;
	case WDT_CONTROL:
		return t->control;
	default:
		KUNIT_FAIL(test, "read of register %#x", reg);
		return 0;
	}
}

static void fake_write(struct mbu_wdt *wdt, unsigned int reg, u32 val)
{
	struct kunit *test = kunit_get_current_test();
	struct wdt_test *t = test->priv;

	if (reg == WDT_KEY) {
		t->value_written = false;
		if (val == t->key)
			t->control |= WDT_CONTROL_UNLOCKED;
		else if (!t->stays_unlocked)
			t->control &= ~WDT_CONTROL_UNLOCKED;
		return;
	}

	if (!(t->control & WDT_CONTROL_UNLOCKED)) {
		t->dropped++;
		return;
	}

	t->writes++;
	switch (reg) {
	case WDT_CONTROL:
		if (val & ~t->control & WDT_CONTROL_ENABLE)
			t->started_with_old_value = !t->value_written;
		/* Only the key changes this one */
		t->control = val | WDT_CONTROL_UNLOCKED;
		break;
	case WDT_VALUE:
		t->value = val;
		t->value_written = true;
		break;
	default:
		KUNIT_FAIL(test, "write to register %#x", reg);
	}
}

/* Every sequence has to end locked and must not lose a write */
static void expect_locked(struct kunit *test)
{
	struct wdt_test *t = test->priv;

	KUNIT_EXPECT_FALSE(test, t->control & WDT_CONTROL_UNLOCKED);
	KUNIT_EXPECT_EQ(test, t->dropped, 0);
	KUNIT_EXPECT_FALSE(test, t->started_with_old_value);
}

static int wdt_test_init(struct kunit *test)
{
	struct wdt_test *t;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	t->dev = kunit_device_register(test, "mbu-wdt-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t->dev);

	t->id = WDT_ID_VALUE;
	t->key = WDT_KEY_UNLOCK;
	t->control = FAKE_CONTROL;
	t->wdt.rate = FAKE_RATE;
	dev_set_drvdata(t->dev, &t->wdt);
	test->priv = t;

	kunit_activate_static_stub(test, mbu_wdt_read, fake_read);
	kunit_activate_static_stub(test, mbu_wdt_write, fake_write);
	return 0;
}

static void wdt_test_wrong_id(struct kunit *test)
{
	struct wdt_test *t = test->priv;

	t->id = 0;
	t->control |= WDT_CONTROL_ENABLE;
	KUNIT_EXPECT_EQ(test, mbu_wdt_init(&t->wdt, t->dev), -ENODEV);
	KUNIT_EXPECT_EQ(test, t->writes + t->dropped, 0);
}

static void wdt_test_wrong_key(struct kunit *test)
{
	struct wdt_test *t = test->priv;

	t->key = 0x1234;
	KUNIT_EXPECT_EQ(test, mbu_wdt_init(&t->wdt, t->dev), -EIO);

	t->key = WDT_KEY_UNLOCK;
	t->stays_unlocked = true;
	KUNIT_EXPECT_EQ(test, mbu_wdt_init(&t->wdt, t->dev), -EIO);
	KUNIT_EXPECT_EQ(test, t->writes + t->dropped, 0);
}

static void wdt_test_no_rate(struct kunit *test)
{
	struct wdt_test *t = test->priv;

	t->wdt.rate = 0;
	KUNIT_EXPECT_EQ(test, mbu_wdt_init(&t->wdt, t->dev), -EINVAL);
}

/* One that is off stays off */
static void wdt_test_probe_stopped(struct kunit *test)
{
	struct wdt_test *t = test->priv;

	KUNIT_ASSERT_EQ(test, mbu_wdt_init(&t->wdt, t->dev), 0);
	KUNIT_EXPECT_EQ(test, t->control, FAKE_CONTROL);
	KUNIT_EXPECT_EQ(test, t->writes, 0);
	KUNIT_EXPECT_FALSE(test, watchdog_hw_running(&t->wdt.wdd));
	KUNIT_EXPECT_EQ(test, t->wdt.wdd.timeout, WDT_DEFAULT_TIMEOUT_S);
	/* 2^32 - 1 ticks */
	KUNIT_EXPECT_EQ(test, t->wdt.wdd.max_hw_heartbeat_ms, 111848);
	expect_locked(test);
}

static void wdt_test_probe_running(struct kunit *test)
{
	struct wdt_test *t = test->priv;

	/* The bootloader had other ideas about what happens at the end */
	t->control |= WDT_CONTROL_ENABLE | WDT_CONTROL_EXPIRY_ACTION;
	t->value = 1;
	KUNIT_ASSERT_EQ(test, mbu_wdt_init(&t->wdt, t->dev), 0);
	KUNIT_EXPECT_EQ(test, t->control, FAKE_CONTROL | WDT_CONTROL_ENABLE);
	KUNIT_EXPECT_EQ(test, t->value, WDT_DEFAULT_TIMEOUT_S * FAKE_RATE);
	KUNIT_EXPECT_TRUE(test, watchdog_hw_running(&t->wdt.wdd));
	KUNIT_EXPECT_FALSE(test, watchdog_active(&t->wdt.wdd));
	expect_locked(test);
}

static void wdt_test_start_stop(struct kunit *test)
{
	struct wdt_test *t = test->priv;
	struct watchdog_device *wdd = &t->wdt.wdd;

	t->wdt.expiry_action = 1;
	KUNIT_ASSERT_EQ(test, mbu_wdt_init(&t->wdt, t->dev), 0);

	KUNIT_EXPECT_EQ(test, wdd->ops->start(wdd), 0);
	KUNIT_EXPECT_EQ(test, t->control,
			FAKE_CONTROL | WDT_CONTROL_ENABLE | WDT_CONTROL_EXPIRY_ACTION);
	KUNIT_EXPECT_EQ(test, t->value, WDT_DEFAULT_TIMEOUT_S * FAKE_RATE);
	expect_locked(test);

	t->value = 1;
	KUNIT_EXPECT_EQ(test, wdd->ops->ping(wdd), 0);
	KUNIT_EXPECT_EQ(test, t->value, WDT_DEFAULT_TIMEOUT_S * FAKE_RATE);
	expect_locked(test);

	KUNIT_EXPECT_EQ(test, wdd->ops->stop(wdd), 0);
	KUNIT_EXPECT_EQ(test, t->control, FAKE_CONTROL | WDT_CONTROL_EXPIRY_ACTION);
	expect_locked(test);
}

static void wdt_test_set_timeout(struct kunit *test)
{
	struct wdt_test *t = test->priv;
	struct watchdog_device *wdd = &t->wdt.wdd;

	KUNIT_ASSERT_EQ(test, mbu_wdt_init(&t->wdt, t->dev), 0);

	KUNIT_EXPECT_EQ(test, wdd->ops->set_timeout(wdd, 1), 0);
	KUNIT_EXPECT_EQ(test, wdd->timeout, 1);
	KUNIT_EXPECT_EQ(test, t->value, FAKE_RATE);

	KUNIT_EXPECT_EQ(test, wdd->ops->set_timeout(wdd, 111), 0);
	KUNIT_EXPECT_EQ(test, t->value, 111U * FAKE_RATE);

	/* More than fits. It must not wrap around. */
	KUNIT_EXPECT_EQ(test, wdd->ops->set_timeout(wdd, 112), 0);
	KUNIT_EXPECT_EQ(test, wdd->timeout, 112);
	KUNIT_EXPECT_EQ(test, t->value, U32_MAX);
	KUNIT_EXPECT_EQ(test, wdd->ops->set_timeout(wdd, UINT_MAX / 1000), 0);
	KUNIT_EXPECT_EQ(test, t->value, U32_MAX);

	KUNIT_EXPECT_EQ(test, t->control, FAKE_CONTROL);
	expect_locked(test);
}

static void wdt_test_suspend(struct kunit *test)
{
	struct wdt_test *t = test->priv;
	struct watchdog_device *wdd = &t->wdt.wdd;

	t->control |= WDT_CONTROL_ENABLE;
	KUNIT_ASSERT_EQ(test, mbu_wdt_init(&t->wdt, t->dev), 0);

	KUNIT_EXPECT_EQ(test, mbu_wdt_suspend(t->dev), 0);
	KUNIT_EXPECT_EQ(test, t->control, FAKE_CONTROL);

	/* A late ping */
	KUNIT_EXPECT_EQ(test, wdd->ops->ping(wdd), 0);
	KUNIT_EXPECT_EQ(test, t->control, FAKE_CONTROL);

	/* The registers may be lost */
	t->value = 0;
	KUNIT_EXPECT_EQ(test, mbu_wdt_resume(t->dev), 0);
	KUNIT_EXPECT_EQ(test, t->control, FAKE_CONTROL | WDT_CONTROL_ENABLE);
	KUNIT_EXPECT_EQ(test, t->value, WDT_DEFAULT_TIMEOUT_S * FAKE_RATE);
	expect_locked(test);
}

static void wdt_test_suspend_stopped(struct kunit *test)
{
	struct wdt_test *t = test->priv;

	KUNIT_ASSERT_EQ(test, mbu_wdt_init(&t->wdt, t->dev), 0);
	KUNIT_EXPECT_EQ(test, mbu_wdt_suspend(t->dev), 0);
	KUNIT_EXPECT_EQ(test, mbu_wdt_resume(t->dev), 0);
	KUNIT_EXPECT_EQ(test, t->control, FAKE_CONTROL);
	KUNIT_EXPECT_EQ(test, t->writes, 0);
}

/*
 * With the real watchdog core, which has to ping a watchdog that is running
 * until someone opens it. It does so from a thread of its own, where the model
 * is out of reach, so plain memory stands in for the registers.
 */
static void wdt_test_core_pings(struct kunit *test)
{
	struct wdt_test *t = test->priv;
	struct watchdog_device *wdd = &t->wdt.wdd;
	u32 *regs;

	if (!IS_ENABLED(CONFIG_WATCHDOG_HANDLE_BOOT_ENABLED))
		kunit_skip(test, "needs CONFIG_WATCHDOG_HANDLE_BOOT_ENABLED");

	regs = kunit_kzalloc(test, FAKE_REGS_SIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, regs);
	t->wdt.base = (void __iomem *)regs;

	t->control |= WDT_CONTROL_ENABLE;
	KUNIT_ASSERT_EQ(test, mbu_wdt_init(&t->wdt, t->dev), 0);
	wdd->timeout = 1;
	KUNIT_ASSERT_EQ(test, watchdog_register_device(wdd), 0);

	/* It pings twice per timeout */
	msleep(800);
	KUNIT_EXPECT_EQ(test, READ_ONCE(regs[WDT_VALUE / 4]), FAKE_RATE);
	WRITE_ONCE(regs[WDT_VALUE / 4], 0);
	msleep(800);
	KUNIT_EXPECT_EQ(test, READ_ONCE(regs[WDT_VALUE / 4]), FAKE_RATE);
	/* It never started it */
	KUNIT_EXPECT_EQ(test, READ_ONCE(regs[WDT_CONTROL / 4]), 0);

	watchdog_unregister_device(wdd);
}

static struct kunit_case wdt_test_cases[] = {
	KUNIT_CASE(wdt_test_wrong_id),
	KUNIT_CASE(wdt_test_wrong_key),
	KUNIT_CASE(wdt_test_no_rate),
	KUNIT_CASE(wdt_test_probe_stopped),
	KUNIT_CASE(wdt_test_probe_running),
	KUNIT_CASE(wdt_test_start_stop),
	KUNIT_CASE(wdt_test_set_timeout),
	KUNIT_CASE(wdt_test_suspend),
	KUNIT_CASE(wdt_test_suspend_stopped),
	KUNIT_CASE_SLOW(wdt_test_core_pings),
	{ }
};

static struct kunit_suite wdt_test_suite = {
	.name = "google-mbu-wdt",
	.init = wdt_test_init,
	.test_cases = wdt_test_cases,
};

kunit_test_suite(wdt_test_suite);
