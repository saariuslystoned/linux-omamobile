// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the CPM power domains in mbu-cpm-pd.c
 *
 * mbu-cpm-pd.c includes this file. A model of one file of the CPM takes the
 * place of the mbu_cpm_mbfs_*() functions.
 */

#include <kunit/device.h>
#include <kunit/static_stub.h>
#include <kunit/test.h>
#include <linux/string.h>
#include <linux/workqueue.h>

#define FAKE_HANDLE		42
#define FAKE_SWITCH_MS		50

struct pd_test {
	struct device *dev;
	struct mbu_cpm_pds pds;
	unsigned int id;

	/* The file */
	u64 val;
	u64 target;
	u64 written;			/* last */
	unsigned int writes;

	/* What the firmware does */
	bool async;			/* writes return -EAGAIN */
	bool stuck;			/* and are never carried out */
	bool silent;			/* no message */
	bool stale;			/* a message, before anything has happened */
	int lookup_error;
	int read_error;
	int write_error;
	struct delayed_work work;
};

static void fake_switch(struct work_struct *work)
{
	struct pd_test *t = container_of(work, struct pd_test, work.work);

	WRITE_ONCE(t->val, t->target);
	if (!t->silent)
		mbu_cpm_pd_switched(&t->pds, t->id);
}

static int fake_lookup(struct mbu_cpm *cpm, const char *path, u32 *handle)
{
	struct pd_test *t = kunit_get_current_test()->priv;

	*handle = FAKE_HANDLE;
	return t->lookup_error;
}

static int fake_read(struct mbu_cpm *cpm, u32 handle, u64 *val)
{
	struct kunit *test = kunit_get_current_test();
	struct pd_test *t = test->priv;

	KUNIT_EXPECT_EQ(test, handle, FAKE_HANDLE);
	if (t->read_error)
		return t->read_error;
	*val = READ_ONCE(t->val);
	return 0;
}

static int fake_write(struct mbu_cpm *cpm, u32 handle, u64 val)
{
	struct kunit *test = kunit_get_current_test();
	struct pd_test *t = test->priv;

	KUNIT_EXPECT_EQ(test, handle, FAKE_HANDLE);
	t->writes++;
	t->written = val;
	if (t->write_error)
		return t->write_error;

	/* Taking back a vote that is still pending is done at once */
	if (!t->async || (val == VOTE_OFF && t->val == VOTE_PENDING)) {
		t->val = val;
		return 0;
	}

	if (val == VOTE_ON)
		t->val = VOTE_PENDING;
	t->target = val;
	if (t->stale)
		mbu_cpm_pd_switched(&t->pds, t->id);
	if (!t->stuck)
		schedule_delayed_work(&t->work, msecs_to_jiffies(FAKE_SWITCH_MS));
	return -EAGAIN;
}

static struct generic_pm_domain *pd_test_create(struct kunit *test, unsigned int id, u64 val)
{
	struct pd_test *t = test->priv;

	t->id = id;
	t->val = val;
	KUNIT_ASSERT_EQ(test, mbu_cpm_pd_create(t->dev, NULL, &t->pds, id), 0);
	KUNIT_ASSERT_NOT_NULL(test, t->pds.domains[id]);
	return t->pds.domains[id];
}

static void pd_test_remove(struct pd_test *t)
{
	pm_genpd_remove(t->pds.domains[t->id]);
	t->pds.domains[t->id] = NULL;
}

static int pd_test_init(struct kunit *test)
{
	struct pd_test *t;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	t->dev = kunit_device_register(test, "mbu-cpm-pd-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t->dev);
	INIT_DELAYED_WORK(&t->work, fake_switch);
	test->priv = t;

	kunit_activate_static_stub(test, mbu_cpm_mbfs_lookup, fake_lookup);
	kunit_activate_static_stub(test, mbu_cpm_mbfs_read, fake_read);
	kunit_activate_static_stub(test, mbu_cpm_mbfs_write, fake_write);
	return 0;
}

static void pd_test_exit(struct kunit *test)
{
	struct pd_test *t = test->priv;

	if (!t)
		return;
	cancel_delayed_work_sync(&t->work);
	if (t->pds.domains[t->id])
		pd_test_remove(t);
}

static void pd_test_descs(struct kunit *test)
{
	static const char dir[] = "syspm/clients/vm1/";
	const struct mbu_cpm_pd_desc *d = mbu_cpm_pd_descs;
	unsigned int i, j, count = 0;

	for (i = 0; i < MBU_CPM_PD_COUNT; i++) {
		if (!d[i].name)
			continue;
		count++;
		KUNIT_EXPECT_TRUE(test, strstarts(d[i].name, "sswrp_"));
		KUNIT_EXPECT_TRUE(test, strstarts(d[i].path, dir));
		/* MBFS limits names to 16 characters */
		KUNIT_EXPECT_LE(test, strlen(d[i].path + strlen(dir)), 16);
		for (j = 0; j < i; j++) {
			if (!d[j].name)
				continue;
			KUNIT_EXPECT_STRNEQ(test, d[i].name, d[j].name);
			KUNIT_EXPECT_STRNEQ(test, d[i].path, d[j].path);
		}
	}
	KUNIT_EXPECT_EQ(test, count, 12);
	KUNIT_EXPECT_STREQ(test, d[0x17].path, "syspm/clients/vm1/gpu.v");
}

static void pd_test_initial_state(struct kunit *test)
{
	struct pd_test *t = test->priv;
	struct generic_pm_domain *genpd;

	genpd = pd_test_create(test, MBU_CPM_PD_GPU, VOTE_ON);
	KUNIT_EXPECT_EQ(test, genpd->status, GENPD_STATE_ON);
	pd_test_remove(t);

	genpd = pd_test_create(test, MBU_CPM_PD_GPU, VOTE_OFF);
	KUNIT_EXPECT_EQ(test, genpd->status, GENPD_STATE_OFF);
	pd_test_remove(t);

	/* Only 1 means on */
	genpd = pd_test_create(test, MBU_CPM_PD_GPU, VOTE_PENDING);
	KUNIT_EXPECT_EQ(test, genpd->status, GENPD_STATE_OFF);
	pd_test_remove(t);
	genpd = pd_test_create(test, MBU_CPM_PD_GPU, BIT_ULL(32) | VOTE_ON);
	KUNIT_EXPECT_EQ(test, genpd->status, GENPD_STATE_OFF);
	pd_test_remove(t);

	t->read_error = -ECANCELED;
	KUNIT_EXPECT_EQ(test, mbu_cpm_pd_create(t->dev, NULL, &t->pds, t->id), -ECANCELED);
	KUNIT_EXPECT_NULL(test, t->pds.domains[t->id]);
	t->lookup_error = -ENOENT;
	KUNIT_EXPECT_EQ(test, mbu_cpm_pd_create(t->dev, NULL, &t->pds, t->id), -ENOENT);
	KUNIT_EXPECT_NULL(test, t->pds.domains[t->id]);

	KUNIT_EXPECT_EQ(test, t->writes, 0);
}

static void pd_test_always_on(struct kunit *test)
{
	struct pd_test *t = test->priv;
	struct generic_pm_domain *genpd;

	t->async = true;
	genpd = pd_test_create(test, MBU_CPM_PD_HSIO_S, VOTE_OFF);
	KUNIT_EXPECT_EQ(test, genpd->status, GENPD_STATE_ON);
	KUNIT_EXPECT_EQ(test, t->val, VOTE_ON);
	pd_test_remove(t);

	/* Already on: nothing to do */
	t->writes = 0;
	pd_test_create(test, MBU_CPM_PD_HSIO_S, VOTE_ON);
	KUNIT_EXPECT_EQ(test, t->writes, 0);
	pd_test_remove(t);

	/* This must not look like a CPM that has stopped */
	t->val = VOTE_OFF;
	t->write_error = -ETIMEDOUT;
	KUNIT_EXPECT_EQ(test, mbu_cpm_pd_create(t->dev, NULL, &t->pds, t->id), -EIO);
	KUNIT_EXPECT_NULL(test, t->pds.domains[t->id]);
}

static void pd_test_at_once(struct kunit *test)
{
	struct pd_test *t = test->priv;
	struct generic_pm_domain *genpd = pd_test_create(test, MBU_CPM_PD_GPU, VOTE_OFF);

	KUNIT_EXPECT_EQ(test, genpd->power_on(genpd), 0);
	KUNIT_EXPECT_EQ(test, t->val, VOTE_ON);
	KUNIT_EXPECT_EQ(test, genpd->power_off(genpd), 0);
	KUNIT_EXPECT_EQ(test, t->val, VOTE_OFF);
	KUNIT_EXPECT_EQ(test, t->writes, 2);
}

static void pd_test_message(struct kunit *test)
{
	struct pd_test *t = test->priv;
	struct generic_pm_domain *genpd = pd_test_create(test, MBU_CPM_PD_GPU, VOTE_OFF);
	unsigned long start = jiffies;

	t->async = true;
	KUNIT_EXPECT_EQ(test, genpd->power_on(genpd), 0);
	KUNIT_EXPECT_EQ(test, t->val, VOTE_ON);
	KUNIT_EXPECT_EQ(test, genpd->power_off(genpd), 0);
	KUNIT_EXPECT_EQ(test, t->val, VOTE_OFF);
	KUNIT_EXPECT_EQ(test, t->writes, 2);
	/* It was the message that ended the wait, not the timeout */
	KUNIT_EXPECT_TRUE(test, time_before(jiffies, start +
					    msecs_to_jiffies(MBU_CPM_PD_TIMEOUT_MS)));
}

/* A message that belongs to an earlier vote does not mean that it is on now */
static void pd_test_stale_message(struct kunit *test)
{
	struct pd_test *t = test->priv;
	struct generic_pm_domain *genpd = pd_test_create(test, MBU_CPM_PD_GPU, VOTE_OFF);

	t->async = true;
	/* Before the vote */
	mbu_cpm_pd_switched(&t->pds, t->id);
	KUNIT_EXPECT_EQ(test, genpd->power_on(genpd), 0);
	KUNIT_EXPECT_EQ(test, READ_ONCE(t->val), VOTE_ON);
	KUNIT_EXPECT_EQ(test, genpd->power_off(genpd), 0);

	/* After it */
	t->stale = true;
	KUNIT_EXPECT_EQ(test, genpd->power_on(genpd), 0);
	KUNIT_EXPECT_EQ(test, READ_ONCE(t->val), VOTE_ON);
}

static void pd_test_other_messages(struct kunit *test)
{
	struct pd_test *t = test->priv;
	struct generic_pm_domain *genpd = pd_test_create(test, MBU_CPM_PD_GPU, VOTE_OFF);
	struct mbu_cpm_pd *pd = container_of(genpd, struct mbu_cpm_pd, genpd);

	mbu_cpm_pd_switched(&t->pds, 0);
	mbu_cpm_pd_switched(&t->pds, MBU_CPM_PD_TPU);
	mbu_cpm_pd_switched(&t->pds, MBU_CPM_PD_COUNT);
	mbu_cpm_pd_switched(&t->pds, U32_MAX);
	KUNIT_EXPECT_FALSE(test, completion_done(&pd->done));
	mbu_cpm_pd_switched(&t->pds, MBU_CPM_PD_GPU);
	KUNIT_EXPECT_TRUE(test, completion_done(&pd->done));
}

static void pd_test_on_refused(struct kunit *test)
{
	static const int errors[] = { -EACCES, -ENOENT, -EBUSY, -ETIMEDOUT };
	struct pd_test *t = test->priv;
	struct generic_pm_domain *genpd = pd_test_create(test, MBU_CPM_PD_GPU, VOTE_OFF);
	int i;

	for (i = 0; i < ARRAY_SIZE(errors); i++) {
		t->write_error = errors[i];
		KUNIT_EXPECT_EQ(test, genpd->power_on(genpd), errors[i]);
		KUNIT_EXPECT_EQ(test, t->written, VOTE_OFF);
	}

	/* The CPM starts, but its file cannot be read back */
	t->write_error = 0;
	t->async = true;
	t->read_error = -EIO;
	KUNIT_EXPECT_EQ(test, genpd->power_on(genpd), -EIO);
	KUNIT_EXPECT_EQ(test, t->written, VOTE_OFF);
}

static void pd_test_on_timeout(struct kunit *test)
{
	struct pd_test *t = test->priv;
	struct generic_pm_domain *genpd = pd_test_create(test, MBU_CPM_PD_GPU, VOTE_OFF);

	t->async = true;
	t->stuck = true;
	KUNIT_EXPECT_EQ(test, genpd->power_on(genpd), -ETIMEDOUT);
	/* The vote was taken back */
	KUNIT_EXPECT_EQ(test, t->writes, 2);
	KUNIT_EXPECT_EQ(test, t->val, VOTE_OFF);

	/* It is not given up for good */
	t->stuck = false;
	KUNIT_EXPECT_EQ(test, genpd->power_on(genpd), 0);
	KUNIT_EXPECT_EQ(test, t->val, VOTE_ON);
}

static void pd_test_message_lost(struct kunit *test)
{
	struct pd_test *t = test->priv;
	struct generic_pm_domain *genpd = pd_test_create(test, MBU_CPM_PD_GPU, VOTE_OFF);

	t->async = true;
	t->silent = true;
	KUNIT_EXPECT_EQ(test, genpd->power_on(genpd), 0);
	KUNIT_EXPECT_EQ(test, t->val, VOTE_ON);
}

/* genpd votes again before the next use only if power_off() returns 0 */
static void pd_test_off_failure(struct kunit *test)
{
	struct pd_test *t = test->priv;
	struct generic_pm_domain *genpd = pd_test_create(test, MBU_CPM_PD_GPU, VOTE_ON);

	/* Refused, and still on for certain */
	t->write_error = -EACCES;
	KUNIT_EXPECT_EQ(test, genpd->power_off(genpd), -EACCES);
	/* Refused, but it is not on */
	t->val = VOTE_PENDING;
	KUNIT_EXPECT_EQ(test, genpd->power_off(genpd), 0);
	/* Nobody knows */
	t->val = VOTE_ON;
	t->write_error = -ETIMEDOUT;
	KUNIT_EXPECT_EQ(test, genpd->power_off(genpd), 0);
	t->write_error = -EIO;
	t->read_error = -EIO;
	KUNIT_EXPECT_EQ(test, genpd->power_off(genpd), 0);

	/* It still reads as on, but the CPM may switch it off any time */
	t->write_error = 0;
	t->read_error = 0;
	t->async = true;
	t->stuck = true;
	KUNIT_EXPECT_EQ(test, genpd->power_off(genpd), 0);
}

static struct kunit_case pd_test_cases[] = {
	KUNIT_CASE(pd_test_descs),
	KUNIT_CASE(pd_test_initial_state),
	KUNIT_CASE(pd_test_always_on),
	KUNIT_CASE(pd_test_at_once),
	KUNIT_CASE(pd_test_message),
	KUNIT_CASE(pd_test_stale_message),
	KUNIT_CASE(pd_test_other_messages),
	KUNIT_CASE(pd_test_on_refused),
	/* These wait for the timeout */
	KUNIT_CASE_SLOW(pd_test_on_timeout),
	KUNIT_CASE_SLOW(pd_test_message_lost),
	KUNIT_CASE_SLOW(pd_test_off_failure),
	{ }
};

static struct kunit_suite pd_test_suite = {
	.name = "google-mbu-cpm-pd",
	.init = pd_test_init,
	.exit = pd_test_exit,
	.test_cases = pd_test_cases,
};

kunit_test_suite(pd_test_suite);
