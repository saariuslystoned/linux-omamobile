// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the CPM services in mbu-cpm.c
 *
 * mbu-cpm.c includes this file. A small model of the firmware takes the place
 * of mbu_cpm_xfer(), and messages go straight to mbu_cpm_rx(), so the mailboxes
 * are not involved.
 */

#include <kunit/device.h>
#include <kunit/static_stub.h>
#include <kunit/test.h>

#include "mbu-cpm.h"

#define OPP(mhz, flags)		((mhz) | (flags) | CPM_OPP_VOLT_HIDDEN << 16)
#define OPP_ON			CPM_OPP_SUPPORTED
#define OPP_OFF			BIT(30)		/* exists, but not for this chip */

struct fake_domain {
	const char *name;
	u32 levels;
	u32 opps[6];
};

static const struct fake_domain fake_domains[] = {
	{ "cpu0", 2, { OPP(2000, OPP_ON), OPP(1000, OPP_ON) } },
	{ "gpu", 5, { OPP(1286, OPP_ON), OPP(1190, OPP_ON), OPP(1094, OPP_OFF),
		      OPP(300, OPP_ON), 0, OPP(5000, OPP_ON) } },
	/* All 8 characters used, and not in descending order */
	{ "codec_3p", 2, { OPP(100, OPP_ON), OPP(200, OPP_ON) } },
};

struct fake_node {
	u32 parent;
	const char *name;
	u32 status;
	u64 val;
};

/* The index is the handle */
static const struct fake_node fake_nodes[] = {
	[1] = { 0, "" },
	[2] = { 1, "syspm" },
	[3] = { 2, "gpu.v", 0, 0x1122334455667788 },
	[4] = { 2, "HsioSUfs.v" },		/* an extension */
	[5] = { 2, "HsioSUfsPrep.v", 0, 5 },	/* the same base name */
	[6] = { 2, "slow", 5 },
	[7] = { 2, "secret", 3 },
	[8] = { 2, "sixteen_chars_ok", 0, 16 },
};

struct cpm_test {
	struct mbu_cpm *cpm;
	unsigned int requests;
	u32 mbfs_version;
	int error;		/* of the mailbox */
	u32 written_to;
	u64 written;
};

static int fake_dvfs(const u32 *req, u32 *resp)
{
	u32 d = FIELD_GET(CPM_DVFS_DOMAIN, req[0]);
	u32 l = FIELD_GET(CPM_DVFS_LEVEL, req[0]);
	char name[CPM_DVFS_NAME_LEN] = { };

	switch (FIELD_GET(CPM_DVFS_CMD, req[0])) {
	case CPM_DVFS_CMD_NUM_DOMAINS:
		/* The upper bits are reserved. They must be ignored. */
		resp[0] = 0xabcd00 | ARRAY_SIZE(fake_domains);
		return 0;
	case CPM_DVFS_CMD_DOMAIN_INFO:
		resp[0] = 0xabcd00 | fake_domains[d].levels;
		memcpy(name, fake_domains[d].name, strlen(fake_domains[d].name));
		mbu_cpm_put_text(resp + 1, name);
		return 0;
	case CPM_DVFS_CMD_OPPS:
		resp[1] = fake_domains[d].opps[l];
		resp[2] = fake_domains[d].opps[l + 1];
		return 0;
	}
	return -EINVAL;
}

static void fake_name(u32 handle, u32 words[4])
{
	char name[CPM_MBFS_NAME_LEN] = { };

	memcpy(name, fake_nodes[handle].name, strlen(fake_nodes[handle].name));
	mbu_cpm_put_text(words, name);
	mbu_cpm_put_text(words + 2, name + CPM_MBFS_NAME_PART);
}

static int fake_mbfs(struct cpm_test *t, const u32 *req, u32 *resp)
{
	u32 cmd = FIELD_GET(CPM_MBFS_CMD, req[0]);
	u32 handle = FIELD_GET(CPM_MBFS_HANDLE, req[0]);
	u32 status = 2, name[4], own[4], i;

	switch (cmd) {
	case CPM_MBFS_CMD_VERSION:
		resp[1] = t->mbfs_version;
		status = 0;
		break;
	case CPM_MBFS_CMD_ROOT:
		resp[0] = 1;
		return 0;
	case CPM_MBFS_CMD_FIND_CHILD:
		for (i = 1; i < ARRAY_SIZE(fake_nodes); i++) {
			fake_name(i, name);
			if (fake_nodes[i].parent != handle || memcmp(name, req + 1, 8))
				continue;
			resp[0] = BIT(28) | i;
			memcpy(resp + 1, name + 2, 8);
			return 0;
		}
		break;
	case CPM_MBFS_CMD_FIND_HOMONYM:
		fake_name(handle, own);
		for (i = 1; i < ARRAY_SIZE(fake_nodes); i++) {
			fake_name(i, name);
			if (fake_nodes[i].parent != fake_nodes[handle].parent ||
			    memcmp(name, own, 8) || memcmp(name + 2, req + 1, 8))
				continue;
			resp[0] = BIT(28) | i;
			return 0;
		}
		break;
	case CPM_MBFS_CMD_READ:
		resp[1] = lower_32_bits(fake_nodes[handle].val);
		resp[2] = upper_32_bits(fake_nodes[handle].val);
		status = fake_nodes[handle].status;
		break;
	case CPM_MBFS_CMD_WRITE:
		t->written_to = handle;
		t->written = (u64)req[2] << 32 | req[1];
		status = fake_nodes[handle].status;
		break;
	}
	resp[0] = FIELD_PREP(CPM_MBFS_STATUS, status);
	return 0;
}

static int fake_xfer(struct mbu_cpm *cpm, u8 service, const u32 *req, u32 *resp)
{
	struct cpm_test *t = kunit_get_current_test()->priv;

	t->requests++;
	if (t->error)
		return t->error;

	switch (service) {
	case CPM_SERVICE_PWRBLK:
		return fake_dvfs(req, resp);
	case CPM_SERVICE_MBFS:
		return fake_mbfs(t, req, resp);
	}
	return -EINVAL;
}

static int cpm_test_init(struct kunit *test)
{
	struct device *dev;
	struct cpm_test *t;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	dev = kunit_device_register(test, "mbu-cpm-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	t->cpm = mbu_cpm_alloc(dev);
	KUNIT_ASSERT_NOT_NULL(test, t->cpm);
	t->mbfs_version = 0x00000001;
	test->priv = t;

	kunit_activate_static_stub(test, mbu_cpm_xfer, fake_xfer);
	return 0;
}

static void cpm_test_header(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, mbu_cpm_request_header(14, 0, 0), 0xa000000e);
	KUNIT_EXPECT_EQ(test, mbu_cpm_request_header(0x14, 15, 13), 0xa0fd0014);

	KUNIT_EXPECT_TRUE(test, mbu_cpm_is_response(0xc0300000, 3));
	KUNIT_EXPECT_FALSE(test, mbu_cpm_is_response(0xc0300000, 4));
	KUNIT_EXPECT_FALSE(test, mbu_cpm_is_response(0x40300000, 3));	/* not valid */
	KUNIT_EXPECT_FALSE(test, mbu_cpm_is_response(0xa0300000, 3));	/* a request */
	KUNIT_EXPECT_FALSE(test, mbu_cpm_is_response(CPM_QUEUE_RESET, 0));
}

static void cpm_test_opps(struct kunit *test)
{
	struct cpm_test *t = test->priv;
	struct mbu_cpm_opp *opps;

	opps = kunit_kcalloc(test, MBU_CPM_MAX_LEVELS, sizeof(*opps), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, opps);

	KUNIT_ASSERT_EQ(test, mbu_cpm_get_opps(t->cpm, "gpu", opps), 5);
	/* Domain count, two domains, and three pairs of levels */
	KUNIT_EXPECT_EQ(test, t->requests, 6);

	KUNIT_EXPECT_EQ(test, opps[0].freq_mhz, 1286);
	KUNIT_EXPECT_TRUE(test, opps[0].supported);
	KUNIT_EXPECT_EQ(test, opps[0].volt_mv, 0);
	KUNIT_EXPECT_EQ(test, opps[1].freq_mhz, 1190);
	KUNIT_EXPECT_EQ(test, opps[2].freq_mhz, 1094);
	KUNIT_EXPECT_FALSE(test, opps[2].supported);
	KUNIT_EXPECT_EQ(test, opps[3].freq_mhz, 300);
	KUNIT_EXPECT_FALSE(test, opps[4].supported);
	/* The second half of the last pair is not a level */
	KUNIT_EXPECT_EQ(test, opps[5].freq_mhz, 0);

	KUNIT_EXPECT_EQ(test, mbu_cpm_get_opps(t->cpm, "gp", opps), -ENOENT);
	KUNIT_EXPECT_EQ(test, mbu_cpm_get_opps(t->cpm, "codec_3p", opps), -EPROTO);
	KUNIT_EXPECT_EQ(test, mbu_cpm_get_opps(t->cpm, "codec_3p_", opps), -ENOENT);

	t->error = -ETIMEDOUT;
	KUNIT_EXPECT_EQ(test, mbu_cpm_get_opps(t->cpm, "gpu", opps), -ETIMEDOUT);
}

static void cpm_test_mbfs_lookup(struct kunit *test)
{
	struct cpm_test *t = test->priv;
	u32 handle = 0;

	KUNIT_EXPECT_EQ(test, mbu_cpm_mbfs_lookup(t->cpm, "syspm/gpu.v", &handle), 0);
	KUNIT_EXPECT_EQ(test, handle, 3);
	/* Version, root and one per part. The first two are not repeated. */
	KUNIT_EXPECT_EQ(test, t->requests, 4);
	KUNIT_EXPECT_EQ(test, mbu_cpm_mbfs_lookup(t->cpm, "syspm", &handle), 0);
	KUNIT_EXPECT_EQ(test, handle, 2);
	KUNIT_EXPECT_EQ(test, t->requests, 5);

	KUNIT_EXPECT_EQ(test, mbu_cpm_mbfs_lookup(t->cpm, "syspm/HsioSUfs.v", &handle), 0);
	KUNIT_EXPECT_EQ(test, handle, 4);
	KUNIT_EXPECT_EQ(test, mbu_cpm_mbfs_lookup(t->cpm, "syspm/HsioSUfsPrep.v", &handle), 0);
	KUNIT_EXPECT_EQ(test, handle, 5);
	KUNIT_EXPECT_EQ(test, mbu_cpm_mbfs_lookup(t->cpm, "syspm/sixteen_chars_ok", &handle), 0);
	KUNIT_EXPECT_EQ(test, handle, 8);

	handle = 99;
	KUNIT_EXPECT_EQ(test, mbu_cpm_mbfs_lookup(t->cpm, "syspm/HsioSUfsX", &handle), -ENOENT);
	KUNIT_EXPECT_EQ(test, mbu_cpm_mbfs_lookup(t->cpm, "syspm/none", &handle), -ENOENT);
	KUNIT_EXPECT_EQ(test, mbu_cpm_mbfs_lookup(t->cpm, "", &handle), -EINVAL);
	KUNIT_EXPECT_EQ(test, mbu_cpm_mbfs_lookup(t->cpm, "/syspm", &handle), -EINVAL);
	KUNIT_EXPECT_EQ(test, mbu_cpm_mbfs_lookup(t->cpm, "syspm/", &handle), -EINVAL);
	KUNIT_EXPECT_EQ(test, mbu_cpm_mbfs_lookup(t->cpm, "syspm/seventeen_chars_x", &handle),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, handle, 99);
}

static void cpm_test_mbfs_version(struct kunit *test)
{
	struct cpm_test *t = test->priv;
	u32 handle;

	t->mbfs_version = 0x00010001;
	KUNIT_EXPECT_EQ(test, mbu_cpm_mbfs_lookup(t->cpm, "syspm", &handle), -EPROTONOSUPPORT);
	t->mbfs_version = 0x00000000;
	KUNIT_EXPECT_EQ(test, mbu_cpm_mbfs_lookup(t->cpm, "syspm", &handle), -EPROTONOSUPPORT);
	/* A failure is not remembered */
	t->mbfs_version = 0x00000002;
	KUNIT_EXPECT_EQ(test, mbu_cpm_mbfs_lookup(t->cpm, "syspm", &handle), 0);
}

static void cpm_test_mbfs_files(struct kunit *test)
{
	struct cpm_test *t = test->priv;
	u64 val = 1;

	KUNIT_EXPECT_EQ(test, mbu_cpm_mbfs_read(t->cpm, 3, &val), 0);
	KUNIT_EXPECT_EQ(test, val, 0x1122334455667788);
	KUNIT_EXPECT_EQ(test, mbu_cpm_mbfs_read(t->cpm, 7, &val), -EACCES);
	KUNIT_EXPECT_EQ(test, val, 0x1122334455667788);

	KUNIT_EXPECT_EQ(test, mbu_cpm_mbfs_write(t->cpm, 5, 0x99aabbccddeeff00), 0);
	KUNIT_EXPECT_EQ(test, t->written_to, 5);
	KUNIT_EXPECT_EQ(test, t->written, 0x99aabbccddeeff00);

	/* Status 5 is reported at once. It is not retried, and not fatal. */
	t->requests = 0;
	KUNIT_EXPECT_EQ(test, mbu_cpm_mbfs_write(t->cpm, 6, 1), -EAGAIN);
	KUNIT_EXPECT_EQ(test, t->requests, 1);

	t->error = -ETIMEDOUT;
	KUNIT_EXPECT_EQ(test, mbu_cpm_mbfs_write(t->cpm, 5, 1), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, mbu_cpm_mbfs_read(t->cpm, 3, &val), -ETIMEDOUT);
}

static void cpm_test_mbfs_errno(struct kunit *test)
{
	static const int expected[] = {
		0, -EBADMSG, -ENOENT, -EACCES, -EPERM, -EAGAIN, -ECANCELED, -EIO,
	};
	u32 i;

	/* The lower bits must not matter */
	for (i = 0; i < ARRAY_SIZE(expected); i++)
		KUNIT_EXPECT_EQ(test, mbu_cpm_mbfs_errno(i << 29 | 0x1fffffff), expected[i]);
}

static void cpm_test_power_fn(void *data, u32 domain)
{
	*(u32 *)data = domain;
}

static void cpm_test_power_event(struct kunit *test)
{
	struct cpm_test *t = test->priv;
	struct mbu_cpm *cpm = t->cpm;
	struct mbu_cpm_slot *slot = &cpm->slots[CPM_REQ_SLOTS];
	/* One-way, from service 0x15 to 7 */
	u32 msg[CPM_MSG_WORDS] = { 0x80001507, 0x17, 0, 0x10040 };
	u32 domain = 0;

	slot->cpm = cpm;

	/* Nobody is listening yet */
	mbu_cpm_rx(&slot->cl, msg);
	mbu_cpm_set_power_handler(cpm, cpm_test_power_fn, &domain);
	KUNIT_EXPECT_EQ(test, domain, 0);

	mbu_cpm_rx(&slot->cl, msg);
	KUNIT_EXPECT_EQ(test, domain, 0x17);
	msg[0] = 0xa0301507;		/* a request, with a token */
	msg[1] = 0x21;
	mbu_cpm_rx(&slot->cl, msg);
	KUNIT_EXPECT_EQ(test, domain, 0x21);

	msg[1] = 0x99;
	msg[0] = 0x80001508;		/* another service */
	mbu_cpm_rx(&slot->cl, msg);
	msg[0] = 0x00001507;		/* not valid */
	mbu_cpm_rx(&slot->cl, msg);
	msg[0] = 0xc0001507;		/* a response that nobody waits for */
	mbu_cpm_rx(&slot->cl, msg);
	msg[0] = CPM_QUEUE_RESET | 7;
	mbu_cpm_rx(&slot->cl, msg);
	KUNIT_EXPECT_EQ(test, domain, 0x21);

	/* It does not end a transaction, whatever its token is */
	cpm->waiting = true;
	cpm->token = 3;
	msg[0] = 0xa0301507;
	mbu_cpm_rx(&slot->cl, msg);
	KUNIT_EXPECT_EQ(test, domain, 0x99);
	KUNIT_EXPECT_TRUE(test, cpm->waiting);
	/* And the response still gets through */
	msg[0] = 0xc0300000;
	msg[1] = 0x1234;
	mbu_cpm_rx(&slot->cl, msg);
	KUNIT_EXPECT_FALSE(test, cpm->waiting);
	KUNIT_EXPECT_EQ(test, cpm->resp[0], 0x1234);
	KUNIT_EXPECT_EQ(test, domain, 0x99);

	mbu_cpm_set_power_handler(cpm, NULL, NULL);
	msg[0] = 0x80001507;
	mbu_cpm_rx(&slot->cl, msg);
	KUNIT_EXPECT_EQ(test, domain, 0x99);
}

static struct kunit_case cpm_test_cases[] = {
	KUNIT_CASE(cpm_test_header),
	KUNIT_CASE(cpm_test_opps),
	KUNIT_CASE(cpm_test_mbfs_lookup),
	KUNIT_CASE(cpm_test_mbfs_version),
	KUNIT_CASE(cpm_test_mbfs_files),
	KUNIT_CASE(cpm_test_mbfs_errno),
	KUNIT_CASE(cpm_test_power_event),
	{ }
};

static struct kunit_suite cpm_test_suite = {
	.name = "google-mbu-cpm",
	.init = cpm_test_init,
	.test_cases = cpm_test_cases,
};

kunit_test_suite(cpm_test_suite);
