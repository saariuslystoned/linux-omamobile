// SPDX-License-Identifier: GPL-2.0-only
/*
 * CPM power-management firmware of Google Tensor G6 (Malibu)
 *
 * The CPM owns clocks, power domains and regulators. The AP talks to it over
 * two queue-mode MBA mailboxes: one whose slots carry our requests, and one
 * whose slots carry its responses. A message is addressed to a service. Two
 * are implemented here:
 *
 * - The power block service (14) has the frequency table of every DVFS domain.
 * - MBFS (0x14) is a small file system. On this SoC it takes the requests to
 *   switch power domains, and it says where the CPU frequency registers are.
 *
 * The CPM can also send messages of its own, addressed to a service of the AP.
 * Only the one that says that a power domain has finished switching is used.
 * It needs no response. Everything else is dropped.
 *
 * The power domains themselves are in drivers/pmdomain/google/mbu-cpm-pd.c.
 * This driver creates the device for it.
 *
 * This is not the "google,cpm" of other Google drivers, which is the charging
 * policy manager.
 */

#include <kunit/static_stub.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/export.h>
#include <linux/jiffies.h>
#include <linux/mailbox_client.h>
#include <linux/minmax.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include "mbu-cpm.h"

/* The order of the channels in "mboxes" */
#define CPM_REQ_SLOTS			8
#define CPM_RESP_SLOTS			4
#define CPM_SLOTS			(CPM_REQ_SLOTS + CPM_RESP_SLOTS)

/* Google's drivers wait 3 to 10 seconds, and some of them panic after that */
#define CPM_TIMEOUT_MS			3000

struct mbu_cpm_slot {
	struct mbox_client cl;
	struct mbox_chan *chan;
	struct mbu_cpm *cpm;
	u32 msg[CPM_MSG_WORDS];
	bool busy;			/* the CPM has not read msg yet */
};

struct mbu_cpm {
	struct device *dev;
	struct mbu_cpm_slot slots[CPM_SLOTS];
	struct completion tx_done;	/* only the reset waits for this */

	struct mutex lock;		/* one transaction at a time */
	unsigned int next_slot;
	u8 token;
	u8 seq;

	spinlock_t rx_lock;		/* the fields below */
	bool waiting;
	u32 resp[CPM_PAYLOAD_WORDS];
	struct completion rx_done;
	mbu_cpm_power_fn power_fn;
	void *power_data;

	struct mutex mbfs_lock;		/* the fields below */
	bool mbfs_ready;
	u32 mbfs_root;
};

static void mbu_cpm_tx_done(struct mbox_client *cl, void *msg, int r)
{
	struct mbu_cpm_slot *slot = container_of(cl, struct mbu_cpm_slot, cl);

	WRITE_ONCE(slot->busy, false);
	complete(&slot->cpm->tx_done);
}

static void mbu_cpm_rx(struct mbox_client *cl, void *msg)
{
	struct mbu_cpm *cpm = container_of(cl, struct mbu_cpm_slot, cl)->cpm;
	const u32 *words = msg;

	scoped_guard(spinlock_irqsave, &cpm->rx_lock) {
		/* The token tells a late response to an older request apart */
		if (cpm->waiting && mbu_cpm_is_response(words[0], cpm->token)) {
			memcpy(cpm->resp, words + 1, sizeof(cpm->resp));
			cpm->waiting = false;
			complete(&cpm->rx_done);
			return;
		}
		if (cpm->power_fn && mbu_cpm_is_power_event(words[0])) {
			cpm->power_fn(cpm->power_data, words[1]);
			return;
		}
	}

	if (words[0] == CPM_QUEUE_RESET)
		dev_err_ratelimited(cpm->dev, "the firmware has reset its queue\n");
	else
		dev_dbg_ratelimited(cpm->dev, "dropped message %08x %08x %08x %08x\n",
				    words[0], words[1], words[2], words[3]);
}

/* Put slot->msg of the next slot into the request queue */
static int mbu_cpm_send(struct mbu_cpm *cpm)
{
	struct mbu_cpm_slot *slot = &cpm->slots[cpm->next_slot];
	int ret;

	WRITE_ONCE(slot->busy, true);
	ret = mbox_send_message(slot->chan, slot->msg);
	if (ret < 0) {
		WRITE_ONCE(slot->busy, false);
		return ret;
	}
	cpm->next_slot = (cpm->next_slot + 1) % CPM_REQ_SLOTS;

	return 0;
}

/*
 * Send a request to a CPM service and wait for the response. Returns -EBUSY if
 * the CPM has stopped reading requests, and -ETIMEDOUT if no response comes. The
 * status in @resp, if the service has one, is left to the caller.
 */
static int mbu_cpm_xfer(struct mbu_cpm *cpm, u8 service,
			const u32 req[CPM_PAYLOAD_WORDS],
			u32 resp[CPM_PAYLOAD_WORDS])
{
	struct mbu_cpm_slot *slot;
	int ret;

	KUNIT_STATIC_STUB_REDIRECT(mbu_cpm_xfer, cpm, service, req, resp);

	guard(mutex)(&cpm->lock);

	/*
	 * The mailbox framework would hold on to a message for a slot that is
	 * still in use, and send it at some later time.
	 */
	slot = &cpm->slots[cpm->next_slot];
	if (READ_ONCE(slot->busy))
		return -EBUSY;

	scoped_guard(spinlock_irqsave, &cpm->rx_lock) {
		cpm->token = (cpm->token + 1) & FIELD_MAX(CPM_HDR_TOKEN);
		reinit_completion(&cpm->rx_done);
		cpm->waiting = true;
	}

	slot->msg[0] = mbu_cpm_request_header(service, cpm->token, cpm->seq);
	memcpy(slot->msg + 1, req, sizeof(cpm->resp));
	cpm->seq = cpm->seq == CPM_HDR_SEQ_MAX ? CPM_HDR_SEQ_MIN : cpm->seq + 1;

	ret = mbu_cpm_send(cpm);
	if (!ret)
		wait_for_completion_timeout(&cpm->rx_done,
					    msecs_to_jiffies(CPM_TIMEOUT_MS));

	scoped_guard(spinlock_irqsave, &cpm->rx_lock) {
		if (cpm->waiting) {
			cpm->waiting = false;
			if (!ret)
				ret = -ETIMEDOUT;
		} else {
			memcpy(resp, cpm->resp, sizeof(cpm->resp));
		}
	}

	if (ret)
		dev_err_ratelimited(cpm->dev, "service %#x, request %08x: error %d\n",
				    service, req[0], ret);
	return ret;
}

static int mbu_cpm_dvfs_xfer(struct mbu_cpm *cpm, u32 cmd, u32 domain, u32 level,
			     u32 resp[CPM_PAYLOAD_WORDS])
{
	u32 req[CPM_PAYLOAD_WORDS] = {
		FIELD_PREP(CPM_DVFS_CMD, cmd) | FIELD_PREP(CPM_DVFS_DOMAIN, domain) |
		FIELD_PREP(CPM_DVFS_LEVEL, level),
	};

	return mbu_cpm_xfer(cpm, CPM_SERVICE_PWRBLK, req, resp);
}

/**
 * mbu_cpm_get_opps() - read the frequency table of a DVFS domain
 * @cpm: the CPM
 * @domain: name of the domain, such as "gpu"
 * @opps: filled in with the table. The index is the performance level, and
 *	level 0 is the fastest.
 *
 * Return: the number of levels, -ENOENT if there is no such domain, -EPROTO if
 * the table is not in descending order, or another negative error.
 */
int mbu_cpm_get_opps(struct mbu_cpm *cpm, const char *domain,
		     struct mbu_cpm_opp opps[MBU_CPM_MAX_LEVELS])
{
	u32 resp[CPM_PAYLOAD_WORDS], domains, levels, last = U32_MAX, d, l;
	char name[CPM_DVFS_NAME_LEN];
	int ret;

	if (strlen(domain) > sizeof(name))
		return -ENOENT;

	ret = mbu_cpm_dvfs_xfer(cpm, CPM_DVFS_CMD_NUM_DOMAINS, 0, 0, resp);
	if (ret)
		return ret;
	domains = min(FIELD_GET(CPM_DVFS_COUNT, resp[0]), CPM_DVFS_MAX_DOMAINS);

	for (d = 0; d < domains; d++) {
		ret = mbu_cpm_dvfs_xfer(cpm, CPM_DVFS_CMD_DOMAIN_INFO, d, 0, resp);
		if (ret)
			return ret;
		mbu_cpm_get_text(name, resp + 1);
		if (!strncmp(name, domain, sizeof(name)))
			break;
	}
	if (d == domains)
		return -ENOENT;
	levels = min(FIELD_GET(CPM_DVFS_COUNT, resp[0]), MBU_CPM_MAX_LEVELS);

	for (l = 0; l < levels; l++) {
		/* A response has two levels */
		if (!(l % 2)) {
			ret = mbu_cpm_dvfs_xfer(cpm, CPM_DVFS_CMD_OPPS, d, l, resp);
			if (ret)
				return ret;
		}
		mbu_cpm_decode_opp(&opps[l], resp[1 + l % 2]);

		if (!opps[l].supported)
			continue;
		if (opps[l].freq_mhz > last) {
			dev_err(cpm->dev, "%s: level %u is faster than the one before\n",
				domain, l);
			return -EPROTO;
		}
		last = opps[l].freq_mhz;
	}

	return levels;
}
EXPORT_SYMBOL_GPL(mbu_cpm_get_opps);

/* Run an MBFS command, and turn its status into an error code */
static int mbu_cpm_mbfs_xfer(struct mbu_cpm *cpm, u32 cmd, u32 handle,
			     const u32 arg[2], u32 resp[CPM_PAYLOAD_WORDS])
{
	u32 req[CPM_PAYLOAD_WORDS] = {
		FIELD_PREP(CPM_MBFS_CMD, cmd) | FIELD_PREP(CPM_MBFS_HANDLE, handle),
		arg ? arg[0] : 0, arg ? arg[1] : 0,
	};
	int ret;

	ret = mbu_cpm_xfer(cpm, CPM_SERVICE_MBFS, req, resp);

	return ret ?: mbu_cpm_mbfs_errno(resp[0]);
}

static int mbu_cpm_mbfs_get_root(struct mbu_cpm *cpm, u32 *handle)
{
	u32 resp[CPM_PAYLOAD_WORDS], major, minor;
	int ret;

	guard(mutex)(&cpm->mbfs_lock);

	if (!cpm->mbfs_ready) {
		ret = mbu_cpm_mbfs_xfer(cpm, CPM_MBFS_CMD_VERSION, 0, NULL, resp);
		if (ret)
			return ret;
		major = FIELD_GET(CPM_MBFS_VERSION_MAJOR, resp[1]);
		minor = FIELD_GET(CPM_MBFS_VERSION_MINOR, resp[1]);
		if (major != 0 || minor < 1) {
			dev_err(cpm->dev, "MBFS version %u.%u is not supported\n",
				major, minor);
			return -EPROTONOSUPPORT;
		}

		ret = mbu_cpm_mbfs_xfer(cpm, CPM_MBFS_CMD_ROOT, 0, NULL, resp);
		if (ret)
			return ret;
		cpm->mbfs_root = FIELD_GET(CPM_MBFS_HANDLE, resp[0]);
		cpm->mbfs_ready = true;
	}
	*handle = cpm->mbfs_root;

	return 0;
}

static int mbu_cpm_mbfs_find(struct mbu_cpm *cpm, const char *name, size_t len,
			     u32 *handle)
{
	char padded[CPM_MBFS_NAME_LEN] = { };
	u32 resp[CPM_PAYLOAD_WORDS], base[2], ext[2];
	int ret;

	if (!len || len > sizeof(padded))
		return -EINVAL;
	memcpy(padded, name, len);
	mbu_cpm_put_text(base, padded);
	mbu_cpm_put_text(ext, padded + CPM_MBFS_NAME_PART);

	ret = mbu_cpm_mbfs_xfer(cpm, CPM_MBFS_CMD_FIND_CHILD, *handle, base, resp);
	if (ret)
		return ret;

	/* That was the first child with this base name. Is it the right one? */
	if (resp[1] != ext[0] || resp[2] != ext[1]) {
		ret = mbu_cpm_mbfs_xfer(cpm, CPM_MBFS_CMD_FIND_HOMONYM,
					FIELD_GET(CPM_MBFS_HANDLE, resp[0]), ext, resp);
		if (ret)
			return ret;
	}
	*handle = FIELD_GET(CPM_MBFS_HANDLE, resp[0]);

	return 0;
}

/**
 * mbu_cpm_mbfs_lookup() - find a file or folder
 * @cpm: the CPM
 * @path: path from the root, such as "syspm/clients/vm1/gpu.v"
 * @handle: set to the handle, which stays valid. Keep it: every part of the
 *	path takes one or two requests to look up.
 *
 * Return: 0, -ENOENT, -EINVAL if @path is malformed, or another negative error.
 */
int mbu_cpm_mbfs_lookup(struct mbu_cpm *cpm, const char *path, u32 *handle)
{
	u32 node;
	int ret;

	KUNIT_STATIC_STUB_REDIRECT(mbu_cpm_mbfs_lookup, cpm, path, handle);

	ret = mbu_cpm_mbfs_get_root(cpm, &node);
	if (ret)
		return ret;

	for (;;) {
		size_t len = strcspn(path, "/");

		ret = mbu_cpm_mbfs_find(cpm, path, len, &node);
		if (ret)
			return ret;
		if (!path[len])
			break;
		path += len + 1;
	}
	*handle = node;

	return 0;
}
EXPORT_SYMBOL_GPL(mbu_cpm_mbfs_lookup);

/**
 * mbu_cpm_mbfs_read() - read a file
 * @cpm: the CPM
 * @handle: the file, from mbu_cpm_mbfs_lookup()
 * @val: set to the value
 *
 * Return: 0 or a negative error.
 */
int mbu_cpm_mbfs_read(struct mbu_cpm *cpm, u32 handle, u64 *val)
{
	u32 resp[CPM_PAYLOAD_WORDS];
	int ret;

	KUNIT_STATIC_STUB_REDIRECT(mbu_cpm_mbfs_read, cpm, handle, val);

	ret = mbu_cpm_mbfs_xfer(cpm, CPM_MBFS_CMD_READ, handle, NULL, resp);
	if (ret)
		return ret;
	*val = (u64)resp[2] << 32 | resp[1];

	return 0;
}
EXPORT_SYMBOL_GPL(mbu_cpm_mbfs_read);

/**
 * mbu_cpm_mbfs_write() - write a file
 * @cpm: the CPM
 * @handle: the file, from mbu_cpm_mbfs_lookup()
 * @val: the value
 *
 * Return: 0, -EAGAIN if the CPM has accepted the write but has not finished it,
 * or another negative error. Power domains answer -EAGAIN when they start to
 * switch. Do not write the value again then; the CPM sends a message when it is
 * done.
 */
int mbu_cpm_mbfs_write(struct mbu_cpm *cpm, u32 handle, u64 val)
{
	u32 arg[2] = { lower_32_bits(val), upper_32_bits(val) };
	u32 resp[CPM_PAYLOAD_WORDS];

	KUNIT_STATIC_STUB_REDIRECT(mbu_cpm_mbfs_write, cpm, handle, val);

	return mbu_cpm_mbfs_xfer(cpm, CPM_MBFS_CMD_WRITE, handle, arg, resp);
}
EXPORT_SYMBOL_GPL(mbu_cpm_mbfs_write);

/**
 * mbu_cpm_set_power_handler() - be told when a power domain has switched
 * @cpm: the CPM
 * @fn: called with @data and the CPM's number of the domain, in interrupt
 *	context. NULL removes the handler, which is not running anymore then.
 * @data: passed to @fn
 *
 * There is one handler, which is that of the power domain driver.
 */
void mbu_cpm_set_power_handler(struct mbu_cpm *cpm, mbu_cpm_power_fn fn, void *data)
{
	guard(spinlock_irqsave)(&cpm->rx_lock);

	cpm->power_fn = fn;
	cpm->power_data = data;
}
EXPORT_SYMBOL_GPL(mbu_cpm_set_power_handler);

/**
 * mbu_cpm_get() - find the CPM that a device's "google,cpm" property names
 * @dev: the device
 *
 * There is nothing to put: the CPM driver cannot be unbound.
 *
 * Return: the CPM or an ERR_PTR(), -EPROBE_DEFER until the CPM has probed.
 */
struct mbu_cpm *mbu_cpm_get(struct device *dev)
{
	struct device_node *np __free(device_node) =
		of_parse_phandle(dev->of_node, "google,cpm", 0);
	struct platform_device *pdev;
	struct mbu_cpm *cpm;

	if (!np)
		return ERR_PTR(-ENODEV);

	pdev = of_find_device_by_node(np);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);
	cpm = platform_get_drvdata(pdev);
	platform_device_put(pdev);

	return cpm ?: ERR_PTR(-EPROBE_DEFER);
}
EXPORT_SYMBOL_GPL(mbu_cpm_get);

static struct mbu_cpm *mbu_cpm_alloc(struct device *dev)
{
	struct mbu_cpm *cpm;

	cpm = devm_kzalloc(dev, sizeof(*cpm), GFP_KERNEL);
	if (!cpm)
		return NULL;

	cpm->dev = dev;
	cpm->seq = CPM_HDR_SEQ_MIN;
	mutex_init(&cpm->lock);
	mutex_init(&cpm->mbfs_lock);
	spin_lock_init(&cpm->rx_lock);
	init_completion(&cpm->tx_done);
	init_completion(&cpm->rx_done);

	return cpm;
}

/* We do not know where the firmware is in its queues. Both start over at slot 0. */
static int mbu_cpm_reset_queues(struct mbu_cpm *cpm)
{
	int ret;

	cpm->slots[0].msg[0] = CPM_QUEUE_RESET;
	ret = mbu_cpm_send(cpm);
	if (ret)
		return ret;
	if (!wait_for_completion_timeout(&cpm->tx_done,
					 msecs_to_jiffies(CPM_TIMEOUT_MS)))
		return -ETIMEDOUT;
	cpm->next_slot = 0;

	return 0;
}

static int mbu_cpm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct platform_device *pd;
	struct mbu_cpm *cpm;
	int i, ret;

	cpm = mbu_cpm_alloc(dev);
	if (!cpm)
		return -ENOMEM;

	for (i = 0; i < CPM_SLOTS; i++) {
		struct mbu_cpm_slot *slot = &cpm->slots[i];

		slot->cpm = cpm;
		slot->cl.dev = dev;
		if (i < CPM_REQ_SLOTS)
			slot->cl.tx_done = mbu_cpm_tx_done;
		else
			slot->cl.rx_callback = mbu_cpm_rx;

		slot->chan = mbox_request_channel(&slot->cl, i);
		if (IS_ERR(slot->chan)) {
			ret = dev_err_probe(dev, PTR_ERR(slot->chan),
					    "no mailbox channel %d\n", i);
			goto err_free;
		}
	}

	ret = mbu_cpm_reset_queues(cpm);
	if (ret) {
		dev_err(dev, "the firmware does not answer: %d\n", ret);
		goto err_free;
	}

	/* Last: mbu_cpm_get() takes this as "probed" */
	platform_set_drvdata(pdev, cpm);

	/* Everything else works without the power domains */
	pd = platform_device_register_data(dev, "google-mbu-cpm-pd",
					   PLATFORM_DEVID_NONE, NULL, 0);
	if (IS_ERR(pd))
		dev_err(dev, "no power domains: %pe\n", pd);

	return 0;

err_free:
	while (i--)
		mbox_free_channel(cpm->slots[i].chan);
	return ret;
}

static const struct of_device_id mbu_cpm_of_match[] = {
	{ .compatible = "google,mbu-cpm" },
	{ }
};

static struct platform_driver mbu_cpm_driver = {
	.probe = mbu_cpm_probe,
	.driver = {
		.name = "google-mbu-cpm",
		.of_match_table = mbu_cpm_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mbu_cpm_driver);

#if IS_ENABLED(CONFIG_GOOGLE_MBU_CPM_KUNIT_TEST)
#include "mbu-cpm-test.c"
#endif
