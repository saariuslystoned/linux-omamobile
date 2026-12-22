// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google MBA mailbox controller
 *
 * An MBA client window connects the AP to a coprocessor of a Google Tensor
 * SoC. It has a bank of message registers, a register that interrupts the
 * remote, and one interrupt that reports both an incoming message (MSG) and
 * the remote's acknowledgment of ours (ACK). Two modes are supported:
 *
 * - Non-queue: the whole bank holds one message, as for the GSA security core.
 *   There is one channel.
 * - Queue ("queue-mode"): the bank is a ring of slots of "payload-size" words,
 *   as for the CPM power firmware. Every slot is a channel. The remote reads
 *   the slots in order, so the client must send on the channels in order.
 *
 * A window also has doorbells, which are not supported here.
 *
 * In queue mode, a message whose first word is MBA_QUEUE_RESET, sent in slot 0,
 * asks the remote to start over. Once it is acknowledged, both sides continue
 * at slot 0.
 *
 * Register names and the queue protocol follow Google's GPL-2.0 driver,
 * google-modules/soc/rdo/drivers/mailbox/goog-mba-ctrl.c,
 * Copyright (c) 2023 Google LLC.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mailbox_controller.h>
#include <linux/mfd/syscon.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/spinlock.h>

/* Client window */
#define MBA_IRQ_TRIG			0x00
#define MBA_IRQ_CONFIG			0x04
#define MBA_IRQ_CONFIG_AUTO_ACK		BIT(8)	/* clearing MSG acks the remote */
#define MBA_IRQ_CONFIG_MSG_EN		BIT(16)
#define MBA_IRQ_CONFIG_ACK_EN		BIT(24)
#define MBA_IRQ_CONFIG_ALL		(MBA_IRQ_CONFIG_AUTO_ACK | \
					 MBA_IRQ_CONFIG_MSG_EN | \
					 MBA_IRQ_CONFIG_ACK_EN)
#define MBA_IRQ_STATUS			0x08	/* write 1 to clear */
#define MBA_IRQ_STATUS_MSG		BIT(0)
#define MBA_IRQ_STATUS_ACK		BIT(8)
#define MBA_OUTSTANDING			0x10	/* sent, not acknowledged yet */
#define MBA_IP_VERSION			0x30
#define MBA_NUM_MSG_REG			0x34	/* IP version 3 and later */
#define MBA_MSG_V1			0x20
#define MBA_MSG				0x100

/* Global block, shared by the clients of one coprocessor */
#define MBA_GLOBAL_IP_VERSION		0x04
#define MBA_GLOBAL_NUM_MSG_REG(client)	(0x10 + (client) * 4)

#define MBA_IP_VERSION_MAJOR		GENMASK(31, 24)

#define MBA_QUEUE_RESET			0x100

/* Clients exchange plain u32 arrays with us: no message is longer than this */
#define MBA_MAX_WORDS			32

struct mba_ctrl {
	struct device *dev;
	void __iomem *base;
	void __iomem *msg;
	int irq;
	bool queue;
	u32 words;			/* in a message */
	struct mbox_controller mbox;

	struct mutex active_lock;	/* active */
	unsigned int active;		/* channels with a client */

	spinlock_t lock;		/* tx_* against the interrupt handler */
	u32 tx_wr;
	u32 tx_rd;
	u32 tx_used;
	u32 rx_rd;			/* interrupt handler only */
	u32 rx[MBA_MAX_WORDS];
};

static u32 mba_chan_index(struct mba_ctrl *mba, struct mbox_chan *chan)
{
	return chan - mba->mbox.chans;
}

static void __iomem *mba_slot(struct mba_ctrl *mba, u32 slot)
{
	return mba->msg + slot * mba->words * sizeof(u32);
}

static int mba_ctrl_send_data(struct mbox_chan *chan, void *data)
{
	struct mba_ctrl *mba = chan->con_priv;
	u32 slot = mba_chan_index(mba, chan);
	void __iomem *msg = mba_slot(mba, slot);
	const u32 *words = data;
	u32 i;

	if (!words)
		return -EINVAL;

	guard(spinlock_irqsave)(&mba->lock);

	if (mba->queue) {
		if (mba->tx_used == mba->mbox.num_chans)
			return -EBUSY;
		if (slot != mba->tx_wr) {
			dev_err(mba->dev, "message for slot %u, but %u is next\n",
				slot, mba->tx_wr);
			return -EPROTO;
		}
		mba->tx_wr = (slot + 1) % mba->mbox.num_chans;
		mba->tx_used++;
	}

	for (i = 0; i < mba->words; i++)
		writel(words[i], msg + i * sizeof(u32));
	writel(1, mba->base + MBA_IRQ_TRIG);

	return 0;
}

static void mba_ctrl_tx_done(struct mba_ctrl *mba)
{
	u32 done, slot;

	if (!mba->queue) {
		mbox_chan_txdone(&mba->mbox.chans[0], 0);
		return;
	}

	scoped_guard(spinlock_irqsave, &mba->lock) {
		done = readl(mba->base + MBA_OUTSTANDING);
		done = mba->tx_used - min(done, mba->tx_used);
	}

	while (done--) {
		scoped_guard(spinlock_irqsave, &mba->lock) {
			slot = mba->tx_rd;
			mba->tx_rd = (slot + 1) % mba->mbox.num_chans;
			mba->tx_used--;
			if (!slot && readl(mba->msg) == MBA_QUEUE_RESET) {
				mba->tx_wr = 0;
				mba->tx_rd = 0;
				mba->tx_used = 0;
				done = 0;
			}
		}
		/* Not under the lock: the client may send its next message */
		mbox_chan_txdone(&mba->mbox.chans[slot], 0);
	}
}

static void mba_ctrl_rx(struct mba_ctrl *mba)
{
	u32 slot = 0, i;

	if (mba->queue) {
		slot = mba->rx_rd;
		mba->rx_rd = (slot + 1) % mba->mbox.num_chans;
	}

	for (i = 0; i < mba->words; i++)
		mba->rx[i] = readl(mba_slot(mba, slot) + i * sizeof(u32));

	/*
	 * This acks the message, after which the remote may reuse the
	 * registers. If more messages wait in the queue, the interrupt fires
	 * again.
	 */
	writel(MBA_IRQ_STATUS_MSG, mba->base + MBA_IRQ_STATUS);

	mbox_chan_received_data(&mba->mbox.chans[slot], mba->rx);
}

static irqreturn_t mba_ctrl_irq(int irq, void *data)
{
	struct mba_ctrl *mba = data;
	u32 status = readl(mba->base + MBA_IRQ_STATUS);

	status &= MBA_IRQ_STATUS_MSG | MBA_IRQ_STATUS_ACK;
	if (!status)
		return IRQ_NONE;

	if (status & MBA_IRQ_STATUS_ACK) {
		/* First, so that an ACK which comes in meanwhile is not lost */
		writel(MBA_IRQ_STATUS_ACK, mba->base + MBA_IRQ_STATUS);
		mba_ctrl_tx_done(mba);
	}

	if (status & MBA_IRQ_STATUS_MSG)
		mba_ctrl_rx(mba);

	/* Let the line drop before the handler returns */
	readl(mba->base + MBA_IRQ_STATUS);

	return IRQ_HANDLED;
}

/*
 * The slots of a queue share the interrupt. It is on only while all of them
 * have a client, so that no message can arrive for a channel without one.
 */
static int mba_ctrl_startup(struct mbox_chan *chan)
{
	struct mba_ctrl *mba = chan->con_priv;

	guard(mutex)(&mba->active_lock);

	if (++mba->active == mba->mbox.num_chans)
		writel(MBA_IRQ_CONFIG_ALL, mba->base + MBA_IRQ_CONFIG);

	return 0;
}

static void mba_ctrl_shutdown(struct mbox_chan *chan)
{
	struct mba_ctrl *mba = chan->con_priv;

	guard(mutex)(&mba->active_lock);

	if (mba->active-- == mba->mbox.num_chans) {
		writel(0, mba->base + MBA_IRQ_CONFIG);
		readl(mba->base + MBA_IRQ_CONFIG);
		synchronize_irq(mba->irq);
	}
}

static const struct mbox_chan_ops mba_ctrl_chan_ops = {
	.send_data = mba_ctrl_send_data,
	.startup = mba_ctrl_startup,
	.shutdown = mba_ctrl_shutdown,
};

/* The size of the message bank, in words, and where it starts */
static int mba_ctrl_get_bank(struct mba_ctrl *mba, u32 *bank_words)
{
	struct device_node *np = mba->dev->of_node;
	struct regmap *global = NULL;
	u32 client = 0, major, val;
	int ret;

	if (of_property_present(np, "google,syscon-phandle")) {
		global = syscon_regmap_lookup_by_phandle_args(np, "google,syscon-phandle",
							      1, &client);
		if (IS_ERR(global))
			return dev_err_probe(mba->dev, PTR_ERR(global),
					     "no global register block\n");
	}

	if (of_property_read_u32_index(np, "mba-ip-version", 0, &major)) {
		if (global) {
			ret = regmap_read(global, MBA_GLOBAL_IP_VERSION, &val);
			if (ret)
				return ret;
		} else {
			val = readl(mba->base + MBA_IP_VERSION);
		}
		major = FIELD_GET(MBA_IP_VERSION_MAJOR, val);
	}

	mba->msg = mba->base + (major == 1 ? MBA_MSG_V1 : MBA_MSG);

	if (major >= 3) {
		*bank_words = readl(mba->base + MBA_NUM_MSG_REG);
		return 0;
	}

	if (!global)
		return dev_err_probe(mba->dev, -EINVAL,
				     "IP version %u needs google,syscon-phandle\n", major);

	return regmap_read(global, MBA_GLOBAL_NUM_MSG_REG(client), bank_words);
}

static int mba_ctrl_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	u32 bank_words, max_words;
	struct mba_ctrl *mba;
	struct resource *res;
	int i, ret;

	mba = devm_kzalloc(dev, sizeof(*mba), GFP_KERNEL);
	if (!mba)
		return -ENOMEM;

	mba->dev = dev;
	mba->queue = of_property_read_bool(dev->of_node, "queue-mode");
	mutex_init(&mba->active_lock);
	spin_lock_init(&mba->lock);

	mba->base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(mba->base))
		return PTR_ERR(mba->base);
	if (resource_size(res) <= MBA_MSG)
		return -EINVAL;

	ret = mba_ctrl_get_bank(mba, &bank_words);
	if (ret)
		return ret;

	max_words = (resource_size(res) - MBA_MSG) / sizeof(u32);
	mba->words = bank_words;
	of_property_read_u32(dev->of_node, "payload-size", &mba->words);
	mba->words = min(mba->words, bank_words);

	if (!mba->words || mba->words > MBA_MAX_WORDS || bank_words > max_words ||
	    (mba->queue && bank_words % mba->words))
		return dev_err_probe(dev, -EINVAL,
				     "unusable: %u message registers, %u words per message\n",
				     bank_words, mba->words);

	mba->mbox.dev = dev;
	mba->mbox.ops = &mba_ctrl_chan_ops;
	mba->mbox.txdone_irq = true;
	mba->mbox.num_chans = mba->queue ? bank_words / mba->words : 1;
	mba->mbox.chans = devm_kcalloc(dev, mba->mbox.num_chans,
				       sizeof(*mba->mbox.chans), GFP_KERNEL);
	if (!mba->mbox.chans)
		return -ENOMEM;
	for (i = 0; i < mba->mbox.num_chans; i++)
		mba->mbox.chans[i].con_priv = mba;

	/* Drop whatever the bootloader left behind */
	writel(0, mba->base + MBA_IRQ_CONFIG);
	writel(MBA_IRQ_STATUS_MSG | MBA_IRQ_STATUS_ACK, mba->base + MBA_IRQ_STATUS);

	mba->irq = platform_get_irq(pdev, 0);
	if (mba->irq < 0)
		return mba->irq;

	/* Power domains are switched through the CPM after devices suspend */
	ret = devm_request_irq(dev, mba->irq, mba_ctrl_irq, IRQF_NO_SUSPEND,
			       dev_name(dev), mba);
	if (ret)
		return ret;

	return devm_mbox_controller_register(dev, &mba->mbox);
}

static const struct of_device_id mba_ctrl_of_match[] = {
	{ .compatible = "google,mba-ctrl" },
	{ }
};
MODULE_DEVICE_TABLE(of, mba_ctrl_of_match);

static struct platform_driver mba_ctrl_driver = {
	.probe = mba_ctrl_probe,
	.driver = {
		.name = "google-mba-ctrl",
		.of_match_table = mba_ctrl_of_match,
	},
};
module_platform_driver(mba_ctrl_driver);

MODULE_DESCRIPTION("Google MBA mailbox controller");
MODULE_LICENSE("GPL");
