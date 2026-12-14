// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Copyright (C) 2024, X-Ring technologies Inc., All rights reserved.
 * Mainline Linux adaptation using standard drivers/firmware/arm_ffa.
 */

#include <linux/arm_ffa.h>
#include <linux/errno.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/types.h>
#include <soc/xring/xsp_ffa.h>

struct xrsp_ffa {
	bool is_inited;
	struct ffa_device *dev;
	const struct ffa_ops *ops;
	struct mutex mutex;
};

static struct xrsp_ffa xrsp_ffa;

static const struct ffa_device_id xrsp_ffa_device_id[] = {
	{ UUID_INIT(0x486178e0, 0xe7f8, 0x11e3, 0xbc, 0x5e, 0x00,
		    0x02, 0xa5, 0xd5, 0xc5, 0x1b) },
	{}
};

static void xrsp_ffa_remove(struct ffa_device *ffa_dev)
{
	xrsp_ffa.is_inited = false;
	mutex_destroy(&xrsp_ffa.mutex);
}

static int xrsp_ffa_probe(struct ffa_device *ffa_dev)
{
	if (IS_ERR_OR_NULL(ffa_dev->ops))
		return -ENODEV;

	mutex_init(&xrsp_ffa.mutex);
	xrsp_ffa.dev = ffa_dev;
	xrsp_ffa.ops = ffa_dev->ops;
	xrsp_ffa.is_inited = true;
	pr_info("xrsp: FF-A secure partition ready\n");

	return 0;
}

static struct ffa_driver xrsp_ffa_driver = {
	.name = "xsp1",
	.probe = xrsp_ffa_probe,
	.remove = xrsp_ffa_remove,
	.id_table = xrsp_ffa_device_id,
};

bool xrsp_ffa_is_ready(void)
{
	return xrsp_ffa.is_inited;
}
EXPORT_SYMBOL_GPL(xrsp_ffa_is_ready);

int xrsp_ffa_direct_message(struct xsp_ffa_msg *msg)
{
	struct ffa_send_direct_data data;
	int ret;

	if (!msg)
		return -EFAULT;

	if (!xrsp_ffa.is_inited)
		return -EAGAIN;

	data = (struct ffa_send_direct_data){
		.data0 = msg->fid,
		.data1 = msg->data0,
		.data2 = msg->data1,
		.data3 = msg->data2,
		.data4 = msg->data3,
	};

	ret = xrsp_ffa.ops->msg_ops->sync_send_receive(xrsp_ffa.dev, &data);
	if (ret) {
		pr_err("xrsp: ffa direct msg failed: %d\n", ret);
		return ret;
	}

	msg->ret = data.data0;
	msg->data0 = data.data1;
	msg->data1 = data.data2;
	msg->data2 = data.data3;
	msg->data3 = data.data4;
	return 0;
}
EXPORT_SYMBOL_GPL(xrsp_ffa_direct_message);

module_ffa_driver(xrsp_ffa_driver);

MODULE_AUTHOR("X-Ring technologies Inc.");
MODULE_DESCRIPTION("Xiaomi XRING Rust Secure Partition FF-A client");
MODULE_LICENSE("GPL");
