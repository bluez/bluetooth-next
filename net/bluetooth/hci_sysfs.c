// SPDX-License-Identifier: GPL-2.0
/* Bluetooth HCI driver model support. */

#include <linux/container_of.h>
#include <linux/errno.h>
#include <linux/module.h>
#include <linux/workqueue.h>

#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>

static const struct class bt_class = {
	.name = "bluetooth",
};

static void bt_link_release(struct device *dev)
{
	struct hci_conn *conn = to_hci_conn(dev);
	struct device *parent = dev->parent;

	kfree(conn);
	put_device(parent);
}

static const struct device_type bt_link = {
	.name    = "link",
	.release = bt_link_release,
};

/*
 * The rfcomm tty device will possibly retain even when conn
 * is down, and sysfs doesn't support move zombie device,
 * so we should move the device before conn device is destroyed.
 */
static int __match_tty(struct device *dev, const void *data)
{
	return !strncmp(dev_name(dev), "rfcomm", 6);
}

void hci_conn_init_sysfs(struct hci_conn *conn)
{
	struct hci_dev *hdev = conn->hdev;

	bt_dev_dbg(hdev, "conn %p", conn);

	conn->dev.type = &bt_link;
	conn->dev.class = &bt_class;
	conn->dev.parent = get_device(&hdev->dev);

	device_initialize(&conn->dev);
}

void hci_conn_add_sysfs(struct hci_conn *conn)
{
	struct hci_dev *hdev = conn->hdev;

	bt_dev_dbg(hdev, "conn %p", conn);

	if (device_is_registered(&conn->dev))
		return;

	dev_set_name(&conn->dev, "%s:%d", hdev->name, conn->handle);

	if (device_add(&conn->dev) < 0)
		bt_dev_err(hdev, "failed to register connection device");
}

void hci_conn_del_sysfs(struct hci_conn *conn)
{
	struct hci_dev *hdev = conn->hdev;

	bt_dev_dbg(hdev, "conn %p", conn);

	if (!device_is_registered(&conn->dev)) {
		/* If device_add() has *not* succeeded, use *only* put_device()
		 * to drop the reference count.
		 */
		put_device(&conn->dev);
		return;
	}

	/* If there are devices using the connection as parent reset it to NULL
	 * before unregistering the device.
	 */
	while (1) {
		struct device *dev;

		dev = device_find_child(&conn->dev, NULL, __match_tty);
		if (!dev)
			break;
		device_move(dev, NULL, DPM_ORDER_DEV_LAST);
		put_device(dev);
	}

	device_unregister(&conn->dev);
}

static struct workqueue_struct *hci_release_wq;

static void hci_release_dev_work(struct work_struct *work)
{
	struct hci_dev *hdev = container_of(work, struct hci_dev, release_work);

	hci_release_dev(hdev);
	module_put(THIS_MODULE);
}

void hci_flush_release_wq(void)
{
	flush_workqueue(hci_release_wq);
}

static void bt_host_release(struct device *dev)
{
	struct hci_dev *hdev = to_hci_dev(dev);

	if (hci_dev_test_flag(hdev, HCI_UNREGISTER)) {
		/* Defer hci_release_dev() because put_device() on a lingering
		 * hci_dev may be invoked under socket/channel/connection/rtnl
		 * locks that sit below hdev->workqueue and hdev->lock in the
		 * lock hierarchy. Keep the module reference until the worker
		 * completes; bt_sysfs_cleanup() drains hci_release_wq on exit.
		 */
		queue_work(hci_release_wq, &hdev->release_work);
		return;
	}

	cleanup_srcu_struct(&hdev->srcu);
	kfree(hdev);
	module_put(THIS_MODULE);
}

static ssize_t reset_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct hci_dev *hdev = to_hci_dev(dev);

	if (hdev->reset)
		hdev->reset(hdev);

	return count;
}
static DEVICE_ATTR_WO(reset);

static struct attribute *bt_host_attrs[] = {
	&dev_attr_reset.attr,
	NULL,
};
ATTRIBUTE_GROUPS(bt_host);

static const struct device_type bt_host = {
	.name    = "host",
	.release = bt_host_release,
	.groups = bt_host_groups,
};

void hci_init_sysfs(struct hci_dev *hdev)
{
	struct device *dev = &hdev->dev;

	dev->type = &bt_host;
	dev->class = &bt_class;

	INIT_WORK(&hdev->release_work, hci_release_dev_work);
	__module_get(THIS_MODULE);
	device_initialize(dev);
}

int __init bt_sysfs_init(void)
{
	int err;

	hci_release_wq = alloc_workqueue("hci_release", WQ_UNBOUND, 0);
	if (!hci_release_wq)
		return -ENOMEM;

	err = class_register(&bt_class);
	if (err) {
		destroy_workqueue(hci_release_wq);
		return err;
	}

	return 0;
}

void bt_sysfs_cleanup(void)
{
	destroy_workqueue(hci_release_wq);
	class_unregister(&bt_class);
}
