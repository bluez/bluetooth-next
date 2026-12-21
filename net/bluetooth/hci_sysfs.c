// SPDX-License-Identifier: GPL-2.0
/* Bluetooth HCI driver model support. */

#include <linux/module.h>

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

static void bt_host_release(struct device *dev)
{
	struct hci_dev *hdev = to_hci_dev(dev);

	if (hci_dev_test_flag(hdev, HCI_UNREGISTER)) {
		hci_release_dev(hdev);
	} else {
		cleanup_srcu_struct(&hdev->srcu);
		kfree(hdev);
	}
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

/* Upper bound for the wait in bt_host_prepare(). A setup normally ends
 * within a few seconds.
 */
#define BT_HOST_PREPARE_TIMEOUT_MS	10000

static void bt_host_pm_barrier(struct work_struct *work)
{
	struct hci_dev *hdev = container_of(work, struct hci_dev, pm_barrier);

	complete(&hdev->pm_barrier_done);
}

/* Wait for the work queued on hdev->req_workqueue so far. The workqueue
 * is ordered, so the barrier runs after it. A barrier left from an
 * earlier timed out wait is retired first, so that it cannot end this
 * wait. Returns the time left, 0 if the wait timed out.
 */
static unsigned long bt_host_flush_req(struct hci_dev *hdev,
				       unsigned long timeout)
{
	cancel_work_sync(&hdev->pm_barrier);
	reinit_completion(&hdev->pm_barrier_done);
	queue_work(hdev->req_workqueue, &hdev->pm_barrier);

	timeout = wait_for_completion_timeout(&hdev->pm_barrier_done, timeout);
	if (!timeout)
		cancel_work(&hdev->pm_barrier);

	return timeout;
}

static int bt_host_prepare(struct device *dev)
{
	struct hci_dev *hdev = to_hci_dev(dev);
	unsigned long timeout = msecs_to_jiffies(BT_HOST_PREPARE_TIMEOUT_MS);

	/* The initial driver setup (e.g. a firmware download) runs from
	 * hdev->req_workqueue before the device is powered, so
	 * hci_suspend_dev() does not wait for it and the driver aborts it
	 * when it suspends. After the setup the device stays up until
	 * hdev->power_off closes it, unless user space takes it over first.
	 * Any other device is left alone.
	 */
	if (!hci_dev_test_flag(hdev, HCI_SETUP) &&
	    !delayed_work_pending(&hdev->power_off))
		return 0;

	/* User space is frozen and probing is blocked here, so wait for
	 * the work queued so far.
	 *
	 * The wait is bounded: kernel threads may be frozen already and a
	 * setup can depend on them (e.g. a firmware read from a file system
	 * that completes reads on a freezable workqueue), or a controller
	 * may not respond. Then go on as without the wait.
	 */
	timeout = bt_host_flush_req(hdev, timeout);

	/* Run a pending automatic power off now, while the driver can
	 * still talk to the controller, and wait for it or for one that
	 * has just started.
	 */
	if (timeout) {
		if (delayed_work_pending(&hdev->power_off))
			mod_delayed_work(hdev->req_workqueue,
					 &hdev->power_off, 0);
		timeout = bt_host_flush_req(hdev, timeout);
	}

	if (!timeout)
		bt_dev_warn(hdev, "still busy after %d ms, suspending anyway",
			    BT_HOST_PREPARE_TIMEOUT_MS);

	/* Not a positive value: the hci device does not use
	 * direct-complete, its rfkill child has system sleep callbacks.
	 */
	return 0;
}

static const struct dev_pm_ops bt_host_pm_ops = {
	.prepare = pm_sleep_ptr(bt_host_prepare),
};

static const struct device_type bt_host = {
	.name    = "host",
	.release = bt_host_release,
	.groups = bt_host_groups,
	.pm = pm_sleep_ptr(&bt_host_pm_ops),
};

void hci_init_sysfs(struct hci_dev *hdev)
{
	struct device *dev = &hdev->dev;

	dev->type = &bt_host;
	dev->class = &bt_class;

	INIT_WORK(&hdev->pm_barrier, bt_host_pm_barrier);
	init_completion(&hdev->pm_barrier_done);

	__module_get(THIS_MODULE);
	device_initialize(dev);
}

int __init bt_sysfs_init(void)
{
	return class_register(&bt_class);
}

void bt_sysfs_cleanup(void)
{
	class_unregister(&bt_class);
}
