// SPDX-License-Identifier: GPL-2.0
/*
 * BlueZ - Bluetooth protocol stack for Linux
 *
 * Periodic advertising sockets: a socket is the periodic advertising train
 * which its controller sends.
 */

#include <linux/module.h>

#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>
#include <net/bluetooth/mgmt.h>
#include <net/bluetooth/pa.h>

#define PA_CONN_TIMEOUT	(HZ * 20)

static const struct proto_ops pa_sock_ops;

static struct bt_sock_list pa_sk_list = {
	.lock = __RW_LOCK_UNLOCKED(pa_sk_list.lock)
};

struct pa_pinfo {
	struct bt_sock		bt;
	bdaddr_t		src;
	__u8			src_type;
	__u8			sid;
	struct bt_pa_params	params;
	__u8			adv_data[HCI_MAX_EXT_AD_LENGTH];
	__u8			adv_data_len;

	/* The controller of the train, set under hdev->lock with the train
	 * and kept until release(), also if the start then fails.
	 * pa_train_sk() reads it with the lock of another controller held.
	 */
	struct hci_dev		*hdev;

	/* Under hdev->lock: the socket has the train of hdev, from connect()
	 * until the train ends, and the advertising set of the train once
	 * its start has added it.
	 */
	bool			train;
	bool			has_set;
};

#define pa_pi(sk) ((struct pa_pinfo *)sk)

/* The socket which has the train of a controller, with hdev->lock held */
static struct sock *pa_train_sk(struct hci_dev *hdev)
{
	struct sock *sk;

	read_lock(&pa_sk_list.lock);

	sk_for_each(sk, &pa_sk_list.head) {
		if (READ_ONCE(pa_pi(sk)->hdev) == hdev && pa_pi(sk)->train)
			break;
	}

	read_unlock(&pa_sk_list.lock);

	return sk;
}

/* The controller has no train anymore, with hdev->lock held: the next one
 * may start.
 */
static void pa_train_free(struct hci_dev *hdev, bool has_set)
{
	if (has_set)
		hci_remove_adv_instance(hdev, PA_INSTANCE);

	hci_dev_clear_flag(hdev, HCI_LE_PA_TRAIN);
	hci_dev_clear_flag(hdev, HCI_LE_PA_TRAIN_LOST);
}

/* The removal of the set of the train has ended with @err, with hdev->lock
 * held. A set which it has left enabled stays, and with it the train, as when
 * the removal cannot be queued: the next suspend, power off or Set Low Energy
 * off removes it. After a reset the controller has no set to leave enabled.
 */
static void pa_train_removed(struct hci_dev *hdev, int err)
{
	struct adv_info *adv = hci_find_adv_instance(hdev, PA_INSTANCE);

	if (err && adv && (adv->enabled || adv->periodic_enabled) &&
	    !hci_dev_test_flag(hdev, HCI_LE_PA_TRAIN_LOST))
		return;

	pa_train_free(hdev, true);
}

/* The abort of a CIS which is still being created cancels the command which
 * is pending, whichever it is: the command has failed then, while -ECANCELED
 * is what the completion of an entry gets which has not run.
 */
static int pa_cmd_err(int err)
{
	return err == -ECANCELED ? -ECONNABORTED : err;
}

static int pa_stop_sync(struct hci_dev *hdev, void *data)
{
	struct adv_info *adv = NULL;
	int err;

	/* The train may have ended while this waited for hci_req_sync_lock(),
	 * at a suspend, a power off or the close of the controller: the set is
	 * gone then, and the instance may be one of MGMT.
	 */
	hci_dev_lock(hdev);
	if (hci_dev_test_flag(hdev, HCI_LE_PA_TRAIN))
		adv = hci_find_adv_instance(hdev, PA_INSTANCE);
	hci_dev_unlock(hdev);

	if (!adv)
		return 0;

	/* The controller refuses to remove an advertising set which has
	 * periodic advertising enabled, so that goes first.
	 */
	err = hci_disable_per_advertising_sync(hdev, PA_INSTANCE);
	if (!err)
		err = hci_remove_ext_adv_instance_sync(hdev, PA_INSTANCE,
						       NULL);

	return pa_cmd_err(err);
}

static void pa_stop_complete(struct hci_dev *hdev, void *data, int err)
{
	/* Dequeued by pa_train_end(), which ends the train itself, or the
	 * controller is unregistered, and its close ends the train.
	 */
	if (err == -ECANCELED)
		return;

	hci_dev_lock(hdev);

	/* pa_train_end() has ended the train while this removal waited for
	 * hci_req_sync_lock(), and the train of a new socket or an instance
	 * of MGMT may be there now.
	 */
	if (!hci_dev_test_flag(hdev, HCI_LE_PA_TRAIN) || pa_train_sk(hdev))
		goto unlock;

	pa_train_removed(hdev, err);

unlock:
	hci_dev_unlock(hdev);
}

/* The train of a socket ends, with hdev->lock held. Its advertising set is
 * removed if it has one, behind what is queued already, and the next train
 * may start after that.
 */
static void pa_train_stop(struct sock *sk)
{
	struct pa_pinfo *pi = pa_pi(sk);
	struct hci_dev *hdev = pi->hdev;
	bool has_set = pi->has_set;

	pi->train = false;
	pi->has_set = false;

	if (!has_set) {
		pa_train_free(hdev, false);
		return;
	}

	/* A controller which is down: pa_train_drop() has forgotten the set
	 * already. If the removal cannot be queued otherwise, the set stays
	 * and with it the train, until suspend, power off, Set Low Energy off,
	 * a reset or the close of the controller ends it.
	 */
	if (hci_cmd_sync_queue(hdev, pa_stop_sync, NULL,
			       pa_stop_complete) == -ENETDOWN)
		pa_train_free(hdev, true);
}

/* The train of a socket has ended: the socket gets the error */
static void pa_sock_ended(struct sock *sk, int err)
{
	lock_sock(sk);

	WRITE_ONCE(sk->sk_err, err);
	/* poll() and SO_ERROR do not take the lock: the error is there before
	 * the end is seen.
	 */
	smp_wmb();
	sk->sk_state = BT_CLOSED;

	sk->sk_state_change(sk);
	sk_error_report(sk);
	release_sock(sk);
}

/* End the train of a controller, with hci_req_sync_lock() held: from the
 * cmd_sync queue or where the controller is suspended or closed, which
 * cannot wait for what is queued. The socket gets the error of @reason.
 * With @remove the advertising set of the train is removed from the
 * controller, otherwise only forgotten.
 *
 * What is queued for the train does nothing once it runs: the start, the
 * data of the socket and the removal of the set, which is dequeued here.
 */
static void pa_train_end(struct hci_dev *hdev, u8 reason, bool remove)
{
	struct sock *sk;
	bool has_set;
	int err = 0;

	hci_dev_lock(hdev);

	if (!hci_dev_test_flag(hdev, HCI_LE_PA_TRAIN)) {
		hci_dev_unlock(hdev);
		return;
	}

	/* The removal of the set of a train whose socket was closed. The
	 * cmd_sync work takes an entry off the queue before it waits for
	 * hci_req_sync_lock(), so the set is looked up instead: it stays
	 * until it is removed, and that removal does nothing once it runs.
	 */
	hci_cmd_sync_dequeue(hdev, pa_stop_sync, NULL, NULL);
	has_set = !!hci_find_adv_instance(hdev, PA_INSTANCE);

	sk = pa_train_sk(hdev);
	if (sk) {
		bt_dev_dbg(hdev, "sk %p reason 0x%2.2x", sk, reason);

		pa_pi(sk)->train = false;
		pa_pi(sk)->has_set = false;
		pa_sock_ended(sk, bt_to_errno(reason));
	}

	hci_dev_unlock(hdev);

	if (has_set && remove)
		err = pa_stop_sync(hdev, NULL);

	hci_dev_lock(hdev);
	pa_train_removed(hdev, err);
	hci_dev_unlock(hdev);
}

/* Suspend, power off and Set Low Energy off */
void pa_train_end_sync(struct hci_dev *hdev, u8 reason)
{
	pa_train_end(hdev, reason, true);
}

/* The advertising set of @instance could not be enabled again after a pause,
 * with hci_req_sync_lock() held. If it is the set of the train, the train
 * ends, also one whose socket was closed while the set was being enabled;
 * the set of a train whose start has not run yet is not.
 *
 * With @enabled the controller may have enabled the set all the same, as
 * the command was cancelled or has timed out: the set of the train counts
 * as enabled then, so that its removal disables it. Another instance is
 * left as it is: on a controller with one advertising set it shares handle
 * 0x00 with Set Advertising, which is enabled again after it. Nor is a set
 * which the controller has lost in a reset meanwhile.
 */
bool pa_train_end_set(struct hci_dev *hdev, u8 instance, bool enabled)
{
	struct adv_info *adv;
	struct sock *sk;
	bool has_set;

	hci_dev_lock(hdev);
	sk = pa_train_sk(hdev);
	has_set = instance == PA_INSTANCE &&
		  hci_dev_test_flag(hdev, HCI_LE_PA_TRAIN) &&
		  (!sk || pa_pi(sk)->has_set);
	adv = has_set ? hci_find_adv_instance(hdev, instance) : NULL;
	if (adv && enabled && !hci_dev_test_flag(hdev, HCI_LE_PA_TRAIN_LOST)) {
		adv->enabled = true;
		hci_dev_set_flag(hdev, HCI_LE_ADV);
	}
	hci_dev_unlock(hdev);

	if (has_set)
		pa_train_end(hdev, HCI_ERROR_LOCAL_HOST_TERM, true);

	return has_set;
}

/* The controller is closed without power off before: the set is gone with the
 * reset, which may follow only when it is opened again.
 */
void pa_train_drop(struct hci_dev *hdev)
{
	pa_train_end(hdev, HCI_ERROR_LOCAL_HOST_TERM, false);
}

/* A reset of the controller has completed, with hdev->lock held: at the end
 * of the device under test mode, from a raw HCI socket or from the driver.
 * The set of the train is gone, so nothing is left to disable. The train ends
 * as with close(): the removal of the set, which the controller refuses,
 * frees it. Without a socket, that may have run and failed already, and is
 * queued again. HCI_LE_PA_TRAIN_LOST tells an enable command which was
 * pending and fails after the reset that the set is not enabled. One which has
 * failed just before may have set HCI_LE_ADV again.
 */
void pa_train_reset(struct hci_dev *hdev)
{
	struct adv_info *adv;
	struct sock *sk;

	if (!hci_dev_test_flag(hdev, HCI_LE_PA_TRAIN))
		return;

	hci_dev_set_flag(hdev, HCI_LE_PA_TRAIN_LOST);
	hci_dev_clear_flag(hdev, HCI_LE_ADV);

	adv = hci_find_adv_instance(hdev, PA_INSTANCE);
	if (adv) {
		adv->enabled = false;
		adv->periodic_enabled = false;
	}

	sk = pa_train_sk(hdev);
	if (sk) {
		pa_train_stop(sk);
		pa_sock_ended(sk, bt_to_errno(HCI_ERROR_LOCAL_HOST_TERM));
	} else {
		hci_cmd_sync_queue_once(hdev, pa_stop_sync, NULL,
					pa_stop_complete);
	}
}

/* The controller has terminated the advertising set of @instance by itself,
 * with hdev->lock held. If that is the set of the train, its periodic
 * advertising goes on. So the train ends as with close(), and the removal of
 * the set disables it. Without a socket, that is queued or was tried already.
 */
bool pa_train_terminated(struct hci_dev *hdev, u8 instance)
{
	struct sock *sk;

	if (instance != PA_INSTANCE || !hci_dev_test_flag(hdev, HCI_LE_PA_TRAIN))
		return false;

	hci_dev_clear_flag(hdev, HCI_LE_ADV);

	sk = pa_train_sk(hdev);
	if (sk) {
		pa_train_stop(sk);
		pa_sock_ended(sk, bt_to_errno(HCI_ERROR_LOCAL_HOST_TERM));
	}

	return true;
}

/* Whether the train still has its socket: not after close() or a reset, which
 * may end it while its start runs.
 */
bool pa_train_has_sock(struct hci_dev *hdev)
{
	bool has_sock;

	hci_dev_lock(hdev);
	has_sock = !!pa_train_sk(hdev);
	hci_dev_unlock(hdev);

	return has_sock;
}

/* Whether the advertising set of @instance is left as it is, with
 * hci_req_sync_lock() held. Once the train has its set, whichever path
 * asks: no other instance is set up, gets data or is enabled, and the set
 * of the train is neither set up again while the train runs nor enabled
 * while the advertising is paused.
 *
 * The set of a train which has no socket anymore is only removed: after
 * close() until its removal has run, and for as long as the controller
 * refuses the removal. Nothing sets it up, gives it data or enables it
 * again then, as the resume after a pause would.
 */
bool pa_train_keeps(struct hci_dev *hdev, u8 instance, enum pa_adv_op op)
{
	struct adv_info *adv = NULL;
	bool keeps = false;

	hci_dev_lock(hdev);

	if (hci_dev_test_flag(hdev, HCI_LE_PA_TRAIN))
		adv = hci_find_adv_instance(hdev, PA_INSTANCE);

	if (!adv)
		goto unlock;

	if (instance != PA_INSTANCE || !pa_train_sk(hdev))
		keeps = true;
	else if (op == PA_ADV_SETUP)
		keeps = adv->periodic_enabled;
	else if (op == PA_ADV_ENABLE)
		keeps = hdev->advertising_paused;

unlock:
	hci_dev_unlock(hdev);

	return keeps;
}

/* A connection for which the controller advertises: a BIS of a BIG which it
 * sends, in any state, as a BIG takes its advertising set when it is set up,
 * not when it is bound, or an LE connection which is attempted as peripheral,
 * with directed advertising. Its timeout disables all sets, also after Set
 * Low Energy off, which clears HCI_LE_ADV while the attempt goes on.
 */
static bool pa_conn_advertises(struct hci_dev *hdev)
{
	struct hci_conn *c;
	bool found = false;

	rcu_read_lock();

	list_for_each_entry_rcu(c, &hdev->conn_hash.list, list) {
		if ((c->type == BIS_LINK && c->role == HCI_ROLE_MASTER) ||
		    (c->type == LE_LINK && c->role == HCI_ROLE_SLAVE &&
		     c->state == BT_CONNECT)) {
			found = true;
			break;
		}
	}

	rcu_read_unlock();

	return found;
}

/* Nothing else advertises on the controller, with hdev->lock held: no
 * Set Advertising, advertising instance, mesh transmission, BIG or directed
 * advertising, and no advertising which is paused, as for Set Advertising.
 * Neither does a train start once the suspend has ended the one before: it
 * would run through the suspend.
 */
static int pa_adv_check(struct hci_dev *hdev)
{
	if (!hci_dev_test_flag(hdev, HCI_LE_ENABLED))
		return -EOPNOTSUPP;

	if (hci_dev_test_flag(hdev, HCI_ADVERTISING) ||
	    hdev->adv_instance_cnt || !list_empty(&hdev->mesh_pending) ||
	    pa_conn_advertises(hdev) || hdev->advertising_paused ||
	    hdev->suspended)
		return -EBUSY;

	return 0;
}

static int pa_start_sync(struct hci_dev *hdev, void *data)
{
	struct sock *sk = data;
	struct pa_pinfo *pi = pa_pi(sk);
	struct hci_cp_le_set_per_adv_params_v2 cp = {};
	struct bt_pa_params params;
	struct adv_info *adv;
	int err;

	hci_dev_lock(hdev);

	/* The socket was closed or the train was ended meanwhile */
	if (!pi->train) {
		hci_dev_unlock(hdev);
		return -ECANCELED;
	}

	/* What was queued before connect() has run by now */
	err = pa_adv_check(hdev);
	if (err) {
		hci_dev_unlock(hdev);
		return err;
	}

	adv = hci_add_per_instance(hdev, PA_INSTANCE, pi->sid,
				   MGMT_ADV_FLAG_SEC_1M, 0, NULL,
				   hdev->le_adv_min_interval,
				   hdev->le_adv_max_interval);
	if (IS_ERR(adv)) {
		hci_dev_unlock(hdev);
		return PTR_ERR(adv);
	}

	adv->pending = false;
	hci_set_adv_instance_data(hdev, PA_INSTANCE, pi->adv_data_len,
				  pi->adv_data, 0, NULL);

	/* Written even if there is none: with one set, the set is the one of
	 * Set Advertising too, which leaves its data in it. Its scan response
	 * data stays: a set which is not scannable may hold it, and does not
	 * send it.
	 */
	adv->adv_data_changed = true;
	pi->has_set = true;

	/* Not changed anymore once connect() was called */
	params = pi->params;

	hci_dev_unlock(hdev);

	cp.min_interval = cpu_to_le16(params.min_interval);
	cp.max_interval = cpu_to_le16(params.max_interval);
	cp.num_subevents = params.num_subevents;
	cp.subevent_interval = params.subevent_interval;
	cp.response_slot_delay = params.response_slot_delay;
	cp.response_slot_spacing = params.response_slot_spacing;
	cp.num_response_slots = params.num_response_slots;

	return pa_cmd_err(hci_start_pa_train_sync(hdev, PA_INSTANCE, &cp));
}

static void pa_start_complete(struct hci_dev *hdev, void *data, int err)
{
	struct sock *sk = data;

	bt_dev_dbg(hdev, "sk %p err %d", sk, err);

	/* Closed or ended meanwhile, or the controller is unregistered */
	if (err == -ECANCELED)
		goto put;

	hci_dev_lock(hdev);

	if (!pa_pi(sk)->train)
		goto unlock;

	if (err) {
		/* An HCI status or an error */
		pa_train_stop(sk);
		pa_sock_ended(sk, err > 0 ? bt_to_errno(err) : -err);
		goto unlock;
	}

	lock_sock(sk);
	sk->sk_state = BT_CONNECTED;
	sk->sk_state_change(sk);
	release_sock(sk);

unlock:
	hci_dev_unlock(hdev);
put:
	sock_put(sk);
}

/* An event of the train on the advertising set handle, for its socket */
void pa_recv(struct hci_dev *hdev, u8 handle, u8 type, const void *data,
	     u16 len)
{
	struct adv_info *adv;
	struct sk_buff *skb;
	struct sock *sk;

	hci_dev_lock(hdev);

	/* Only a train with subevents has events: recvmsg() of another one
	 * would never return the message. Neither has a train which is being
	 * started: the controller may ask for subevent data before connect()
	 * has succeeded, while recvmsg() still fails, and the start may fail
	 * after that. The socket is connected with hdev->lock held.
	 */
	sk = pa_train_sk(hdev);
	if (!sk || !pa_pi(sk)->has_set || !pa_pi(sk)->params.num_subevents ||
	    sk->sk_state != BT_CONNECTED)
		goto unlock;

	adv = hci_find_adv_instance(hdev, PA_INSTANCE);
	if (!adv || adv->handle != handle)
		goto unlock;

	skb = bt_skb_alloc(sizeof(type) + len, GFP_KERNEL);
	if (!skb)
		goto unlock;

	skb_put_u8(skb, type);
	skb_put_data(skb, data, len);

	/* Dropped if the socket does not read its messages */
	if (sock_queue_rcv_skb(sk, skb))
		kfree_skb(skb);

unlock:
	hci_dev_unlock(hdev);
}

static int pa_start(struct sock *sk, struct hci_dev *hdev)
{
	struct pa_pinfo *pi = pa_pi(sk);
	int err;

	hci_dev_lock(hdev);

	if (!hdev_is_powered(hdev)) {
		err = -ENETDOWN;
		goto unlock;
	}

	if (!ext_adv_capable(hdev) || !per_adv_capable(hdev) ||
	    (pi->params.num_subevents && !pawr_adv_capable(hdev))) {
		err = -EOPNOTSUPP;
		goto unlock;
	}

	/* One train on a controller, and nothing else which advertises */
	if (hci_dev_test_flag(hdev, HCI_LE_PA_TRAIN)) {
		err = -EBUSY;
		goto unlock;
	}

	err = pa_adv_check(hdev);
	if (err)
		goto unlock;

	/* Set Advertising is on only once it has run, and Set Low Energy
	 * off ends what advertises. The train does not wait behind them: its
	 * start would fail, or the train would end at once.
	 */
	if (mgmt_adv_pending(hdev)) {
		err = -EBUSY;
		goto unlock;
	}

	/* The set of the train is added once the start runs, after what
	 * was queued before.
	 */
	sock_hold(sk);
	err = hci_cmd_sync_queue(hdev, pa_start_sync, sk, pa_start_complete);
	if (err) {
		sock_put(sk);
		goto unlock;
	}

	/* The controller has a train from here on. The socket keeps the
	 * reference of connect() to the controller.
	 */
	hci_dev_set_flag(hdev, HCI_LE_PA_TRAIN);
	WRITE_ONCE(pi->hdev, hdev);
	pi->train = true;

unlock:
	hci_dev_unlock(hdev);
	return err;
}

/* connect() waits for the start of the train, with the lock of the socket
 * held. As bt_sock_wait_state(), which would wait for its whole timeout if
 * another thread has read the error of a start which has failed: the state
 * of the socket tells here, also if the start has failed before the wait.
 */
static int pa_sock_wait_started(struct sock *sk, long timeo)
{
	DECLARE_WAITQUEUE(wait, current);
	int err = 0;

	add_wait_queue(sk_sleep(sk), &wait);
	set_current_state(TASK_INTERRUPTIBLE);

	while (sk->sk_state != BT_CONNECTED) {
		if (sk->sk_state == BT_CLOSED) {
			err = sock_error(sk) ? : -ECONNABORTED;
			break;
		}

		if (!timeo) {
			err = -EINPROGRESS;
			break;
		}

		/* Not restarted: the socket is not bound anymore, and the
		 * train starts all the same.
		 */
		if (signal_pending(current)) {
			err = -EINTR;
			break;
		}

		release_sock(sk);
		timeo = schedule_timeout(timeo);
		lock_sock(sk);
		set_current_state(TASK_INTERRUPTIBLE);
	}

	__set_current_state(TASK_RUNNING);
	remove_wait_queue(sk_sleep(sk), &wait);

	return err;
}

static int pa_sock_connect(struct socket *sock, struct sockaddr_unsized *addr,
			   int alen, int flags)
{
	struct sockaddr_pa *sa = (struct sockaddr_pa *)addr;
	struct sock *sk = sock->sk;
	struct hci_dev *hdev;
	int err;

	if (alen < sizeof(*sa) || addr->sa_family != AF_BLUETOOTH)
		return -EINVAL;

	if (!bdaddr_type_is_le(sa->pa_bdaddr_type) || sa->pa_sid > 0x0f)
		return -EINVAL;

	/* The synchronization to the train of a remote device is not
	 * supported.
	 */
	if (bacmp(&sa->pa_bdaddr, BDADDR_ANY))
		return -EOPNOTSUPP;

	/* A train has the advertising of the controller for itself, which
	 * MGMT allows only to a trusted socket.
	 */
	if (!capable(CAP_NET_ADMIN))
		return -EPERM;

	lock_sock(sk);

	if (sk->sk_state != BT_BOUND) {
		err = -EBADFD;
		goto done;
	}

	hdev = hci_get_route(BDADDR_ANY, &pa_pi(sk)->src, pa_pi(sk)->src_type);
	if (!hdev) {
		err = -EHOSTUNREACH;
		goto done;
	}

	sk->sk_state = BT_CONNECT;

	/* hdev->lock is taken before the lock of a socket */
	release_sock(sk);

	err = pa_start(sk, hdev);

	lock_sock(sk);

	if (err) {
		sk->sk_state = BT_BOUND;
		release_sock(sk);

		/* The last reference releases the controller, which takes
		 * hdev->lock.
		 */
		hci_dev_put(hdev);
		return err;
	}

	err = pa_sock_wait_started(sk, sock_sndtimeo(sk, flags & O_NONBLOCK));

done:
	release_sock(sk);
	return err;
}

static int pa_sock_bind(struct socket *sock, struct sockaddr_unsized *addr,
			int addr_len)
{
	struct sockaddr_pa *sa = (struct sockaddr_pa *)addr;
	struct sock *sk = sock->sk;
	int err = 0;

	if (!addr || addr_len < sizeof(*sa) || addr->sa_family != AF_BLUETOOTH)
		return -EINVAL;

	if (!bdaddr_type_is_le(sa->pa_bdaddr_type) || sa->pa_sid > 0x0f)
		return -EINVAL;

	lock_sock(sk);

	if (sk->sk_state != BT_OPEN) {
		err = -EBADFD;
		goto done;
	}

	bacpy(&pa_pi(sk)->src, &sa->pa_bdaddr);
	pa_pi(sk)->src_type = sa->pa_bdaddr_type;
	pa_pi(sk)->sid = sa->pa_sid;
	sk->sk_state = BT_BOUND;

done:
	release_sock(sk);
	return err;
}

/* Advertising data as MGMT takes it: each field within the data */
static bool pa_adv_data_valid(const u8 *data, u8 len)
{
	u8 i;

	for (i = 0; i < len; i += data[i] + 1) {
		if (data[i] >= len - i)
			return false;
	}

	return true;
}

static bool pa_params_valid(const struct bt_pa_params *params)
{
	if (params->version != BT_PA_PARAMS_VERSION_1 || params->reserved ||
	    params->min_interval < 0x0006 ||
	    params->min_interval > params->max_interval)
		return false;

	/* Without subevents the fields of the subevents are 0. A train has up
	 * to 128 subevents, and the controller checks the other fields.
	 */
	if (!params->num_subevents)
		return !params->subevent_interval &&
		       !params->response_slot_delay &&
		       !params->response_slot_spacing &&
		       !params->num_response_slots;

	return params->num_subevents <= 0x80;
}

static int pa_sock_setsockopt(struct socket *sock, int level, int optname,
			      sockptr_t optval, unsigned int optlen)
{
	u8 adv_data[HCI_MAX_EXT_AD_LENGTH];
	struct sock *sk = sock->sk;
	struct bt_pa_params params;
	int err = 0;

	if (level != SOL_BLUETOOTH)
		return -ENOPROTOOPT;

	lock_sock(sk);

	/* The train is started with what was set before connect() */
	if (sk->sk_state != BT_OPEN && sk->sk_state != BT_BOUND) {
		err = -EBADFD;
		goto done;
	}

	switch (optname) {
	case BT_PA_PARAMS:
		/* Longer for fields added later, which are 0 then */
		if (optlen < sizeof(params) || optlen > PAGE_SIZE) {
			err = -EINVAL;
			break;
		}

		err = copy_struct_from_sockptr(&params, sizeof(params),
					       optval, optlen);
		if (err)
			break;

		if (!pa_params_valid(&params)) {
			err = -EINVAL;
			break;
		}

		pa_pi(sk)->params = params;
		break;

	case BT_PA_ADV_DATA:
		if (optlen > sizeof(adv_data)) {
			err = -EINVAL;
			break;
		}

		if (copy_from_sockptr(adv_data, optval, optlen)) {
			err = -EFAULT;
			break;
		}

		if (!pa_adv_data_valid(adv_data, optlen)) {
			err = -EINVAL;
			break;
		}

		memcpy(pa_pi(sk)->adv_data, adv_data, optlen);
		pa_pi(sk)->adv_data_len = optlen;
		break;

	default:
		err = -ENOPROTOOPT;
		break;
	}

done:
	release_sock(sk);
	return err;
}

/* A message of the socket was sent to the controller, or dropped: the next
 * one may be queued.
 */
static void pa_send_destroy(struct hci_dev *hdev, void *data, int err)
{
	struct sk_buff *skb = data;

	clear_bit(BT_SK_SUSPEND, &bt_sk(skb->sk)->flags);

	/* Wakes up the sender */
	if (err)
		kfree_skb(skb);
	else
		consume_skb(skb);
}

/* The train the message was sent to may have ended meanwhile, with hdev->lock
 * held. The socket stays as long as its message.
 */
static bool pa_train_runs(struct sk_buff *skb)
{
	struct pa_pinfo *pi = pa_pi(skb->sk);

	return pi->train && pi->has_set;
}

static int pa_data_sync(struct hci_dev *hdev, void *data)
{
	struct sk_buff *skb = data;
	struct adv_info *adv = NULL;

	hci_dev_lock(hdev);

	if (pa_train_runs(skb))
		adv = hci_find_adv_instance(hdev, PA_INSTANCE);

	if (adv) {
		memcpy(adv->per_adv_data, skb->data, skb->len);
		adv->per_adv_data_len = skb->len;
	}

	hci_dev_unlock(hdev);

	if (!adv)
		return 0;

	return hci_set_per_adv_data_sync(hdev, PA_INSTANCE);
}

static int pa_subevent_data_sync(struct hci_dev *hdev, void *data)
{
	struct sk_buff *skb = data;
	bool runs;

	hci_dev_lock(hdev);
	runs = pa_train_runs(skb);
	hci_dev_unlock(hdev);

	if (!runs)
		return 0;

	return hci_set_per_adv_subevent_data_sync(hdev, PA_INSTANCE,
						  skb->data[0], skb->data + 1,
						  skb->len - 1);
}

/* The data of subevents, as LE Set Periodic Advertising Subevent Data takes
 * it after its handle: their number, 1 to 15, and for each of them a struct
 * hci_le_per_adv_subevent_data. The controller is the one to know which
 * subevents it has asked for.
 */
static bool pa_subevent_data_valid(const struct bt_pa_params *params,
				   const u8 *data, size_t len)
{
	const struct hci_le_per_adv_subevent_data *sub;
	u8 num;

	if (!len)
		return false;

	num = *data++;
	len--;

	if (!num || num > 0x0f)
		return false;

	while (num--) {
		sub = (const void *)data;

		if (len < sizeof(*sub) || len - sizeof(*sub) < sub->data_len)
			return false;

		/* Without response slots the first one says nothing */
		if (sub->subevent >= params->num_subevents ||
		    (sub->response_slot_count &&
		     sub->response_slot_start + sub->response_slot_count >
		     params->num_response_slots))
			return false;

		data += sizeof(*sub) + sub->data_len;
		len -= sizeof(*sub) + sub->data_len;
	}

	return !len;
}

/* A message is the periodic advertising data of the train from now on, or
 * the data of subevents if the train has subevents.
 *
 * One message of a socket at a time is queued for the controller: the next
 * one waits until the command of this one was sent. It fails with -EAGAIN
 * on a socket which does not block, or after the send timeout.
 *
 * A message which is still queued when the train ends is dropped, also if
 * close() ends the train: close() does not wait for it.
 */
static int pa_sock_sendmsg(struct socket *sock, struct msghdr *msg,
			   size_t len)
{
	struct sock *sk = sock->sk;
	struct pa_pinfo *pi = pa_pi(sk);
	hci_cmd_sync_work_func_t func;
	struct hci_dev *hdev;
	struct sk_buff *skb;
	u8 num_subevents = 0;
	size_t max;
	int err;

	if (msg->msg_flags & MSG_OOB)
		return -EOPNOTSUPP;

	lock_sock(sk);

	/* The start of the train sets its data, so not before that. The
	 * parameters are not changed anymore then. After the end of the train
	 * its reason is given once.
	 */
	if (sk->sk_state != BT_CONNECTED) {
		err = sock_error(sk) ? : -ENOTCONN;
	} else {
		num_subevents = pi->params.num_subevents;
		if (num_subevents)
			max = 1 + HCI_MAX_PER_ADV_SUBEVENT_DATA_LEN;
		else
			max = HCI_MAX_PER_AD_LENGTH;

		if (len > max)
			err = -EMSGSIZE;
		else
			err = bt_sock_wait_ready(sk, msg->msg_flags);
	}

	/* The train may have ended during the wait, and its error may have
	 * been read by another thread.
	 */
	if (!err && sk->sk_state != BT_CONNECTED)
		err = -ENOTCONN;

	if (!err)
		set_bit(BT_SK_SUSPEND, &bt_sk(sk)->flags);

	release_sock(sk);

	if (err)
		return err;

	hdev = pi->hdev;

	skb = bt_skb_sendmsg(sk, msg, len, len, 0, 0);
	if (IS_ERR(skb)) {
		clear_bit(BT_SK_SUSPEND, &bt_sk(sk)->flags);
		sk->sk_write_space(sk);
		return PTR_ERR(skb);
	}

	if (num_subevents) {
		if (!pa_subevent_data_valid(&pi->params, skb->data, skb->len)) {
			pa_send_destroy(hdev, skb, -EINVAL);
			return -EINVAL;
		}

		func = pa_subevent_data_sync;
	} else {
		func = pa_data_sync;
	}

	hci_dev_lock(hdev);

	/* The train may have ended meanwhile */
	if (pi->train)
		err = hci_cmd_sync_queue(hdev, func, skb, pa_send_destroy);
	else
		err = sock_error(sk) ? : -ENOTCONN;

	hci_dev_unlock(hdev);

	if (err) {
		pa_send_destroy(hdev, skb, err);
		return err;
	}

	return len;
}

/* Only the controller of a train with subevents sends events to the socket.
 * The parameters do not change anymore once the train has started, and what
 * the socket has received stays readable after the end of the train.
 */
static int pa_sock_recvmsg(struct socket *sock, struct msghdr *msg,
			   size_t len, int flags)
{
	struct sock *sk = sock->sk;
	bool ended;
	int err = 0;

	lock_sock(sk);

	ended = sk->sk_state == BT_CLOSED;

	if (sk->sk_state != BT_CONNECTED && !ended)
		err = -ENOTCONN;
	else if (!pa_pi(sk)->params.num_subevents)
		err = -EOPNOTSUPP;

	release_sock(sk);

	if (err)
		return err;

	err = bt_sock_recvmsg(sock, msg, len, flags);

	/* No message comes anymore once the train has ended. A read which
	 * does not wait fails then as one which waits does, and is not to be
	 * tried again.
	 */
	if (err == -EAGAIN && ended)
		err = -ENOTCONN;

	return err;
}

static int pa_sock_release(struct socket *sock)
{
	struct sock *sk = sock->sk;
	struct hci_dev *hdev;

	if (!sk)
		return 0;

	hdev = pa_pi(sk)->hdev;
	if (hdev) {
		hci_dev_lock(hdev);

		/* The train ends with its socket */
		if (pa_pi(sk)->train)
			pa_train_stop(sk);

		hci_dev_unlock(hdev);
	}

	bt_sock_unlink(&pa_sk_list, sk);

	if (hdev)
		hci_dev_put(hdev);

	lock_sock(sk);
	sk->sk_state = BT_CLOSED;
	sock_orphan(sk);
	release_sock(sk);

	sock_put(sk);

	return 0;
}

static void pa_sock_destruct(struct sock *sk)
{
	skb_queue_purge(&sk->sk_receive_queue);
}

static struct proto pa_proto = {
	.name		= "PA",
	.owner		= THIS_MODULE,
	.obj_size	= sizeof(struct pa_pinfo)
};

static int pa_sock_create(struct net *net, struct socket *sock, int protocol,
			  int kern)
{
	struct sock *sk;

	sock->state = SS_UNCONNECTED;

	if (sock->type != SOCK_SEQPACKET)
		return -ESOCKTNOSUPPORT;

	/* A socket is of no use without it, see pa_sock_connect(), but makes
	 * the list longer in which the socket of a train is looked up.
	 */
	if (!kern && !capable(CAP_NET_ADMIN))
		return -EPERM;

	sock->ops = &pa_sock_ops;

	sk = bt_sock_alloc(net, sock, &pa_proto, protocol, GFP_ATOMIC, kern);
	if (!sk)
		return -ENOMEM;

	sk->sk_destruct = pa_sock_destruct;
	sk->sk_sndtimeo = PA_CONN_TIMEOUT;

	pa_pi(sk)->src_type = BDADDR_LE_PUBLIC;
	pa_pi(sk)->params.version = BT_PA_PARAMS_VERSION_1;
	pa_pi(sk)->params.min_interval = 0x0050;	/* 100 ms */
	pa_pi(sk)->params.max_interval = 0x0050;

	bt_sock_link(&pa_sk_list, sk);

	return 0;
}

static const struct proto_ops pa_sock_ops = {
	.family		= PF_BLUETOOTH,
	.owner		= THIS_MODULE,
	.release	= pa_sock_release,
	.bind		= pa_sock_bind,
	.connect	= pa_sock_connect,
	.listen		= sock_no_listen,
	.accept		= sock_no_accept,
	.getname	= sock_no_getname,
	.sendmsg	= pa_sock_sendmsg,
	.recvmsg	= pa_sock_recvmsg,
	.poll		= bt_sock_poll,
	.ioctl		= bt_sock_ioctl,
	.mmap		= sock_no_mmap,
	.socketpair	= sock_no_socketpair,
	.shutdown	= sock_no_shutdown,
	.setsockopt	= pa_sock_setsockopt,
};

static const struct net_proto_family pa_sock_family_ops = {
	.family	= PF_BLUETOOTH,
	.owner	= THIS_MODULE,
	.create	= pa_sock_create,
};

static bool inited;

bool pa_inited(void)
{
	return inited;
}

int pa_init(void)
{
	int err;

	BUILD_BUG_ON(sizeof(struct sockaddr_pa) > sizeof(struct sockaddr));

	if (inited)
		return -EALREADY;

	err = proto_register(&pa_proto, 0);
	if (err < 0)
		return err;

	err = bt_sock_register(BTPROTO_PA, &pa_sock_family_ops);
	if (err < 0) {
		BT_ERR("PA socket registration failed");
		proto_unregister(&pa_proto);
		return err;
	}

	BT_INFO("PA socket layer initialized");

	inited = true;

	return 0;
}

int pa_exit(void)
{
	if (!inited)
		return -EALREADY;

	bt_sock_unregister(BTPROTO_PA);

	proto_unregister(&pa_proto);

	inited = false;

	return 0;
}
