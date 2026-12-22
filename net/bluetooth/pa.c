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

/* The advertising instance of the train. A controller has one train and
 * nothing else which advertises while it has one, so this one is free.
 */
#define PA_INSTANCE	0x01

#define PA_CONN_TIMEOUT	(HZ * 20)

static const struct proto_ops pa_sock_ops;

struct pa_pinfo {
	struct bt_sock		bt;
	bdaddr_t		src;
	__u8			src_type;
	__u8			sid;
	struct bt_pa_params	params;
	__u8			adv_data[HCI_MAX_EXT_AD_LENGTH];
	__u8			adv_data_len;
	struct hci_dev		*hdev;	/* From connect() to release() */
	struct hci_conn		*hcon;	/* Under hdev->lock, holds a reference */
};

#define pa_pi(sk) ((struct pa_pinfo *)sk)

/* The controller has no train anymore: the next one may be started */
static void pa_train_free(struct hci_dev *hdev)
{
	hci_remove_adv_instance(hdev, PA_INSTANCE);
	hci_dev_clear_flag(hdev, HCI_LE_PA_TRAIN);
}

static void pa_stop_complete(struct hci_dev *hdev, void *data, int err)
{
	hci_dev_lock(hdev);
	pa_train_free(hdev);
	hci_dev_unlock(hdev);
}

static int pa_stop_sync(struct hci_dev *hdev, void *data)
{
	struct adv_info *adv;

	/* Power off and Set Low Energy off have removed the set already */
	hci_dev_lock(hdev);
	adv = hci_find_adv_instance(hdev, PA_INSTANCE);
	hci_dev_unlock(hdev);

	if (!adv)
		return 0;

	/* Disables the advertising set and its train before removing it */
	return hci_remove_ext_adv_instance_sync(hdev, PA_INSTANCE, NULL);
}

/* Stop a train which has lost its connection, with hdev->lock held */
static void pa_stop(struct hci_dev *hdev)
{
	/* A controller which is down has lost the train already */
	if (hci_cmd_sync_queue(hdev, pa_stop_sync, NULL, pa_stop_complete))
		pa_train_free(hdev);
}

static int pa_start_sync(struct hci_dev *hdev, void *data)
{
	struct hci_conn *hcon = data;
	struct bt_pa_params params;
	struct sock *sk;
	u8 sid;

	hci_dev_lock(hdev);

	/* The socket was closed or the train was ended meanwhile */
	sk = hci_conn_valid(hdev, hcon) ? hcon->pa_data : NULL;
	if (!sk) {
		hci_dev_unlock(hdev);
		return -ECANCELED;
	}

	/* Set Low Energy off ran before, after connect() had checked it */
	if (!hci_dev_test_flag(hdev, HCI_LE_ENABLED)) {
		hci_dev_unlock(hdev);
		return -EOPNOTSUPP;
	}

	/* Set Advertising was queued before the train was accepted */
	if (hci_dev_test_flag(hdev, HCI_ADVERTISING)) {
		hci_dev_unlock(hdev);
		return -EBUSY;
	}

	/* Not changed anymore once connect() was called */
	params = pa_pi(sk)->params;
	sid = pa_pi(sk)->sid;

	hci_dev_unlock(hdev);

	if (params.num_subevents) {
		struct hci_cp_le_set_per_adv_params_v2 cp = {
			.min_interval = cpu_to_le16(params.min_interval),
			.max_interval = cpu_to_le16(params.max_interval),
			.num_subevents = params.num_subevents,
			.subevent_interval = params.subevent_interval,
			.response_slot_delay = params.response_slot_delay,
			.response_slot_spacing = params.response_slot_spacing,
			.num_response_slots = params.num_response_slots,
		};

		return hci_start_pawr_sync(hdev, PA_INSTANCE, &cp);
	}

	return hci_start_per_adv_sync(hdev, PA_INSTANCE, sid, 0, NULL,
				      MGMT_ADV_FLAG_SEC_1M,
				      params.min_interval,
				      params.max_interval, 0);
}

static void pa_start_complete(struct hci_dev *hdev, void *data, int err)
{
	struct hci_conn *hcon = data;
	struct sock *sk;

	bt_dev_dbg(hdev, "hcon %p err %d", hcon, err);

	/* The connection was deleted while the start was queued. That
	 * cancels the entry with hdev->lock held, and whoever deleted the
	 * connection ends the train.
	 */
	if (err == -ECANCELED)
		goto put;

	hci_dev_lock(hdev);

	if (!hci_conn_valid(hdev, hcon))
		goto unlock;

	if (err) {
		/* Ends in pa_connect_cfm(), which undoes what was started */
		hci_conn_failed(hcon, bt_status(err));
		goto unlock;
	}

	/* The other protocols are not told: the train is not theirs */
	hcon->state = BT_CONNECTED;

	sk = hcon->pa_data;
	if (sk) {
		lock_sock(sk);
		sk->sk_state = BT_CONNECTED;
		sk->sk_state_change(sk);
		release_sock(sk);
	}

unlock:
	hci_dev_unlock(hdev);
put:
	hci_conn_put(hcon);
}

/* The train has lost its connection, with hdev->lock held: the socket gets
 * the error and what the controller still has of the train is removed.
 */
static void pa_conn_del(struct hci_conn *hcon, int err)
{
	struct sock *sk = hcon->pa_data;

	if (!sk)
		return;

	bt_dev_dbg(hcon->hdev, "hcon %p sk %p err %d", hcon, sk, err);

	hcon->pa_data = NULL;
	pa_pi(sk)->hcon = NULL;

	pa_stop(hcon->hdev);

	lock_sock(sk);
	sk->sk_state = BT_CLOSED;
	sk->sk_err = err;
	sk->sk_state_change(sk);
	sk_error_report(sk);
	release_sock(sk);

	hci_conn_put(hcon);
	sock_put(sk);
}

/* A train which could not be started, or was ended before it was */
static void pa_connect_cfm(struct hci_conn *hcon, __u8 status)
{
	if (status)
		pa_conn_del(hcon, bt_to_errno(status));
}

/* Power off, suspend and a controller which is removed end the train */
static void pa_disconn_cfm(struct hci_conn *hcon, __u8 reason)
{
	pa_conn_del(hcon, bt_to_errno(reason));
}

/* An event of the train on the advertising set handle, for its socket */
void pa_recv(struct hci_dev *hdev, u8 handle, u8 type, const void *data,
	     u16 len)
{
	struct hci_conn *hcon;
	struct adv_info *adv;
	struct sk_buff *skb;
	struct sock *sk;

	hci_dev_lock(hdev);

	if (!hci_dev_test_flag(hdev, HCI_LE_PA_TRAIN))
		goto unlock;

	adv = hci_find_adv_instance(hdev, PA_INSTANCE);
	if (!adv || adv->handle != handle)
		goto unlock;

	hcon = hci_conn_hash_lookup_role(hdev, PA_LINK, HCI_ROLE_MASTER,
					 BDADDR_ANY);
	sk = hcon ? hcon->pa_data : NULL;
	if (!sk)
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

/* Set Low Energy off ends the train of a controller. It forgets the
 * advertising instances and leaves their sets to the controller, so the
 * set of the train is removed here, before that.
 */
void pa_train_abort_sync(struct hci_dev *hdev)
{
	struct hci_conn *hcon;

	if (!hci_dev_test_flag(hdev, HCI_LE_PA_TRAIN))
		return;

	hci_dev_lock(hdev);

	hcon = hci_conn_hash_lookup_role(hdev, PA_LINK, HCI_ROLE_MASTER,
					 BDADDR_ANY);
	if (hcon)
		hci_conn_failed(hcon, HCI_ERROR_LOCAL_HOST_TERM);

	hci_dev_unlock(hdev);

	pa_stop_sync(hdev, NULL);
}

static struct hci_cb pa_cb = {
	.name		= "PA",
	.connect_cfm	= pa_connect_cfm,
	.disconn_cfm	= pa_disconn_cfm,
};

/* A BIS of a BIG which the controller sends, in any state: a BIG takes its
 * advertising set when it is set up, not when it is bound.
 */
static bool pa_has_big(struct hci_dev *hdev)
{
	struct hci_conn *c;
	bool found = false;

	rcu_read_lock();

	list_for_each_entry_rcu(c, &hdev->conn_hash.list, list) {
		if (c->type == BIS_LINK && c->role == HCI_ROLE_MASTER) {
			found = true;
			break;
		}
	}

	rcu_read_unlock();

	return found;
}

static int pa_start(struct sock *sk, struct hci_dev *hdev)
{
	struct pa_pinfo *pi = pa_pi(sk);
	struct hci_conn *hcon;
	struct adv_info *adv;
	int err;

	hci_dev_lock(hdev);

	if (!hdev_is_powered(hdev)) {
		err = -ENETDOWN;
		goto unlock;
	}

	if (!hci_dev_test_flag(hdev, HCI_LE_ENABLED) ||
	    !ext_adv_capable(hdev) || !per_adv_capable(hdev) ||
	    (pi->params.num_subevents && !pawr_adv_capable(hdev))) {
		err = -EOPNOTSUPP;
		goto unlock;
	}

	/* One train on a controller, and nothing else which advertises */
	if (hci_dev_test_flag(hdev, HCI_LE_PA_TRAIN) ||
	    hci_dev_test_flag(hdev, HCI_ADVERTISING) ||
	    hdev->adv_instance_cnt || pa_has_big(hdev)) {
		err = -EBUSY;
		goto unlock;
	}

	/* The connection ends with the controller, at power off, suspend or
	 * its removal, which is how the socket gets to know of it.
	 */
	hcon = hci_conn_add_unset(hdev, PA_LINK, BDADDR_ANY, 0,
				  HCI_ROLE_MASTER);
	if (IS_ERR(hcon)) {
		err = PTR_ERR(hcon);
		goto unlock;
	}

	/* Not the periodic advertising of a BIG */
	hcon->iso_qos.bcast.big = BT_ISO_QOS_BIG_UNSET;
	hcon->state = BT_CONNECT;

	adv = hci_add_per_instance(hdev, PA_INSTANCE, pi->sid,
				   MGMT_ADV_FLAG_SEC_1M, 0, NULL,
				   hdev->le_adv_min_interval,
				   hdev->le_adv_max_interval);
	if (IS_ERR(adv)) {
		err = PTR_ERR(adv);
		goto del;
	}

	adv->pending = false;
	hci_set_adv_instance_data(hdev, PA_INSTANCE, pi->adv_data_len,
				  pi->adv_data, 0, NULL);

	err = hci_cmd_sync_queue(hdev, pa_start_sync, hci_conn_get(hcon),
				 pa_start_complete);
	if (err) {
		hci_conn_put(hcon);
		hci_remove_adv_instance(hdev, PA_INSTANCE);
		goto del;
	}

	hci_dev_set_flag(hdev, HCI_LE_PA_TRAIN);

	sock_hold(sk);
	hcon->pa_data = sk;
	pi->hcon = hci_conn_get(hcon);

	hci_dev_unlock(hdev);

	return 0;

del:
	hci_conn_del(hcon);
unlock:
	hci_dev_unlock(hdev);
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

	/* The synchronization to the train of a remote device is not
	 * supported.
	 */
	if (bacmp(&sa->pa_bdaddr, BDADDR_ANY))
		return -EOPNOTSUPP;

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

	pa_pi(sk)->hdev = hdev;
	sk->sk_state = BT_CONNECT;

	/* hdev->lock is taken before the lock of a socket */
	release_sock(sk);

	err = pa_start(sk, hdev);

	lock_sock(sk);

	if (err) {
		sk->sk_state = BT_BOUND;
		pa_pi(sk)->hdev = NULL;
		hci_dev_put(hdev);
		goto done;
	}

	/* The start may have failed already */
	err = sock_error(sk);
	if (!err)
		err = bt_sock_wait_state(sk, BT_CONNECTED,
					 sock_sndtimeo(sk, flags & O_NONBLOCK));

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

static int pa_sock_setsockopt(struct socket *sock, int level, int optname,
			      sockptr_t optval, unsigned int optlen)
{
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
		if (optlen < sizeof(params)) {
			err = -EINVAL;
			break;
		}

		err = copy_struct_from_sockptr(&params, sizeof(params),
					       optval, optlen);
		if (err)
			break;

		if (params.version != BT_PA_PARAMS_VERSION_1 ||
		    params.min_interval < 0x0006 ||
		    params.min_interval > params.max_interval) {
			err = -EINVAL;
			break;
		}

		/* The controller checks the parameters of the subevents.
		 * Their number is checked here, as data for a subevent is
		 * checked against it.
		 */
		if (params.num_subevents > 0x80) {
			err = -EINVAL;
			break;
		}

		pa_pi(sk)->params = params;
		break;

	case BT_PA_ADV_DATA:
		if (optlen > sizeof(pa_pi(sk)->adv_data)) {
			err = -EINVAL;
			break;
		}

		if (copy_from_sockptr(pa_pi(sk)->adv_data, optval, optlen)) {
			err = -EFAULT;
			break;
		}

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

static void pa_send_destroy(struct hci_dev *hdev, void *data, int err)
{
	kfree_skb(data);
}

/* The data is that of the train the message was sent to: the removal of its
 * instance is queued after this.
 */
static int pa_data_sync(struct hci_dev *hdev, void *data)
{
	struct sk_buff *skb = data;
	struct adv_info *adv;

	hci_dev_lock(hdev);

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

		if (sub->subevent >= params->num_subevents ||
		    sub->response_slot_start + sub->response_slot_count >
		    params->num_response_slots)
			return false;

		data += sizeof(*sub) + sub->data_len;
		len -= sizeof(*sub) + sub->data_len;
	}

	return !len;
}

/* A message is the periodic advertising data of the train from now on, or
 * the data of subevents if the train has subevents.
 */
static int pa_sock_sendmsg(struct socket *sock, struct msghdr *msg,
			   size_t len)
{
	struct bt_pa_params *params = &pa_pi(sock->sk)->params;
	struct sock *sk = sock->sk;
	hci_cmd_sync_work_func_t func;
	struct hci_dev *hdev;
	struct sk_buff *skb;
	size_t max;
	int err;

	if (msg->msg_flags & MSG_OOB)
		return -EOPNOTSUPP;

	/* The start of the train sets its data, so not before that */
	lock_sock(sk);
	hdev = sk->sk_state == BT_CONNECTED ? pa_pi(sk)->hdev : NULL;
	release_sock(sk);

	if (!hdev)
		return -ENOTCONN;

	/* The parameters are not changed anymore once connect() was called */
	if (params->num_subevents) {
		func = pa_subevent_data_sync;
		max = 1 + HCI_MAX_PER_ADV_SUBEVENT_DATA_LEN;
	} else {
		func = pa_data_sync;
		max = HCI_MAX_PER_AD_LENGTH;
	}

	if (len > max)
		return -EMSGSIZE;

	/* Counted against the send buffer of the socket until its command
	 * was sent, which limits what a socket can queue.
	 */
	skb = bt_skb_sendmsg(sk, msg, len, len, 0, 0);
	if (IS_ERR(skb))
		return PTR_ERR(skb);

	if (params->num_subevents &&
	    !pa_subevent_data_valid(params, skb->data, skb->len)) {
		kfree_skb(skb);
		return -EINVAL;
	}

	hci_dev_lock(hdev);

	/* The train may have ended meanwhile */
	if (pa_pi(sk)->hcon)
		err = hci_cmd_sync_queue(hdev, func, skb, pa_send_destroy);
	else
		err = -ENOTCONN;

	hci_dev_unlock(hdev);

	if (err) {
		kfree_skb(skb);
		return err;
	}

	return len;
}

static int pa_sock_release(struct socket *sock)
{
	struct sock *sk = sock->sk;
	struct hci_dev *hdev;
	struct hci_conn *hcon;

	if (!sk)
		return 0;

	hdev = pa_pi(sk)->hdev;
	if (hdev) {
		hci_dev_lock(hdev);

		/* The train ends with its socket. Its connection is gone
		 * already if it ended while the sockets were switched off.
		 */
		hcon = pa_pi(sk)->hcon;
		if (hcon) {
			pa_pi(sk)->hcon = NULL;

			if (hci_conn_valid(hdev, hcon)) {
				hcon->pa_data = NULL;
				hci_conn_del(hcon);
			}

			hci_conn_put(hcon);
			pa_stop(hdev);
			sock_put(sk);
		}

		hci_dev_unlock(hdev);
		hci_dev_put(hdev);
	}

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
	.recvmsg	= bt_sock_recvmsg,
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

	hci_register_cb(&pa_cb);

	inited = true;

	return 0;
}

int pa_exit(void)
{
	if (!inited)
		return -EALREADY;

	hci_unregister_cb(&pa_cb);

	bt_sock_unregister(BTPROTO_PA);

	proto_unregister(&pa_proto);

	inited = false;

	return 0;
}
