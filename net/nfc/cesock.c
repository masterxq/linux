// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Sockets for the emulation of a contactless card by the host
 *
 * A bound socket owns the card emulation of one device: the device listens
 * for readers from bind() until the socket is closed. The socket receives the
 * begin and the end of a session with a reader and the commands in between,
 * and takes one response for each command.
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": %s: " fmt, __func__

#include <linux/capability.h>
#include <linux/export.h>
#include <linux/nfc.h>
#include <net/tcp_states.h>

#include "nfc.h"

struct nfc_cesock {
	struct sock sk;
	struct nfc_dev *dev;

	/* Immutable while bound */
	struct nfc_ce_nfca_params nfca;
	u8 nfcid1_len;
	u8 nfcid1[NFC_NFCID1_MAXSIZE];

	/* Protected by ce_lock of the device */
	u32 session;		/* Counts the activations */
	u32 cmd_session;	/* Session of the command to respond to */
	bool active;
	bool response_due;
};

struct nfc_ce_cb {
	u32 session;
};

#define nfc_cesock(ptr) container_of_const(ptr, struct nfc_cesock, sk)
#define NFC_CE_CB(skb) ((struct nfc_ce_cb *)&((skb)->cb))

static void cesock_report_error(struct sock *sk, int err)
{
	sk->sk_err = err;
	sk_error_report(sk);
}

/* Queue a packet for the owner of the card emulation, takes over the skb */
static void cesock_queue(struct sock *sk, struct sk_buff *skb)
{
	NFC_CE_CB(skb)->session = nfc_cesock(sk)->session;

	/* The owner has to know that it missed something */
	if (sock_queue_rcv_skb(sk, skb)) {
		kfree_skb(skb);
		cesock_report_error(sk, ENOBUFS);
	}
}

static void cesock_queue_event(struct sock *sk, u8 event)
{
	struct sk_buff *skb = alloc_skb(1, GFP_ATOMIC);

	if (!skb) {
		cesock_report_error(sk, ENOBUFS);
		return;
	}

	skb_put_u8(skb, event);
	cesock_queue(sk, skb);
}

static void nfc_ce_end_session(struct sock *sk)
{
	struct nfc_cesock *ce = nfc_cesock(sk);

	if (!ce->active)
		return;

	ce->active = false;
	ce->response_due = false;
	cesock_queue_event(sk, NFC_CE_MSG_DEACTIVATED);
}

/*
 * The following functions are called by the driver from the context that
 * handles the packets of the controller. They must not take the device lock,
 * which is held while a request waits for this context.
 */

/**
 * nfc_ce_activated - a reader selected the emulated card
 *
 * @dev: The nfc device
 */
void nfc_ce_activated(struct nfc_dev *dev)
{
	struct sock *sk;

	spin_lock(&dev->ce_lock);
	sk = dev->ce_sk;
	if (sk) {
		nfc_ce_end_session(sk);
		nfc_cesock(sk)->session++;
		nfc_cesock(sk)->active = true;
		cesock_queue_event(sk, NFC_CE_MSG_ACTIVATED);
	}
	spin_unlock(&dev->ce_lock);
}
EXPORT_SYMBOL(nfc_ce_activated);

/**
 * nfc_ce_deactivated - the session with the reader is over
 *
 * @dev: The nfc device
 *
 * No response is passed to the driver after this function returned, until the
 * next session begins. Responses already passed are dropped by the driver.
 */
void nfc_ce_deactivated(struct nfc_dev *dev)
{
	spin_lock(&dev->ce_lock);
	if (dev->ce_sk)
		nfc_ce_end_session(dev->ce_sk);
	spin_unlock(&dev->ce_lock);
}
EXPORT_SYMBOL(nfc_ce_deactivated);

/**
 * nfc_ce_data_received - the reader sent a complete command
 *
 * @dev: The nfc device
 * @skb: The command, freed by this function
 */
void nfc_ce_data_received(struct nfc_dev *dev, struct sk_buff *skb)
{
	struct sock *sk;

	if (skb_cow_head(skb, NFC_HEADER_SIZE)) {
		kfree_skb(skb);
		return;
	}
	*(u8 *)skb_push(skb, NFC_HEADER_SIZE) = NFC_CE_MSG_DATA;

	spin_lock(&dev->ce_lock);
	sk = dev->ce_sk;
	if (sk && nfc_cesock(sk)->active)
		cesock_queue(sk, skb);
	else
		kfree_skb(skb);
	spin_unlock(&dev->ce_lock);
}
EXPORT_SYMBOL(nfc_ce_data_received);

/*
 * Take the card emulation away from its socket, with the device lock held.
 * The caller resets the controller, which ends the emulation there.
 */
void nfc_ce_detach(struct nfc_dev *dev, int err)
{
	struct sock *sk;

	device_lock_assert(&dev->dev);

	spin_lock(&dev->ce_lock);
	sk = dev->ce_sk;
	if (sk) {
		nfc_ce_end_session(sk);
		dev->ce_sk = NULL;
		dev->polling = false;
		cesock_report_error(sk, err);
	}
	spin_unlock(&dev->ce_lock);
}
EXPORT_SYMBOL(nfc_ce_detach);

static int nfc_ce_start(struct nfc_dev *dev, struct sock *sk)
{
	int rc;

	if (!dev->ops->ce_start || !dev->ops->ce_stop || !dev->ops->ce_send)
		return -EOPNOTSUPP;

	device_lock(&dev->dev);

	if (dev->shutting_down || !dev->dev_up) {
		rc = -ENODEV;
		goto unlock;
	}

	if (dev->polling || dev->active_target || dev->dep_link_up) {
		rc = -EBUSY;
		goto unlock;
	}

	/* A reader may be there before ce_start() returns */
	spin_lock(&dev->ce_lock);
	dev->ce_sk = sk;
	spin_unlock(&dev->ce_lock);

	rc = dev->ops->ce_start(dev);
	if (rc) {
		spin_lock(&dev->ce_lock);
		dev->ce_sk = NULL;
		spin_unlock(&dev->ce_lock);
		goto unlock;
	}

	/* Keeps everybody else from using the RF field */
	dev->polling = true;

unlock:
	device_unlock(&dev->dev);
	return rc;
}

static void nfc_ce_stop(struct nfc_dev *dev, struct sock *sk)
{
	device_lock(&dev->dev);

	/* Otherwise already detached */
	if (dev->ce_sk == sk) {
		spin_lock(&dev->ce_lock);
		dev->ce_sk = NULL;
		spin_unlock(&dev->ce_lock);

		dev->ops->ce_stop(dev);
		dev->polling = false;
	}

	device_unlock(&dev->dev);
}

/* ce_start and resume hold the device lock, which pins the owner. */
u8 nfc_ce_get_nfcid1(struct nfc_dev *dev, const u8 **id)
{
	device_lock_assert(&dev->dev);

	if (!dev->ce_sk)
		return 0;

	*id = nfc_cesock(dev->ce_sk)->nfcid1;
	return nfc_cesock(dev->ce_sk)->nfcid1_len;
}
EXPORT_SYMBOL_GPL(nfc_ce_get_nfcid1);

struct nfc_ce_nfca_params nfc_ce_get_nfca_params(struct nfc_dev *dev)
{
	device_lock_assert(&dev->dev);

	if (!dev->ce_sk)
		return (struct nfc_ce_nfca_params){};

	return nfc_cesock(dev->ce_sk)->nfca;
}
EXPORT_SYMBOL_GPL(nfc_ce_get_nfca_params);

static int cesock_set_nfca(struct sock *sk, sockptr_t optval, unsigned int len)
{
	struct nfc_ce_nfca_params params = {};
	int rc = 0;

	if (len) {
		if (len != sizeof(params))
			return -EINVAL;
		if (copy_from_sockptr(&params, optval, len))
			return -EFAULT;

		/* Only the two mixed ISO-DEP profiles, never native frames. */
		if (!((params.bit_frame_sdd == 0x04 && params.sel_info == 0x28) ||
		      (params.bit_frame_sdd == 0x02 && params.sel_info == 0x38)))
			return -EINVAL;
	}

	lock_sock(sk);
	if (nfc_cesock(sk)->dev)
		rc = -EBUSY;
	else
		nfc_cesock(sk)->nfca = params;
	release_sock(sk);
	return rc;
}

static int cesock_setsockopt(struct socket *sock, int level, int optname,
			     sockptr_t optval, unsigned int optlen)
{
	struct sock *sk = sock->sk;
	struct nfc_cesock *ce = nfc_cesock(sk);
	u8 id[NFC_NFCID1_MAXSIZE];
	int rc = 0;

	if (level != SOL_NFC)
		return -ENOPROTOOPT;
	if (optname == NFC_CE_NFCA_PARAMS)
		return cesock_set_nfca(sk, optval, optlen);
	if (optname != NFC_CE_NFCID1)
		return -ENOPROTOOPT;

	if (optlen && optlen != 4 && optlen != 7 && optlen != 10)
		return -EINVAL;
	if (optlen && copy_from_sockptr(id, optval, optlen))
		return -EFAULT;

	/* A single-size ID starting with 08 requests a random identifier. */
	if (optlen == 4 && (id[0] == 0x08 || id[0] == 0x88))
		return -EINVAL;
	if (optlen == 7 && id[3] == 0x88)
		return -EINVAL;

	lock_sock(sk);
	if (ce->dev) {
		rc = -EBUSY;
	} else {
		ce->nfcid1_len = optlen;
		memcpy(ce->nfcid1, id, optlen);
	}
	release_sock(sk);

	return rc;
}

static int cesock_bind(struct socket *sock, struct sockaddr_unsized *_addr,
		       int len)
{
	struct sockaddr_nfc *addr = (struct sockaddr_nfc *)_addr;
	struct sock *sk = sock->sk;
	struct nfc_dev *dev;
	int rc;

	if (!addr || len < sizeof(*addr) || addr->sa_family != AF_NFC)
		return -EINVAL;

	/* ISO-DEP on NFC-A, there is no target to choose */
	if (addr->nfc_protocol != NFC_PROTO_ISO14443 || addr->target_idx)
		return -EINVAL;

	lock_sock(sk);

	if (nfc_cesock(sk)->dev) {
		rc = -EINVAL;
		goto release;
	}

	dev = nfc_get_device(addr->dev_idx);
	if (!dev) {
		rc = -ENODEV;
		goto release;
	}

	rc = nfc_ce_start(dev, sk);
	if (rc) {
		nfc_put_device(dev);
		skb_queue_purge(&sk->sk_receive_queue);
		goto release;
	}

	/* Not visible to recvmsg() and sendmsg() before release_sock() */
	nfc_cesock(sk)->dev = dev;
	sock->state = SS_CONNECTED;
	sk->sk_state = TCP_ESTABLISHED;

release:
	release_sock(sk);
	return rc;
}

static int cesock_release(struct socket *sock)
{
	struct sock *sk = sock->sk;
	struct nfc_dev *dev;

	if (!sk)
		return 0;

	dev = nfc_cesock(sk)->dev;
	if (dev) {
		nfc_ce_stop(dev, sk);
		nfc_put_device(dev);
	}

	sock_orphan(sk);
	sock->sk = NULL;
	skb_queue_purge(&sk->sk_receive_queue);
	sock_put(sk);

	return 0;
}

static int cesock_sendmsg(struct socket *sock, struct msghdr *msg, size_t len)
{
	struct sock *sk = sock->sk;
	struct nfc_cesock *ce = nfc_cesock(sk);
	struct nfc_dev *dev;
	struct sk_buff *skb;
	int rc;

	if (msg->msg_namelen)
		return -EOPNOTSUPP;

	if (!len)
		return -EINVAL;

	if (len > NFC_CE_MAX_LEN)
		return -EMSGSIZE;

	lock_sock(sk);
	dev = ce->dev;
	release_sock(sk);
	if (!dev)
		return -ENOTCONN;

	skb = nfc_alloc_send_skb(dev, sk, msg->msg_flags, len, &rc);
	if (!skb)
		return rc;

	rc = memcpy_from_msg(skb_put(skb, len), msg, len);
	if (rc < 0) {
		kfree_skb(skb);
		return rc;
	}

	spin_lock(&dev->ce_lock);
	if (dev->ce_sk == sk && ce->active && ce->response_due &&
	    ce->cmd_session == ce->session) {
		ce->response_due = false;
		rc = dev->ops->ce_send(dev, skb);
	} else {
		/* The reader that sent the command is gone */
		kfree_skb(skb);
		rc = -ENOTCONN;
	}
	spin_unlock(&dev->ce_lock);

	return rc ? : len;
}

static int cesock_recvmsg(struct socket *sock, struct msghdr *msg, size_t len,
			  int flags)
{
	struct sock *sk = sock->sk;
	struct nfc_cesock *ce = nfc_cesock(sk);
	struct nfc_dev *dev;
	struct sk_buff *skb;
	int copied;
	int rc;

	skb = skb_recv_datagram(sk, flags, &rc);
	if (!skb)
		return rc;

	copied = skb->len;
	if (len < copied) {
		msg->msg_flags |= MSG_TRUNC;
		copied = len;
	}

	rc = skb_copy_datagram_msg(skb, 0, msg, copied);

	if (!rc && !(flags & MSG_PEEK) && skb->data[0] == NFC_CE_MSG_DATA) {
		lock_sock(sk);
		dev = ce->dev;
		if (dev) {
			spin_lock(&dev->ce_lock);
			ce->cmd_session = NFC_CE_CB(skb)->session;
			ce->response_due = true;
			spin_unlock(&dev->ce_lock);
		}
		release_sock(sk);
	}

	skb_free_datagram(sk, skb);

	return rc ? : copied;
}

static const struct proto_ops cesock_ops = {
	.family         = PF_NFC,
	.owner          = THIS_MODULE,
	.release        = cesock_release,
	.bind           = cesock_bind,
	.setsockopt     = cesock_setsockopt,
	.connect        = sock_no_connect,
	.socketpair     = sock_no_socketpair,
	.accept         = sock_no_accept,
	.getname        = sock_no_getname,
	.poll           = datagram_poll,
	.ioctl          = sock_no_ioctl,
	.listen         = sock_no_listen,
	.shutdown       = sock_no_shutdown,
	.sendmsg        = cesock_sendmsg,
	.recvmsg        = cesock_recvmsg,
	.mmap           = sock_no_mmap,
};

static int cesock_create(struct net *net, struct socket *sock,
			 const struct nfc_protocol *nfc_proto, int kern)
{
	struct sock *sk;

	if (sock->type != SOCK_SEQPACKET)
		return -ESOCKTNOSUPPORT;

	if (!ns_capable(net->user_ns, CAP_NET_ADMIN))
		return -EPERM;

	sk = sk_alloc(net, PF_NFC, GFP_ATOMIC, nfc_proto->proto, kern);
	if (!sk)
		return -ENOMEM;

	sock->ops = &cesock_ops;
	sock->state = SS_UNCONNECTED;
	sock_init_data(sock, sk);
	sk->sk_protocol = nfc_proto->id;

	return 0;
}

static struct proto cesock_proto = {
	.name     = "NFC_CE",
	.owner    = THIS_MODULE,
	.obj_size = sizeof(struct nfc_cesock),
};

static const struct nfc_protocol cesock_nfc_proto = {
	.id	  = NFC_SOCKPROTO_CE,
	.proto    = &cesock_proto,
	.owner    = THIS_MODULE,
	.create   = cesock_create,
};

int __init cesock_init(void)
{
	return nfc_proto_register(&cesock_nfc_proto);
}

void cesock_exit(void)
{
	nfc_proto_unregister(&cesock_nfc_proto);
}
