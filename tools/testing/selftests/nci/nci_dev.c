// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2021 Samsung Electronics
 * Bongsu Jeon <bongsu.jeon@samsung.com>
 *
 * Test code for nci
 */

#include <stdlib.h>
#include <errno.h>
#include <stdint.h>
#include <string.h>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <sys/wait.h>
#include <linux/genetlink.h>
#include <sys/socket.h>
#include <linux/nfc.h>

#include "kselftest_harness.h"

#define GENLMSG_DATA(glh)	((void *)(NLMSG_DATA(glh) + GENL_HDRLEN))
#define GENLMSG_PAYLOAD(glh)	(NLMSG_PAYLOAD(glh, 0) - GENL_HDRLEN)
#define NLA_DATA(na)		((void *)((char *)(na) + NLA_HDRLEN))
#define NLA_PAYLOAD(len)	((len) - NLA_HDRLEN)

#define MAX_MSG_SIZE	1024

#define IOCTL_GET_NCIDEV_IDX	0
#define VIRTUAL_NFC_PROTOCOLS	(NFC_PROTO_JEWEL_MASK | \
				 NFC_PROTO_MIFARE_MASK | \
				 NFC_PROTO_FELICA_MASK | \
				 NFC_PROTO_ISO14443_MASK | \
				 NFC_PROTO_ISO14443_B_MASK | \
				 NFC_PROTO_ISO15693_MASK)

const __u8 nci_reset_cmd[] = {0x20, 0x00, 0x01, 0x01};
const __u8 nci_init_cmd[] = {0x20, 0x01, 0x00};
const __u8 nci_rf_discovery_cmd[] = {0x21, 0x03, 0x09, 0x04, 0x00, 0x01,
				      0x01, 0x01, 0x02, 0x01, 0x06, 0x01};
const __u8 nci_init_cmd_v2[] = {0x20, 0x01, 0x02, 0x00, 0x00};
const __u8 nci_rf_disc_map_cmd[] = {0x21, 0x00, 0x07, 0x02, 0x04, 0x03,
				     0x02, 0x05, 0x03, 0x03};
const __u8 nci_rf_deact_cmd[] = {0x21, 0x06, 0x01, 0x00};
const __u8 nci_reset_rsp[] = {0x40, 0x00, 0x03, 0x00, 0x10, 0x01};
const __u8 nci_reset_rsp_v2[] = {0x40, 0x00, 0x01, 0x00};
const __u8 nci_reset_ntf[] = {0x60, 0x00, 0x09, 0x02, 0x01, 0x20, 0x0e,
			       0x04, 0x61, 0x00, 0x04, 0x02};
const __u8 nci_init_rsp[] = {0x40, 0x01, 0x14, 0x00, 0x02, 0x0e, 0x02,
			      0x00, 0x03, 0x01, 0x02, 0x03, 0x02, 0xc8,
			      0x00, 0xff, 0x10, 0x00, 0x0e, 0x12, 0x00,
			      0x00, 0x04};
const __u8 nci_init_rsp_v2[] = {0x40, 0x01, 0x1c, 0x00, 0x1a, 0x7e, 0x06,
				 0x00, 0x02, 0x92, 0x04, 0xff, 0xff, 0x01,
				 0x00, 0x40, 0x06, 0x00, 0x00, 0x01, 0x01,
				 0x00, 0x02, 0x00, 0x03, 0x01, 0x01, 0x06,
				 0x00, 0x80, 0x00};
const __u8 nci_rf_disc_map_rsp[] = {0x41, 0x00, 0x01, 0x00};
const __u8 nci_rf_disc_rsp[] = {0x41, 0x03, 0x01, 0x00};
const __u8 nci_rf_deact_rsp[] = {0x41, 0x06, 0x01, 0x00};
const __u8 nci_rf_deact_ntf[] = {0x61, 0x06, 0x02, 0x00, 0x00};
const __u8 nci_rf_activate_ntf[] = {0x61, 0x05, 0x1D, 0x01, 0x02, 0x04, 0x00,
				     0xFF, 0xFF, 0x0C, 0x44, 0x03, 0x07, 0x04,
				     0x62, 0x26, 0x11, 0x80, 0x1D, 0x80, 0x01,
				     0x20, 0x00, 0x00, 0x00, 0x06, 0x05, 0x75,
				     0x77, 0x81, 0x02, 0x80};
const __u8 nci_t4t_select_cmd[] = {0x00, 0x00, 0x0C, 0x00, 0xA4, 0x04, 0x00,
				    0x07, 0xD2, 0x76, 0x00, 0x00, 0x85, 0x01, 0x01};
const __u8 nci_t4t_select_cmd2[] = {0x00, 0x00, 0x07, 0x00, 0xA4, 0x00, 0x0C, 0x02,
				     0xE1, 0x03};
const __u8 nci_t4t_select_cmd3[] = {0x00, 0x00, 0x07, 0x00, 0xA4, 0x00, 0x0C, 0x02,
				     0xE1, 0x04};
const __u8 nci_t4t_read_cmd[] = {0x00, 0x00, 0x05, 0x00, 0xB0, 0x00, 0x00, 0x0F};
const __u8 nci_t4t_read_rsp[] = {0x00, 0x00, 0x11, 0x00, 0x0F, 0x20, 0x00, 0x3B,
				  0x00, 0x34, 0x04, 0x06, 0xE1, 0x04, 0x08, 0x00,
				  0x00, 0x00, 0x90, 0x00};
const __u8 nci_t4t_read_cmd2[] = {0x00, 0x00, 0x05, 0x00, 0xB0, 0x00, 0x00, 0x02};
const __u8 nci_t4t_read_rsp2[] = {0x00, 0x00, 0x04, 0x00, 0x0F, 0x90, 0x00};
const __u8 nci_t4t_read_cmd3[] = {0x00, 0x00, 0x05, 0x00, 0xB0, 0x00, 0x02, 0x0F};
const __u8 nci_t4t_read_rsp3[] = {0x00, 0x00, 0x11, 0xD1, 0x01, 0x0B, 0x54, 0x02,
				   0x65, 0x6E, 0x4E, 0x46, 0x43, 0x20, 0x54, 0x45,
				   0x53, 0x54, 0x90, 0x00};
const __u8 nci_t4t_rsp_ok[] = {0x00, 0x00, 0x02, 0x90, 0x00};

struct msgtemplate {
	struct nlmsghdr n;
	struct genlmsghdr g;
	char buf[MAX_MSG_SIZE];
};

static int join_thread_status(pthread_t thread)
{
	void *thread_ret = NULL;

	if (pthread_join(thread, &thread_ret))
		return -1;

	return (int)(intptr_t)thread_ret;
}

static int create_nl_socket(void)
{
	int fd;
	struct sockaddr_nl local;

	fd = socket(AF_NETLINK, SOCK_RAW, NETLINK_GENERIC);
	if (fd < 0)
		return -1;

	memset(&local, 0, sizeof(local));
	local.nl_family = AF_NETLINK;

	if (bind(fd, (struct sockaddr *)&local, sizeof(local)) < 0)
		goto error;

	return fd;
error:
	close(fd);
	return -1;
}

static int send_cmd_mt_nla(int sd, __u16 nlmsg_type, __u32 nlmsg_pid,
			   __u8 genl_cmd, int nla_num, __u16 nla_type[],
			   void *nla_data[], int nla_len[], __u16 flags)
{
	struct sockaddr_nl nladdr;
	struct msgtemplate msg;
	struct nlattr *na;
	int cnt, prv_len;
	int r, buflen;
	char *buf;

	msg.n.nlmsg_len = NLMSG_LENGTH(GENL_HDRLEN);
	msg.n.nlmsg_type = nlmsg_type;
	msg.n.nlmsg_flags = flags;
	msg.n.nlmsg_seq = 0;
	msg.n.nlmsg_pid = nlmsg_pid;
	msg.g.cmd = genl_cmd;
	msg.g.version = 0x1;

	prv_len = 0;
	for (cnt = 0; cnt < nla_num; cnt++) {
		na = (struct nlattr *)(GENLMSG_DATA(&msg) + prv_len);
		na->nla_type = nla_type[cnt];
		na->nla_len = nla_len[cnt] + NLA_HDRLEN;

		if (nla_len[cnt] > 0)
			memcpy(NLA_DATA(na), nla_data[cnt], nla_len[cnt]);

		prv_len = NLA_ALIGN(nla_len[cnt]) + NLA_HDRLEN;
		msg.n.nlmsg_len += prv_len;
	}

	buf = (char *)&msg;
	buflen = msg.n.nlmsg_len;
	memset(&nladdr, 0, sizeof(nladdr));
	nladdr.nl_family = AF_NETLINK;

	while ((r = sendto(sd, buf, buflen, 0, (struct sockaddr *)&nladdr,
			   sizeof(nladdr))) < buflen) {
		if (r > 0) {
			buf += r;
			buflen -= r;
		} else if (errno != EAGAIN) {
			return -1;
		}
	}
	return 0;
}

static int send_get_nfc_family(int sd, __u32 pid)
{
	__u16 nla_get_family_type = CTRL_ATTR_FAMILY_NAME;
	void *nla_get_family_data;
	int nla_get_family_len;
	char family_name[100];

	nla_get_family_len = strlen(NFC_GENL_NAME) + 1;
	strcpy(family_name, NFC_GENL_NAME);
	nla_get_family_data = family_name;

	return send_cmd_mt_nla(sd, GENL_ID_CTRL, pid, CTRL_CMD_GETFAMILY,
				1, &nla_get_family_type, &nla_get_family_data,
				&nla_get_family_len, NLM_F_REQUEST);
}

static int get_family_id(int sd, __u32 pid, __u32 *event_group)
{
	struct {
		struct nlmsghdr n;
		struct genlmsghdr g;
		char buf[512];
	} ans;
	struct nlattr *na;
	int resp_len;
	__u16 id = 0;
	int len;
	int rc;

	rc = send_get_nfc_family(sd, pid);

	if (rc < 0)
		return 0;

	resp_len = recv(sd, &ans, sizeof(ans), 0);

	if (ans.n.nlmsg_type == NLMSG_ERROR || resp_len < 0 ||
	    !NLMSG_OK(&ans.n, resp_len))
		return 0;

	len = 0;
	resp_len = GENLMSG_PAYLOAD(&ans.n);
	na = (struct nlattr *)GENLMSG_DATA(&ans);

	while (len < resp_len) {
		len += NLA_ALIGN(na->nla_len);
		if (na->nla_type == CTRL_ATTR_FAMILY_ID) {
			id = *(__u16 *)NLA_DATA(na);
		} else if (na->nla_type == CTRL_ATTR_MCAST_GROUPS) {
			struct nlattr *nested_na;
			struct nlattr *group_na;
			int group_attr_len;
			int group_attr;

			nested_na = (struct nlattr *)((char *)na + NLA_HDRLEN);
			group_na = (struct nlattr *)((char *)nested_na + NLA_HDRLEN);
			group_attr_len = 0;

			for (group_attr = CTRL_ATTR_MCAST_GRP_UNSPEC;
				group_attr < CTRL_ATTR_MCAST_GRP_MAX; group_attr++) {
				if (group_na->nla_type == CTRL_ATTR_MCAST_GRP_ID) {
					*event_group = *(__u32 *)((char *)group_na +
								  NLA_HDRLEN);
					break;
				}

				group_attr_len += NLA_ALIGN(group_na->nla_len) +
						  NLA_HDRLEN;
				if (group_attr_len >= nested_na->nla_len)
					break;

				group_na = (struct nlattr *)((char *)group_na +
							     NLA_ALIGN(group_na->nla_len));
			}
		}
		na = (struct nlattr *)(GENLMSG_DATA(&ans) + len);
	}
	return id;
}

static int send_cmd_with_idx(int sd, __u16 nlmsg_type, __u32 nlmsg_pid,
			     __u8 genl_cmd, int dev_id)
{
	__u16 nla_type = NFC_ATTR_DEVICE_INDEX;
	void *nla_data = &dev_id;
	int nla_len = 4;

	return send_cmd_mt_nla(sd, nlmsg_type, nlmsg_pid, genl_cmd, 1,
				&nla_type, &nla_data, &nla_len, NLM_F_REQUEST);
}

static int get_nci_devid(int sd, __u16 fid, __u32 pid, int dev_id, struct msgtemplate *msg)
{
	int rc, resp_len;

	rc = send_cmd_with_idx(sd, fid, pid, NFC_CMD_GET_DEVICE, dev_id);
	if (rc < 0) {
		rc = -1;
		goto error;
	}

	resp_len = recv(sd, msg, sizeof(*msg), 0);
	if (resp_len < 0) {
		rc = -2;
		goto error;
	}

	if (msg->n.nlmsg_type == NLMSG_ERROR ||
	    !NLMSG_OK(&msg->n, resp_len)) {
		rc = -3;
		goto error;
	}

	return 0;
error:
	return rc;
}

static __u8 get_dev_enable_state(struct msgtemplate *msg)
{
	struct nlattr *na;
	int resp_len;
	int len;

	resp_len = GENLMSG_PAYLOAD(&msg->n);
	na = (struct nlattr *)GENLMSG_DATA(msg);
	len = 0;

	while (len < resp_len) {
		len += NLA_ALIGN(na->nla_len);
		if (na->nla_type == NFC_ATTR_DEVICE_POWERED)
			return *(char *)NLA_DATA(na);
		na = (struct nlattr *)(GENLMSG_DATA(msg) + len);
	}

	return resp_len;
}

FIXTURE(NCI) {
	int virtual_nci_fd;
	bool open_state;
	int dev_idex;
	bool isNCI2;
	int proto;
	__u32 pid;
	__u16 fid;
	int sd;
};

FIXTURE_VARIANT(NCI) {
	bool isNCI2;
};

FIXTURE_VARIANT_ADD(NCI, NCI1_0) {
	.isNCI2 = false,
};

FIXTURE_VARIANT_ADD(NCI, NCI2_0) {
	.isNCI2 = true,
};

static void *virtual_dev_open(void *data)
{
	char buf[258];
	int dev_fd;
	int len;

	dev_fd = *(int *)data;

	len = read(dev_fd, buf, 258);
	if (len <= 0)
		goto error;
	if (len != sizeof(nci_reset_cmd))
		goto error;
	if (memcmp(nci_reset_cmd, buf, len))
		goto error;
	write(dev_fd, nci_reset_rsp, sizeof(nci_reset_rsp));

	len = read(dev_fd, buf, 258);
	if (len <= 0)
		goto error;
	if (len != sizeof(nci_init_cmd))
		goto error;
	if (memcmp(nci_init_cmd, buf, len))
		goto error;
	write(dev_fd, nci_init_rsp, sizeof(nci_init_rsp));

	len = read(dev_fd, buf, 258);
	if (len <= 0)
		goto error;
	if (len != sizeof(nci_rf_disc_map_cmd))
		goto error;
	if (memcmp(nci_rf_disc_map_cmd, buf, len))
		goto error;
	write(dev_fd, nci_rf_disc_map_rsp, sizeof(nci_rf_disc_map_rsp));

	return (void *)0;
error:
	return (void *)-1;
}

static void *virtual_dev_open_v2(void *data)
{
	char buf[258];
	int dev_fd;
	int len;

	dev_fd = *(int *)data;

	len = read(dev_fd, buf, 258);
	if (len <= 0)
		goto error;
	if (len != sizeof(nci_reset_cmd))
		goto error;
	if (memcmp(nci_reset_cmd, buf, len))
		goto error;
	write(dev_fd, nci_reset_rsp_v2, sizeof(nci_reset_rsp_v2));
	write(dev_fd, nci_reset_ntf, sizeof(nci_reset_ntf));

	len = read(dev_fd, buf, 258);
	if (len <= 0)
		goto error;
	if (len != sizeof(nci_init_cmd_v2))
		goto error;
	if (memcmp(nci_init_cmd_v2, buf, len))
		goto error;
	write(dev_fd, nci_init_rsp_v2, sizeof(nci_init_rsp_v2));

	len = read(dev_fd, buf, 258);
	if (len <= 0)
		goto error;
	if (len != sizeof(nci_rf_disc_map_cmd))
		goto error;
	if (memcmp(nci_rf_disc_map_cmd, buf, len))
		goto error;
	write(dev_fd, nci_rf_disc_map_rsp, sizeof(nci_rf_disc_map_rsp));

	return (void *)0;
error:
	return (void *)-1;
}

FIXTURE_SETUP(NCI)
{
	struct msgtemplate msg;
	pthread_t thread_t;
	__u32 event_group;
	int status;
	int rc;

	self->open_state = false;
	self->proto = VIRTUAL_NFC_PROTOCOLS;
	self->isNCI2 = variant->isNCI2;

	self->sd = create_nl_socket();
	ASSERT_NE(self->sd, -1);

	self->pid = getpid();
	self->fid = get_family_id(self->sd, self->pid, &event_group);
	ASSERT_NE(self->fid, -1);

	self->virtual_nci_fd = open("/dev/virtual_nci", O_RDWR);
	ASSERT_GT(self->virtual_nci_fd, -1);

	rc = setsockopt(self->sd, SOL_NETLINK, NETLINK_ADD_MEMBERSHIP, &event_group,
			sizeof(event_group));
	ASSERT_NE(rc, -1);

	rc = ioctl(self->virtual_nci_fd, IOCTL_GET_NCIDEV_IDX, &self->dev_idex);
	ASSERT_EQ(rc, 0);

	rc = get_nci_devid(self->sd, self->fid, self->pid, self->dev_idex, &msg);
	ASSERT_EQ(rc, 0);
	EXPECT_EQ(get_dev_enable_state(&msg), 0);

	if (self->isNCI2)
		rc = pthread_create(&thread_t, NULL, virtual_dev_open_v2,
				    (void *)&self->virtual_nci_fd);
	else
		rc = pthread_create(&thread_t, NULL, virtual_dev_open,
				    (void *)&self->virtual_nci_fd);
	ASSERT_EQ(rc, 0);

	rc = send_cmd_with_idx(self->sd, self->fid, self->pid,
			       NFC_CMD_DEV_UP, self->dev_idex);
	EXPECT_EQ(rc, 0);

	status = join_thread_status(thread_t);
	ASSERT_EQ(status, 0);
	self->open_state = true;
}

static void *virtual_deinit(void *data)
{
	char buf[258];
	int dev_fd;
	int len;

	dev_fd = *(int *)data;

	len = read(dev_fd, buf, 258);
	if (len <= 0)
		goto error;
	if (len != sizeof(nci_reset_cmd))
		goto error;
	if (memcmp(nci_reset_cmd, buf, len))
		goto error;
	write(dev_fd, nci_reset_rsp, sizeof(nci_reset_rsp));

	return (void *)0;
error:
	return (void *)-1;
}

static void *virtual_deinit_v2(void *data)
{
	char buf[258];
	int dev_fd;
	int len;

	dev_fd = *(int *)data;

	len = read(dev_fd, buf, 258);
	if (len <= 0)
		goto error;
	if (len != sizeof(nci_reset_cmd))
		goto error;
	if (memcmp(nci_reset_cmd, buf, len))
		goto error;
	write(dev_fd, nci_reset_rsp_v2, sizeof(nci_reset_rsp_v2));
	write(dev_fd, nci_reset_ntf, sizeof(nci_reset_ntf));

	return (void *)0;
error:
	return (void *)-1;
}

FIXTURE_TEARDOWN(NCI)
{
	pthread_t thread_t;
	int status;
	int rc;

	if (self->open_state) {
		if (self->isNCI2)
			rc = pthread_create(&thread_t, NULL,
					    virtual_deinit_v2,
					    (void *)&self->virtual_nci_fd);
		else
			rc = pthread_create(&thread_t, NULL, virtual_deinit,
					    (void *)&self->virtual_nci_fd);

		ASSERT_EQ(rc, 0);
		rc = send_cmd_with_idx(self->sd, self->fid, self->pid,
				       NFC_CMD_DEV_DOWN, self->dev_idex);
		EXPECT_EQ(rc, 0);

		status = join_thread_status(thread_t);
		ASSERT_EQ(status, 0);
	}

	close(self->sd);
	close(self->virtual_nci_fd);
	self->open_state = false;
}

TEST_F(NCI, init)
{
	struct msgtemplate msg;
	int rc;

	rc = get_nci_devid(self->sd, self->fid, self->pid, self->dev_idex,
			   &msg);
	ASSERT_EQ(rc, 0);
	EXPECT_EQ(get_dev_enable_state(&msg), 1);
}

static void *virtual_poll_start(void *data)
{
	char buf[258];
	int dev_fd;
	int len;

	dev_fd = *(int *)data;

	len = read(dev_fd, buf, 258);
	if (len <= 0)
		goto error;
	if (len != sizeof(nci_rf_discovery_cmd))
		goto error;
	if (memcmp(nci_rf_discovery_cmd, buf, len))
		goto error;
	write(dev_fd, nci_rf_disc_rsp, sizeof(nci_rf_disc_rsp));

	return (void *)0;
error:
	return (void *)-1;
}

static void *virtual_poll_stop(void *data)
{
	char buf[258];
	int dev_fd;
	int len;

	dev_fd = *(int *)data;

	len = read(dev_fd, buf, 258);
	if (len <= 0)
		goto error;
	if (len != sizeof(nci_rf_deact_cmd))
		goto error;
	if (memcmp(nci_rf_deact_cmd, buf, len))
		goto error;
	write(dev_fd, nci_rf_deact_rsp, sizeof(nci_rf_deact_rsp));

	return (void *)0;
error:
	return (void *)-1;
}

int start_polling(int dev_idx, int proto, int virtual_fd, int sd, int fid, int pid)
{
	__u16 nla_start_poll_type[2] = {NFC_ATTR_DEVICE_INDEX,
					 NFC_ATTR_PROTOCOLS};
	void *nla_start_poll_data[2] = {&dev_idx, &proto};
	int nla_start_poll_len[2] = {4, 4};
	pthread_t thread_t;
	int rc;

	rc = pthread_create(&thread_t, NULL, virtual_poll_start,
			    (void *)&virtual_fd);
	if (rc)
		return rc;

	rc = send_cmd_mt_nla(sd, fid, pid, NFC_CMD_START_POLL, 2, nla_start_poll_type,
			     nla_start_poll_data, nla_start_poll_len, NLM_F_REQUEST);
	if (rc != 0)
		return rc;

	return join_thread_status(thread_t);
}

int stop_polling(int dev_idx, int virtual_fd, int sd, int fid, int pid)
{
	pthread_t thread_t;
	int rc;

	rc = pthread_create(&thread_t, NULL, virtual_poll_stop,
			    (void *)&virtual_fd);
	if (rc)
		return rc;

	rc = send_cmd_with_idx(sd, fid, pid,
			       NFC_CMD_STOP_POLL, dev_idx);
	if (rc != 0)
		return rc;

	return join_thread_status(thread_t);
}

TEST_F(NCI, start_poll)
{
	int status;

	status = start_polling(self->dev_idex, self->proto, self->virtual_nci_fd,
			       self->sd, self->fid, self->pid);
	EXPECT_EQ(status, 0);

	status = stop_polling(self->dev_idex, self->virtual_nci_fd, self->sd,
			      self->fid, self->pid);
	EXPECT_EQ(status, 0);
}

int get_taginfo(int dev_idx, int sd, int fid, int pid)
{
	struct {
		struct nlmsghdr n;
		struct genlmsghdr g;
		char buf[512];
	} ans;

	struct nlattr *na;
	__u32 protocol;
	int targetidx;
	__u8 sel_res;
	int resp_len;
	int len;

	__u16 tagid_type;
	void *tagid_type_data;
	int tagid_len;

	tagid_type = NFC_ATTR_DEVICE_INDEX;
	tagid_type_data = &dev_idx;
	tagid_len = 4;

	send_cmd_mt_nla(sd, fid, pid, NFC_CMD_GET_TARGET, 1, &tagid_type,
			&tagid_type_data, &tagid_len, NLM_F_REQUEST | NLM_F_DUMP);
	resp_len = recv(sd, &ans, sizeof(ans), 0);
	if (ans.n.nlmsg_type == NLMSG_ERROR || resp_len < 0 ||
	    !NLMSG_OK(&ans.n, resp_len))
		return -1;

	resp_len = GENLMSG_PAYLOAD(&ans.n);
	na = (struct nlattr *)GENLMSG_DATA(&ans);

	len = 0;
	targetidx = -1;
	protocol = -1;
	sel_res = -1;

	while (len < resp_len) {
		len += NLA_ALIGN(na->nla_len);

		if (na->nla_type == NFC_ATTR_TARGET_INDEX)
			targetidx = *(int *)((char *)na + NLA_HDRLEN);
		else if (na->nla_type == NFC_ATTR_TARGET_SEL_RES)
			sel_res = *(__u8 *)((char *)na + NLA_HDRLEN);
		else if (na->nla_type == NFC_ATTR_PROTOCOLS)
			protocol = *(__u32 *)((char *)na + NLA_HDRLEN);

		na = (struct nlattr *)(GENLMSG_DATA(&ans) + len);
	}

	if (targetidx == -1 || sel_res != 0x20 || protocol != NFC_PROTO_ISO14443_MASK)
		return -1;

	return targetidx;
}

int connect_socket(int dev_idx, int target_idx)
{
	struct sockaddr_nfc addr;
	int sock;
	int err = 0;

	sock = socket(AF_NFC, SOCK_SEQPACKET, NFC_SOCKPROTO_RAW);
	if (sock == -1)
		return -1;

	addr.sa_family = AF_NFC;
	addr.dev_idx = dev_idx;
	addr.target_idx = target_idx;
	addr.nfc_protocol = NFC_PROTO_ISO14443;

	err = connect(sock, (struct sockaddr *)&addr, sizeof(addr));
	if (err) {
		close(sock);
		return -1;
	}

	return sock;
}

int connect_tag(int dev_idx, int virtual_fd, int sd, int fid, int pid)
{
	struct genlmsghdr *genlhdr;
	struct nlattr *na;
	char evt_data[255];
	int target_idx;
	int resp_len;
	int evt_dev;

	write(virtual_fd, nci_rf_activate_ntf, sizeof(nci_rf_activate_ntf));
	resp_len = recv(sd, evt_data, sizeof(evt_data), 0);
	if (resp_len < 0)
		return -1;

	genlhdr = (struct genlmsghdr *)((struct nlmsghdr *)evt_data + 1);
	na = (struct nlattr *)(genlhdr + 1);
	evt_dev = *(int *)((char *)na + NLA_HDRLEN);
	if (dev_idx != evt_dev)
		return -1;

	target_idx = get_taginfo(dev_idx, sd, fid, pid);
	if (target_idx == -1)
		return -1;
	return connect_socket(dev_idx, target_idx);
}

int read_write_nci_cmd(int nfc_sock, int virtual_fd, const __u8 *cmd, __u32 cmd_len,
		       const __u8 *rsp, __u32 rsp_len)
{
	char buf[256];
	int len;

	send(nfc_sock, &cmd[3], cmd_len - 3, 0);
	len = read(virtual_fd, buf, cmd_len);
	if (len < 0 || memcmp(buf, cmd, cmd_len))
		return -1;

	write(virtual_fd, rsp, rsp_len);
	len = recv(nfc_sock, buf, rsp_len - 2, 0);
	if (len < 0 || memcmp(&buf[1], &rsp[3], rsp_len - 3))
		return -1;

	return 0;
}

int read_tag(int nfc_sock, int virtual_fd)
{
	if (read_write_nci_cmd(nfc_sock, virtual_fd, nci_t4t_select_cmd,
			       sizeof(nci_t4t_select_cmd), nci_t4t_rsp_ok,
			       sizeof(nci_t4t_rsp_ok)))
		return -1;

	if (read_write_nci_cmd(nfc_sock, virtual_fd, nci_t4t_select_cmd2,
			       sizeof(nci_t4t_select_cmd2), nci_t4t_rsp_ok,
			       sizeof(nci_t4t_rsp_ok)))
		return -1;

	if (read_write_nci_cmd(nfc_sock, virtual_fd, nci_t4t_read_cmd,
			       sizeof(nci_t4t_read_cmd), nci_t4t_read_rsp,
			       sizeof(nci_t4t_read_rsp)))
		return -1;

	if (read_write_nci_cmd(nfc_sock, virtual_fd, nci_t4t_select_cmd3,
			       sizeof(nci_t4t_select_cmd3), nci_t4t_rsp_ok,
			       sizeof(nci_t4t_rsp_ok)))
		return -1;

	if (read_write_nci_cmd(nfc_sock, virtual_fd, nci_t4t_read_cmd2,
			       sizeof(nci_t4t_read_cmd2), nci_t4t_read_rsp2,
			       sizeof(nci_t4t_read_rsp2)))
		return -1;

	return read_write_nci_cmd(nfc_sock, virtual_fd, nci_t4t_read_cmd3,
				  sizeof(nci_t4t_read_cmd3), nci_t4t_read_rsp3,
				  sizeof(nci_t4t_read_rsp3));
}

static void *virtual_deactivate_proc(void *data)
{
	int virtual_fd;
	char buf[256];
	int deactcmd_len;
	int len;

	virtual_fd = *(int *)data;
	deactcmd_len = sizeof(nci_rf_deact_cmd);
	len = read(virtual_fd, buf, deactcmd_len);
	if (len != deactcmd_len || memcmp(buf, nci_rf_deact_cmd, deactcmd_len))
		return (void *)-1;

	write(virtual_fd, nci_rf_deact_rsp, sizeof(nci_rf_deact_rsp));
	write(virtual_fd, nci_rf_deact_ntf, sizeof(nci_rf_deact_ntf));

	return (void *)0;
}

int disconnect_tag(int nfc_sock, int virtual_fd)
{
	pthread_t thread_t;
	char buf[256];
	int status;
	int len;

	send(nfc_sock, &nci_t4t_select_cmd3[3], sizeof(nci_t4t_select_cmd3) - 3, 0);
	len = read(virtual_fd, buf, sizeof(nci_t4t_select_cmd3));
	if (len < 0 || memcmp(buf, nci_t4t_select_cmd3, sizeof(nci_t4t_select_cmd3)))
		return -1;

	len = recv(nfc_sock, buf, sizeof(nci_t4t_rsp_ok), 0);
	if (len != -1)
		return -1;

	status = pthread_create(&thread_t, NULL, virtual_deactivate_proc,
				(void *)&virtual_fd);
	if (status)
		return status;

	close(nfc_sock);
	if (status)
		return -1;

	return join_thread_status(thread_t);
}

TEST_F(NCI, t4t_tag_read)
{
	int nfc_sock;
	int status;

	status = start_polling(self->dev_idex, self->proto, self->virtual_nci_fd,
			       self->sd, self->fid, self->pid);
	EXPECT_EQ(status, 0);

	nfc_sock = connect_tag(self->dev_idex, self->virtual_nci_fd, self->sd,
			       self->fid, self->pid);
	ASSERT_GT(nfc_sock, -1);

	status = read_tag(nfc_sock, self->virtual_nci_fd);
	ASSERT_EQ(status, 0);

	status = disconnect_tag(nfc_sock, self->virtual_nci_fd);
	EXPECT_EQ(status, 0);
}

TEST_F(NCI, deinit)
{
	struct msgtemplate msg;
	pthread_t thread_t;
	int status;
	int rc;

	rc = get_nci_devid(self->sd, self->fid, self->pid, self->dev_idex,
			   &msg);
	ASSERT_EQ(rc, 0);
	EXPECT_EQ(get_dev_enable_state(&msg), 1);

	if (self->isNCI2)
		rc = pthread_create(&thread_t, NULL, virtual_deinit_v2,
				    (void *)&self->virtual_nci_fd);
	else
		rc = pthread_create(&thread_t, NULL, virtual_deinit,
				    (void *)&self->virtual_nci_fd);
	ASSERT_EQ(rc, 0);

	rc = send_cmd_with_idx(self->sd, self->fid, self->pid,
			       NFC_CMD_DEV_DOWN, self->dev_idex);
	EXPECT_EQ(rc, 0);

	status = join_thread_status(thread_t);
	self->open_state = 0;
	ASSERT_EQ(status, 0);

	rc = get_nci_devid(self->sd, self->fid, self->pid, self->dev_idex,
			   &msg);
	ASSERT_EQ(rc, 0);
	EXPECT_EQ(get_dev_enable_state(&msg), 0);

	/* Test that operations that normally send packets to the driver
	 * don't cause issues when the device is already closed.
	 * Note: the send of NFC_CMD_DEV_UP itself still succeeds it's just
	 * that the device won't actually be up.
	 */
	close(self->virtual_nci_fd);
	self->virtual_nci_fd = -1;
	rc = send_cmd_with_idx(self->sd, self->fid, self->pid,
			       NFC_CMD_DEV_UP, self->dev_idex);
	EXPECT_EQ(rc, 0);
}

/* Closing the socket must not wait for the response to the last command */
TEST_F(NCI, t4t_tag_close_pending)
{
	int nfc_sock, status;
	pthread_t thread_t;
	char buf[256];
	int len;

	status = start_polling(self->dev_idex, self->proto, self->virtual_nci_fd,
			       self->sd, self->fid, self->pid);
	EXPECT_EQ(status, 0);

	nfc_sock = connect_tag(self->dev_idex, self->virtual_nci_fd, self->sd,
			       self->fid, self->pid);
	ASSERT_GT(nfc_sock, -1);

	send(nfc_sock, &nci_t4t_select_cmd[3], sizeof(nci_t4t_select_cmd) - 3, 0);
	len = read(self->virtual_nci_fd, buf, sizeof(buf));
	ASSERT_EQ(len, sizeof(nci_t4t_select_cmd));

	status = pthread_create(&thread_t, NULL, virtual_deactivate_proc,
				(void *)&self->virtual_nci_fd);
	ASSERT_EQ(status, 0);
	close(nfc_sock);
	EXPECT_EQ(join_thread_status(thread_t), 0);

	/* The device can be used at once */
	status = start_polling(self->dev_idex, self->proto, self->virtual_nci_fd,
			       self->sd, self->fid, self->pid);
	EXPECT_EQ(status, 0);
	status = stop_polling(self->dev_idex, self->virtual_nci_fd, self->sd,
			      self->fid, self->pid);
	EXPECT_EQ(status, 0);
}

/* Card emulation: the test plays the controller and the reader behind it */

#define MAX_ANSWERS	3

struct nci_step {
	__u8 cmd[16];			/* expected command */
	__u8 answers[MAX_ANSWERS][16];	/* the packet header has the length */
};

struct nci_script {
	int fd;
	int num_steps;
	const struct nci_step *steps;
};

#define PKT_LEN(p)	(3 + (p)[2])

static void *run_script(void *data)
{
	const struct nci_script *script = data;
	const struct nci_step *step;
	__u8 buf[258];
	int i, j, len;

	for (i = 0; i < script->num_steps; i++) {
		step = &script->steps[i];
		len = read(script->fd, buf, sizeof(buf));
		if (len != PKT_LEN(step->cmd) || memcmp(buf, step->cmd, len))
			return (void *)(intptr_t)(i + 1);

		for (j = 0; j < MAX_ANSWERS && step->answers[j][0]; j++)
			write(script->fd, step->answers[j],
			      PKT_LEN(step->answers[j]));
	}

	return NULL;
}

#define CE_SEL_INFO(x)	{ { 0x20, 0x02, 0x04, 0x01, 0x32, 0x01, x },	\
			  { { 0x40, 0x02, 0x02, 0x00, 0x00 } } }
#define CE_FWI		{ { 0x20, 0x02, 0x04, 0x01, 0x58, 0x01, 0x07 },	\
			  { { 0x40, 0x02, 0x02, 0x00, 0x00 } } }
#define CE_ROUTE_HOST	{ { 0x21, 0x01, 0x0c, 0x00, 0x02,		\
			    0x01, 0x03, 0x00, 0x01, 0x04,		\
			    0x00, 0x03, 0x00, 0x01, 0x00 },		\
			  { { 0x41, 0x01, 0x01, 0x00 } } }
#define CE_ROUTE_NONE	{ { 0x21, 0x01, 0x02, 0x00, 0x00 },		\
			  { { 0x41, 0x01, 0x01, 0x00 } } }
#define CE_DISCOVER	{ { 0x21, 0x03, 0x03, 0x01, 0x80, 0x01 },	\
			  { { 0x41, 0x03, 0x01, 0x00 } } }

/* The routing table comes in two parts and has a route to the host */
static const struct nci_step ce_start_steps[] = {
	CE_SEL_INFO(0x20),
	CE_FWI,
	{ { 0x21, 0x02, 0x00 },
	  { { 0x41, 0x02, 0x01, 0x00 },
	    { 0x61, 0x02, 0x07, 0x01, 0x01, 0x00, 0x03, 0x00, 0x01, 0x00 },
	    { 0x61, 0x02, 0x02, 0x00, 0x00 } } },
	CE_ROUTE_HOST,
	CE_DISCOVER,
};

/* ISO-DEP is routed to a secure element: the table stays as it is */
static const struct nci_step ce_offhost_steps[] = {
	CE_SEL_INFO(0x20),
	CE_FWI,
	{ { 0x21, 0x02, 0x00 },
	  { { 0x41, 0x02, 0x01, 0x00 },
	    { 0x61, 0x02, 0x07, 0x00, 0x01, 0x01, 0x03, 0x80, 0x01, 0x04 } } },
	CE_SEL_INFO(0x00),
};

static const struct nci_step ce_stop_steps[] = {
	{ { 0x21, 0x06, 0x01, 0x00 }, { { 0x41, 0x06, 0x01, 0x00 } } },
	CE_ROUTE_NONE,
	CE_SEL_INFO(0x00),
};

/* With a reader in the field, a notification ends the deactivation */
static const struct nci_step ce_stop_active_steps[] = {
	{ { 0x21, 0x06, 0x01, 0x00 },
	  { { 0x41, 0x06, 0x01, 0x00 }, { 0x61, 0x06, 0x02, 0x00, 0x00 } } },
	/* Some controllers clear the table, but report a failure */
	{ { 0x21, 0x01, 0x02, 0x00, 0x00 }, { { 0x41, 0x01, 0x01, 0x03 } } },
	{ { 0x21, 0x02, 0x00 },
	  { { 0x41, 0x02, 0x01, 0x00 }, { 0x61, 0x02, 0x02, 0x00, 0x00 } } },
	CE_SEL_INFO(0x00),
};

/* ISO-DEP on NFC-A listen, data packets of up to 16 bytes, one credit */
static const __u8 ce_activated[] = { 0x61, 0x05, 0x0d, 0x01, 0x02, 0x04, 0x80,
				     0x10, 0x01, 0x00, 0x80, 0x00, 0x00, 0x02,
				     0x01, 0x80 };
static const __u8 ce_field_lost[] = { 0x61, 0x06, 0x02, 0x03, 0x02 };
static const __u8 ce_credit[] = { 0x60, 0x06, 0x03, 0x01, 0x00, 0x01 };
static const __u8 ce_cmd[] = { 0x00, 0x00, 0x05, 0x00, 0xb0, 0x00, 0x00, 0x0f };
static const __u8 ce_rsp[] = { 0x00, 0x00, 0x02, 0x90, 0x00 };

static int ce_socket(void)
{
	struct timeval timeout = { .tv_sec = 2 };
	int sock;

	sock = socket(AF_NFC, SOCK_SEQPACKET, NFC_SOCKPROTO_CE);
	if (sock >= 0)
		setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &timeout,
			   sizeof(timeout));

	return sock;
}

static int ce_bind(int sock, int dev_idx)
{
	struct sockaddr_nfc addr = {
		.sa_family = AF_NFC,
		.dev_idx = dev_idx,
		.nfc_protocol = NFC_PROTO_ISO14443,
	};

	return bind(sock, (struct sockaddr *)&addr, sizeof(addr)) ? -errno : 0;
}

/* Returns the step that failed, or the result of bind() */
static int ce_bind_script(int sock, int dev_idx, int fd,
			  const struct nci_step *steps, int num_steps)
{
	struct nci_script script = { fd, num_steps, steps };
	pthread_t thread;
	int failed, rc;

	if (pthread_create(&thread, NULL, run_script, &script))
		return -1;

	rc = ce_bind(sock, dev_idx);
	failed = join_thread_status(thread);

	return failed ? : rc;
}

static int ce_close_script(int sock, int fd, const struct nci_step *steps,
			   int num_steps)
{
	struct nci_script script = { fd, num_steps, steps };
	pthread_t thread;

	if (pthread_create(&thread, NULL, run_script, &script))
		return -1;

	close(sock);

	return join_thread_status(thread);
}

#define CE_BIND(sock, self, steps) \
	ce_bind_script(sock, (self)->dev_idex, (self)->virtual_nci_fd, steps, \
		       ARRAY_SIZE(steps))
#define CE_CLOSE(sock, self, steps) \
	ce_close_script(sock, (self)->virtual_nci_fd, steps, ARRAY_SIZE(steps))

/* Returns the length of the packet without its type, or an error */
static int ce_recv(int sock, int type, __u8 *data)
{
	__u8 buf[1 + NFC_CE_MAX_LEN];
	int len = recv(sock, buf, sizeof(buf), 0);

	if (len < 0)
		return -errno;
	if (!len || buf[0] != type)
		return -EPROTO;
	if (data)
		memcpy(data, buf + 1, len - 1);

	return len - 1;
}

static int ce_send(int sock, const __u8 *data, int len)
{
	return send(sock, data, len, 0) == len ? 0 : -errno;
}

static int ce_expect(int fd, const __u8 *pkt, int len)
{
	__u8 buf[258];

	return read(fd, buf, sizeof(buf)) == len && !memcmp(buf, pkt, len) ?
	       0 : -1;
}

#define CE_ID(a, b, c, d, status) \
	{ { 0x20, 0x02, 0x07, 0x01, 0x33, 0x04, a, b, c, d }, \
	  { { 0x40, 0x02, 0x02, status, 0x00 } } }

#define CE_GET_SDD(x)	{ { 0x20, 0x03, 0x02, 0x01, 0x30 },		\
			  { { 0x40, 0x03, 0x05, 0, 1, 0x30, 1, x } } }
#define CE_SET_SDD(x)	{ { 0x20, 0x02, 0x04, 0x01, 0x30, 0x01, x },	\
			  { { 0x40, 0x02, 0x02, 0, 0 } } }

TEST_F(NCI, ce_nfca_params)
{
	const struct nfc_ce_nfca_params profiles[] = { { 4, 0x28 }, { 2, 0x38 } };
	const struct nci_step stop[] = {
		ce_stop_steps[0], CE_ROUTE_NONE, CE_ID(8, 0, 0, 0, 0),
		CE_SEL_INFO(0), CE_SET_SDD(1),
	};
	const __u8 id[] = { 2, 1, 2, 3 };
	int sock;
	size_t i;

	for (i = 0; i < ARRAY_SIZE(profiles); i++) {
		const struct nfc_ce_nfca_params *p = &profiles[i];
		const struct nci_step start[] = {
			CE_GET_SDD(1), CE_SET_SDD(p->bit_frame_sdd),
			CE_SEL_INFO(p->sel_info), CE_ID(2, 1, 2, 3, 0),
			CE_FWI, ce_start_steps[2], CE_ROUTE_HOST, CE_DISCOVER,
		};

		sock = ce_socket();
		ASSERT_GE(sock, 0);
		ASSERT_EQ(setsockopt(sock, SOL_NFC, NFC_CE_NFCID1, id, sizeof(id)), 0);
		ASSERT_EQ(setsockopt(sock, SOL_NFC, NFC_CE_NFCA_PARAMS, p, sizeof(*p)), 0);
		ASSERT_EQ(CE_BIND(sock, self, start), 0);
		EXPECT_EQ(setsockopt(sock, SOL_NFC, NFC_CE_NFCA_PARAMS, NULL, 0), -1);
		EXPECT_EQ(errno, EBUSY);
		EXPECT_EQ(CE_CLOSE(sock, self, stop), 0);
	}
	sock = ce_socket();
	ASSERT_GE(sock, 0);
	ASSERT_EQ(CE_BIND(sock, self, ce_start_steps), 0);
	EXPECT_EQ(CE_CLOSE(sock, self, ce_stop_steps), 0);
}

TEST_F(NCI, ce_nfca_params_rejected)
{
	const struct nci_step rejected[] = {
		CE_GET_SDD(4), CE_SET_SDD(2),
		{ { 0x20, 0x02, 0x04, 0x01, 0x32, 0x01, 0x38 },
		  { { 0x40, 0x02, 0x02, 0x01, 0 } } },
		CE_SEL_INFO(0), CE_SET_SDD(4),
	};
	struct nfc_ce_nfca_params p = { 2, 0x18 };
	int sock = ce_socket();

	ASSERT_GE(sock, 0);
	EXPECT_EQ(setsockopt(sock, SOL_NFC, NFC_CE_NFCA_PARAMS, &p, 1), -1);
	EXPECT_EQ(errno, EINVAL);
	EXPECT_EQ(setsockopt(sock, SOL_NFC, NFC_CE_NFCA_PARAMS, &p, sizeof(p)), -1);
	EXPECT_EQ(errno, EINVAL);
	p.sel_info = 0x38;
	ASSERT_EQ(setsockopt(sock, SOL_NFC, NFC_CE_NFCA_PARAMS, &p, sizeof(p)), 0);
	EXPECT_EQ(CE_BIND(sock, self, rejected), -EBUSY);
	ASSERT_EQ(setsockopt(sock, SOL_NFC, NFC_CE_NFCA_PARAMS, NULL, 0), 0);
	ASSERT_EQ(CE_BIND(sock, self, ce_start_steps), 0);
	EXPECT_EQ(CE_CLOSE(sock, self, ce_stop_steps), 0);
}

TEST_F(NCI, ce_nfcid1)
{
	const struct nci_step start[] = {
		CE_SEL_INFO(0x20),
		CE_ID(2, 1, 2, 3, 0),
		CE_FWI,
		ce_start_steps[2],
		CE_ROUTE_HOST,
		CE_DISCOVER,
	};
	const struct nci_step stop[] = {
		ce_stop_steps[0],
		CE_ROUTE_NONE,
		CE_ID(8, 0, 0, 0, 0),
		CE_SEL_INFO(0x00),
	};
	const __u8 id[] = { 2, 1, 2, 3 };
	int sock = ce_socket();

	ASSERT_GE(sock, 0);
	EXPECT_EQ(setsockopt(sock, SOL_NFC, NFC_CE_NFCID1, id, 3), -1);
	EXPECT_EQ(errno, EINVAL);
	ASSERT_EQ(setsockopt(sock, SOL_NFC, NFC_CE_NFCID1, id, sizeof(id)), 0);
	ASSERT_EQ(CE_BIND(sock, self, start), 0);
	EXPECT_EQ(setsockopt(sock, SOL_NFC, NFC_CE_NFCID1, NULL, 0), -1);
	EXPECT_EQ(errno, EBUSY);
	EXPECT_EQ(CE_CLOSE(sock, self, stop), 0);

	sock = ce_socket();
	ASSERT_GE(sock, 0);
	ASSERT_EQ(CE_BIND(sock, self, ce_start_steps), 0);
	EXPECT_EQ(CE_CLOSE(sock, self, ce_stop_steps), 0);
}

TEST_F(NCI, ce_nfcid1_rejected)
{
	const struct nci_step rejected[] = {
		CE_SEL_INFO(0x20),
		CE_ID(2, 1, 2, 3, 1),
		CE_ID(8, 0, 0, 0, 0),
		CE_SEL_INFO(0x00),
	};
	const __u8 id[] = { 2, 1, 2, 3 };
	int sock = ce_socket();

	ASSERT_GE(sock, 0);
	ASSERT_EQ(setsockopt(sock, SOL_NFC, NFC_CE_NFCID1, id, sizeof(id)), 0);
	EXPECT_EQ(CE_BIND(sock, self, rejected), -EBUSY);
	ASSERT_EQ(setsockopt(sock, SOL_NFC, NFC_CE_NFCID1, NULL, 0), 0);
	ASSERT_EQ(CE_BIND(sock, self, ce_start_steps), 0);
	EXPECT_EQ(CE_CLOSE(sock, self, ce_stop_steps), 0);
}

TEST_F(NCI, ce_session)
{
	int fd = self->virtual_nci_fd;
	__u8 data[NFC_CE_MAX_LEN];
	int sock, other;

	sock = ce_socket();
	ASSERT_GE(sock, 0);
	ASSERT_EQ(CE_BIND(sock, self, ce_start_steps), 0);

	/* The card emulation has one owner */
	other = ce_socket();
	ASSERT_GE(other, 0);
	EXPECT_EQ(ce_bind(other, self->dev_idex), -EBUSY);
	close(other);

	write(fd, ce_activated, sizeof(ce_activated));
	EXPECT_EQ(ce_recv(sock, NFC_CE_MSG_ACTIVATED, NULL), 0);

	/* One response for each command */
	EXPECT_EQ(ce_send(sock, &ce_rsp[3], 2), -ENOTCONN);
	write(fd, ce_cmd, sizeof(ce_cmd));
	ASSERT_EQ(ce_recv(sock, NFC_CE_MSG_DATA, data), 5);
	EXPECT_EQ(memcmp(data, &ce_cmd[3], 5), 0);
	EXPECT_EQ(ce_send(sock, &ce_rsp[3], 2), 0);
	EXPECT_EQ(ce_expect(fd, ce_rsp, sizeof(ce_rsp)), 0);
	EXPECT_EQ(ce_send(sock, &ce_rsp[3], 2), -ENOTCONN);

	write(fd, ce_field_lost, sizeof(ce_field_lost));
	EXPECT_EQ(ce_recv(sock, NFC_CE_MSG_DEACTIVATED, NULL), 0);

	EXPECT_EQ(CE_CLOSE(sock, self, ce_stop_steps), 0);

	/* Everything is as before */
	EXPECT_EQ(start_polling(self->dev_idex, self->proto, fd, self->sd,
				self->fid, self->pid), 0);
	EXPECT_EQ(stop_polling(self->dev_idex, fd, self->sd, self->fid,
			       self->pid), 0);
}

TEST_F(NCI, ce_fragments)
{
	int fd = self->virtual_nci_fd;
	__u8 data[NFC_CE_MAX_LEN];
	__u8 pkt[3 + 16];
	__u8 rsp[20];
	int i, sock;

	sock = ce_socket();
	ASSERT_GE(sock, 0);
	ASSERT_EQ(CE_BIND(sock, self, ce_start_steps), 0);
	write(fd, ce_activated, sizeof(ce_activated));
	EXPECT_EQ(ce_recv(sock, NFC_CE_MSG_ACTIVATED, NULL), 0);

	/* A command beyond the limit is dropped up to its last packet */
	memset(pkt, 0x55, sizeof(pkt));
	pkt[1] = 0;
	pkt[2] = 16;
	for (i = 0; i < NFC_CE_MAX_LEN / 16 + 2; i++) {
		pkt[0] = 0x10;
		write(fd, pkt, sizeof(pkt));
	}
	pkt[0] = 0x00;
	write(fd, pkt, sizeof(pkt));

	/* The next one comes in two packets */
	pkt[0] = 0x10;
	write(fd, pkt, sizeof(pkt));
	write(fd, ce_cmd, sizeof(ce_cmd));
	ASSERT_EQ(ce_recv(sock, NFC_CE_MSG_DATA, data), 21);
	EXPECT_EQ(memcmp(data, &pkt[3], 16), 0);
	EXPECT_EQ(memcmp(&data[16], &ce_cmd[3], 5), 0);

	/* The second part of the response waits for the credit */
	memset(rsp, 0x55, sizeof(rsp));
	EXPECT_EQ(ce_send(sock, rsp, sizeof(rsp)), 0);
	EXPECT_EQ(ce_expect(fd, pkt, sizeof(pkt)), 0);
	write(fd, ce_credit, sizeof(ce_credit));
	pkt[0] = 0x00;
	pkt[2] = 4;
	EXPECT_EQ(ce_expect(fd, pkt, 3 + 4), 0);

	EXPECT_EQ(ce_send(sock, data, 0), -EINVAL);
	EXPECT_EQ(CE_CLOSE(sock, self, ce_stop_active_steps), 0);
}

/* Nothing of a session gets into the next one */
TEST_F(NCI, ce_field_lost)
{
	int fd = self->virtual_nci_fd;
	__u8 data[NFC_CE_MAX_LEN];
	__u8 rsp[20] = {};
	__u8 pkt[3 + 16] = { 0x10, 0x00, 16 };
	int sock;

	sock = ce_socket();
	ASSERT_GE(sock, 0);
	ASSERT_EQ(CE_BIND(sock, self, ce_start_steps), 0);

	/* The field goes after the first packet of a response ... */
	write(fd, ce_activated, sizeof(ce_activated));
	EXPECT_EQ(ce_recv(sock, NFC_CE_MSG_ACTIVATED, NULL), 0);
	write(fd, ce_cmd, sizeof(ce_cmd));
	EXPECT_EQ(ce_recv(sock, NFC_CE_MSG_DATA, data), 5);
	EXPECT_EQ(ce_send(sock, rsp, sizeof(rsp)), 0);
	EXPECT_EQ(ce_expect(fd, pkt, sizeof(pkt)), 0);
	write(fd, ce_field_lost, sizeof(ce_field_lost));
	EXPECT_EQ(ce_recv(sock, NFC_CE_MSG_DEACTIVATED, NULL), 0);

	/* ... within a command ... */
	write(fd, ce_activated, sizeof(ce_activated));
	EXPECT_EQ(ce_recv(sock, NFC_CE_MSG_ACTIVATED, NULL), 0);
	write(fd, pkt, sizeof(pkt));
	write(fd, ce_field_lost, sizeof(ce_field_lost));
	EXPECT_EQ(ce_recv(sock, NFC_CE_MSG_DEACTIVATED, NULL), 0);

	/* ... and before the response, with a new reader at once */
	write(fd, ce_activated, sizeof(ce_activated));
	EXPECT_EQ(ce_recv(sock, NFC_CE_MSG_ACTIVATED, NULL), 0);
	write(fd, ce_cmd, sizeof(ce_cmd));
	EXPECT_EQ(ce_recv(sock, NFC_CE_MSG_DATA, data), 5);
	write(fd, ce_field_lost, sizeof(ce_field_lost));
	write(fd, ce_activated, sizeof(ce_activated));
	write(fd, ce_cmd, sizeof(ce_cmd));
	EXPECT_EQ(ce_recv(sock, NFC_CE_MSG_DEACTIVATED, NULL), 0);
	EXPECT_EQ(ce_send(sock, rsp, sizeof(rsp)), -ENOTCONN);
	EXPECT_EQ(ce_recv(sock, NFC_CE_MSG_ACTIVATED, NULL), 0);
	EXPECT_EQ(ce_recv(sock, NFC_CE_MSG_DATA, data), 5);
	EXPECT_EQ(ce_send(sock, &ce_rsp[3], 2), 0);
	EXPECT_EQ(ce_expect(fd, ce_rsp, sizeof(ce_rsp)), 0);

	EXPECT_EQ(CE_CLOSE(sock, self, ce_stop_active_steps), 0);
}

/* A killed owner leaves only after the controller stopped listening */
TEST_F(NCI, ce_owner_killed)
{
	struct nci_script script = { self->virtual_nci_fd,
				     ARRAY_SIZE(ce_stop_steps), ce_stop_steps };
	pthread_t thread;
	int ready[2];
	pid_t child;
	int rc, sock;

	ASSERT_EQ(pipe(ready), 0);
	child = fork();
	ASSERT_GE(child, 0);
	if (!child) {
		sock = ce_socket();
		rc = CE_BIND(sock, self, ce_start_steps);
		write(ready[1], &rc, sizeof(rc));
		pause();
		_exit(0);
	}

	ASSERT_EQ(read(ready[0], &rc, sizeof(rc)), sizeof(rc));
	ASSERT_EQ(rc, 0);
	ASSERT_EQ(kill(child, SIGKILL), 0);

	/* Let the first command wait for its response */
	usleep(200000);
	EXPECT_EQ(waitpid(child, NULL, WNOHANG), 0);

	ASSERT_EQ(pthread_create(&thread, NULL, run_script, &script), 0);
	EXPECT_EQ(waitpid(child, NULL, 0), child);
	EXPECT_EQ(join_thread_status(thread), 0);

	sock = ce_socket();
	ASSERT_GE(sock, 0);
	ASSERT_EQ(CE_BIND(sock, self, ce_start_steps), 0);
	EXPECT_EQ(CE_CLOSE(sock, self, ce_stop_steps), 0);
}

TEST_F(NCI, ce_offhost_route)
{
	int sock;

	sock = ce_socket();
	ASSERT_GE(sock, 0);
	EXPECT_EQ(CE_BIND(sock, self, ce_offhost_steps), -EBUSY);

	/* The socket and the device can still be used */
	ASSERT_EQ(CE_BIND(sock, self, ce_start_steps), 0);
	EXPECT_EQ(CE_CLOSE(sock, self, ce_stop_steps), 0);
}

/* Switching the device off ends the emulation, closing the socket is silent */
TEST_F(NCI, ce_device_down)
{
	int fd = self->virtual_nci_fd;
	pthread_t thread;
	int sock;

	sock = ce_socket();
	ASSERT_GE(sock, 0);
	ASSERT_EQ(CE_BIND(sock, self, ce_start_steps), 0);

	ASSERT_EQ(pthread_create(&thread, NULL,
				 self->isNCI2 ? virtual_deinit_v2 :
						virtual_deinit, &fd), 0);
	EXPECT_EQ(send_cmd_with_idx(self->sd, self->fid, self->pid,
				    NFC_CMD_DEV_DOWN, self->dev_idex), 0);
	EXPECT_EQ(join_thread_status(thread), 0);
	self->open_state = false;

	EXPECT_EQ(ce_recv(sock, NFC_CE_MSG_DATA, NULL), -ENETDOWN);
	EXPECT_EQ(ce_send(sock, &ce_rsp[3], 2), -ENOTCONN);
	close(sock);
}

/* The device goes away while a socket still has it */
TEST_F(NCI, ce_device_removed)
{
	int sock;

	sock = ce_socket();
	ASSERT_GE(sock, 0);
	ASSERT_EQ(CE_BIND(sock, self, ce_start_steps), 0);

	close(self->virtual_nci_fd);
	self->virtual_nci_fd = -1;
	self->open_state = false;

	EXPECT_EQ(ce_recv(sock, NFC_CE_MSG_DATA, NULL), -ENODEV);
	close(sock);
}

TEST_HARNESS_MAIN
