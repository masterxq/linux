// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests of the NCI core against a simulated NFC controller
 */

#include <kunit/test.h>
#include <linux/nfc.h>
#include <linux/skbuff.h>
#include <linux/workqueue.h>
#include <net/nfc/nci.h>
#include <net/nfc/nci_core.h>

#define NCI_TEST_MAX_FRAMES	10

struct nci_test_frame {
	const u8 *data;
	size_t len;
};

#define FRAME(...) {						\
	.data = (const u8[]){ __VA_ARGS__ },			\
	.len = sizeof((const u8[]){ __VA_ARGS__ }),		\
}

struct nci_test_ctrl {
	struct kunit *test;
	struct nci_dev *ndev;
	struct delayed_work down_work;
	bool v2;
	struct nci_test_frame init_rsp;
	/* Answer to NFCEE_DISCOVER_CMD, up to the first empty frame */
	struct nci_test_frame nfcee_answer[NCI_TEST_MAX_FRAMES];

	/* Recorded payloads */
	int num_nfcee_cmds;
	u8 nfcee_cmd[4];
	int nfcee_cmd_len;
	u8 map_cmd[32];
	int map_cmd_len;
	int num_se_callbacks;
	int num_discover_cmds;
	u8 discover_cmd[16];
	int discover_cmd_len;
	bool discover_fails;
	bool powered;
	bool open_fails;
};

static const struct nci_test_frame reset_rsp_v1 =
	FRAME(0x40, 0x00, 0x03, 0x00, 0x10, 0x01);
static const struct nci_test_frame reset_rsp_v2 =
	FRAME(0x40, 0x00, 0x01, 0x00);
/* NCI 2.0, manufacturer 0x04 with specific information 11 22 33 44 */
static const struct nci_test_frame reset_ntf_v2 =
	FRAME(0x60, 0x00, 0x09, 0x02, 0x01, 0x20, 0x04,
	      0x04, 0x11, 0x22, 0x33, 0x44);
static const struct nci_test_frame map_rsp = FRAME(0x41, 0x00, 0x01, 0x00);
static const struct nci_test_frame discover_rsp = FRAME(0x41, 0x03, 0x01, 0x00);
static const struct nci_test_frame discover_rsp_failed =
	FRAME(0x41, 0x03, 0x01, 0x03);
/* An NFC-A card with ISO-DEP: ID 1, interface 02, ATQA 0344, UID, SAK 20, ATS */
static const struct nci_test_frame activated_ntf =
	FRAME(0x61, 0x05, 0x18, 0x01, 0x02, 0x04, 0x00, 0xff, 0x01,
	      0x09, 0x44, 0x03, 0x04, 0x08, 0x01, 0x02, 0x03, 0x01, 0x20,
	      0x00, 0x00, 0x00, 0x04, 0x03, 0x78, 0x80, 0x70);

/* RF interfaces 01, 80, 81, 82, 02, 03 */
static const struct nci_test_frame init_rsp_v1 =
	FRAME(0x40, 0x01, 0x17, 0x00, 0x02, 0x0e, 0x02, 0x00,
	      0x06, 0x01, 0x80, 0x81, 0x82, 0x02, 0x03,
	      0x02, 0xc8, 0x00, 0xff, 0x10, 0x00, 0x04, 0x44, 0x33, 0x22, 0x11);

/* The same interfaces, 01 with one and 80 with two extensions */
static const struct nci_test_frame init_rsp_v2 =
	FRAME(0x40, 0x01, 0x1d, 0x00, 0x1a, 0x7e, 0x06, 0x00,
	      0x02, 0x92, 0x04, 0xff, 0xff, 0x01, 0x00, 0x40,
	      0x06, 0x01, 0x01, 0x00, 0x80, 0x02, 0x02, 0x03,
	      0x81, 0x00, 0x82, 0x00, 0x02, 0x00, 0x03, 0x00);

static void nci_test_reply(struct nci_test_ctrl *ctrl,
			   const struct nci_test_frame *frame)
{
	struct sk_buff *skb = alloc_skb(frame->len, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(ctrl->test, skb);
	skb_put_data(skb, frame->data, frame->len);
	nci_recv_frame(ctrl->ndev, skb);
}

static int nci_test_open(struct nci_dev *ndev)
{
	struct nci_test_ctrl *ctrl = nci_get_drvdata(ndev);

	if (ctrl->open_fails)
		return -EIO;
	ctrl->powered = true;

	return 0;
}

static int nci_test_close(struct nci_dev *ndev)
{
	struct nci_test_ctrl *ctrl = nci_get_drvdata(ndev);

	ctrl->powered = false;

	return 0;
}

static int nci_test_send(struct nci_dev *ndev, struct sk_buff *skb)
{
	struct nci_test_ctrl *ctrl = nci_get_drvdata(ndev);
	const u8 *payload = skb->data + NCI_CTRL_HDR_SIZE;
	int plen = nci_plen(skb->data);
	int i;

	switch (nci_opcode(skb->data)) {
	case NCI_OP_CORE_RESET_CMD:
		if (ctrl->v2) {
			nci_test_reply(ctrl, &reset_rsp_v2);
			nci_test_reply(ctrl, &reset_ntf_v2);
		} else {
			nci_test_reply(ctrl, &reset_rsp_v1);
		}
		break;

	case NCI_OP_CORE_INIT_CMD:
		nci_test_reply(ctrl, &ctrl->init_rsp);
		break;

	case NCI_OP_RF_DISCOVER_MAP_CMD:
		ctrl->map_cmd_len = plen;
		memcpy(ctrl->map_cmd, payload,
		       min_t(int, plen, sizeof(ctrl->map_cmd)));
		nci_test_reply(ctrl, &map_rsp);
		break;

	case NCI_OP_NFCEE_DISCOVER_CMD:
		ctrl->num_nfcee_cmds++;
		ctrl->nfcee_cmd_len = plen;
		memcpy(ctrl->nfcee_cmd, payload,
		       min_t(int, plen, sizeof(ctrl->nfcee_cmd)));
		for (i = 0; i < NCI_TEST_MAX_FRAMES; i++) {
			if (!ctrl->nfcee_answer[i].len)
				break;
			nci_test_reply(ctrl, &ctrl->nfcee_answer[i]);
		}
		break;

	case NCI_OP_RF_DISCOVER_CMD:
		ctrl->num_discover_cmds++;
		ctrl->discover_cmd_len = plen;
		memcpy(ctrl->discover_cmd, payload,
		       min_t(int, plen, sizeof(ctrl->discover_cmd)));
		nci_test_reply(ctrl, ctrl->discover_fails ?
			       &discover_rsp_failed : &discover_rsp);
		break;

	default:
		KUNIT_FAIL(ctrl->test, "unexpected command %*ph",
			   (int)skb->len, skb->data);
	}

	consume_skb(skb);

	return 0;
}

static int nci_test_discover_se(struct nci_dev *ndev)
{
	struct nci_test_ctrl *ctrl = nci_get_drvdata(ndev);

	ctrl->num_se_callbacks++;

	return 0;
}

static const struct nci_ops nci_test_ops = {
	.open = nci_test_open,
	.close = nci_test_close,
	.send = nci_test_send,
	.discover_se = nci_test_discover_se,
};

static int nci_test_up(struct nci_test_ctrl *ctrl)
{
	struct nfc_dev *nfc_dev = ctrl->ndev->nfc_dev;

	return nfc_dev->ops->dev_up(nfc_dev);
}

static void nci_test_down(struct nci_test_ctrl *ctrl)
{
	struct nfc_dev *nfc_dev = ctrl->ndev->nfc_dev;

	nfc_dev->ops->dev_down(nfc_dev);
}

static void nci_test_down_work(struct work_struct *work)
{
	nci_test_down(container_of(to_delayed_work(work),
				   struct nci_test_ctrl, down_work));
}

static int nci_test_init(struct kunit *test)
{
	struct nci_test_ctrl *ctrl;
	int r;

	ctrl = kunit_kzalloc(test, sizeof(*ctrl), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctrl);
	ctrl->test = test;
	INIT_DELAYED_WORK(&ctrl->down_work, nci_test_down_work);

	/* Every test runs for NCI 1.x and for NCI 2.0 */
	ctrl->v2 = *(const bool *)test->param_value;
	ctrl->init_rsp = ctrl->v2 ? init_rsp_v2 : init_rsp_v1;

	ctrl->ndev = nci_allocate_device(&nci_test_ops, NFC_PROTO_ISO14443_MASK,
					 0, 0);
	KUNIT_ASSERT_NOT_NULL(test, ctrl->ndev);
	nci_set_drvdata(ctrl->ndev, ctrl);

	r = nci_register_device(ctrl->ndev);
	if (r) {
		nci_free_device(ctrl->ndev);
		KUNIT_ASSERT_EQ(test, r, 0);
	}

	test->priv = ctrl;
	KUNIT_ASSERT_EQ(test, nci_test_up(ctrl), 0);

	return 0;
}

static void nci_test_exit(struct kunit *test)
{
	struct nci_test_ctrl *ctrl = test->priv;

	if (!ctrl)
		return;

	cancel_delayed_work_sync(&ctrl->down_work);
	nci_unregister_device(ctrl->ndev);
	nci_free_device(ctrl->ndev);
}

static int nci_test_discover(struct nci_test_ctrl *ctrl)
{
	return nci_nfcee_discover(ctrl->ndev,
				  NCI_NFCEE_DISCOVERY_ACTION_ENABLE);
}

static void nci_test_capabilities(struct kunit *test)
{
	static const u8 interfaces[] = { 0x01, 0x80, 0x81, 0x82, 0x02, 0x03 };
	struct nci_test_ctrl *ctrl = test->priv;
	struct nci_dev *ndev = ctrl->ndev;

	KUNIT_EXPECT_EQ(test, ndev->nci_ver, ctrl->v2 ? 0x20 : 0x10);
	KUNIT_EXPECT_EQ(test, ndev->manufact_id, 0x04);
	KUNIT_EXPECT_EQ(test, ndev->nfcc_features,
			ctrl->v2 ? 0x00067e1a : 0x00020e02);
	KUNIT_EXPECT_EQ(test, ndev->max_logical_connections, 0x02);
	KUNIT_EXPECT_EQ(test, ndev->max_routing_table_size,
			ctrl->v2 ? 0x0492 : 0x00c8);
	KUNIT_EXPECT_EQ(test, ndev->max_ctrl_pkt_payload_len, 0xff);
	KUNIT_ASSERT_EQ(test, ndev->num_supported_rf_interfaces,
			ARRAY_SIZE(interfaces));
	KUNIT_EXPECT_MEMEQ(test, ndev->supported_rf_interfaces, interfaces,
			   sizeof(interfaces));
}

/* ISO-DEP and NFC-DEP are mapped even if other interfaces come first */
static void nci_test_discover_map(struct kunit *test)
{
	static const u8 map[] = { 0x02, 0x04, 0x03, 0x02, 0x05, 0x03, 0x03 };
	struct nci_test_ctrl *ctrl = test->priv;

	KUNIT_ASSERT_EQ(test, ctrl->map_cmd_len, sizeof(map));
	KUNIT_EXPECT_MEMEQ(test, ctrl->map_cmd, map, sizeof(map));
}

static void nci_test_nfcee_command(struct kunit *test)
{
	struct nci_test_ctrl *ctrl = test->priv;
	struct nci_test_frame none = FRAME(0x42, 0x00, 0x02, 0x00, 0x00);

	ctrl->nfcee_answer[0] = none;
	KUNIT_EXPECT_EQ(test, nci_test_discover(ctrl), 0);
	KUNIT_EXPECT_EQ(test, ctrl->num_nfcee_cmds, 1);
	KUNIT_EXPECT_EQ(test, ctrl->ndev->num_nfcee, 0);

	if (ctrl->v2) {
		KUNIT_EXPECT_EQ(test, ctrl->nfcee_cmd_len, 0);
	} else {
		KUNIT_EXPECT_EQ(test, ctrl->nfcee_cmd_len, 1);
		KUNIT_EXPECT_EQ(test, ctrl->nfcee_cmd[0], 1);
	}
}

/* Only NCI 1.x can disable the discovery */
static void nci_test_nfcee_disable(struct kunit *test)
{
	struct nci_test_ctrl *ctrl = test->priv;
	struct nci_test_frame none = FRAME(0x42, 0x00, 0x02, 0x00, 0x00);
	int r;

	ctrl->nfcee_answer[0] = none;
	r = nci_nfcee_discover(ctrl->ndev, NCI_NFCEE_DISCOVERY_ACTION_DISABLE);

	if (ctrl->v2) {
		KUNIT_EXPECT_EQ(test, r, -EOPNOTSUPP);
		KUNIT_EXPECT_EQ(test, ctrl->num_nfcee_cmds, 0);
	} else {
		KUNIT_EXPECT_EQ(test, r, 0);
		KUNIT_EXPECT_EQ(test, ctrl->nfcee_cmd[0], 0);
	}
}

static void nci_test_nfcee_one(struct kunit *test)
{
	struct nci_test_ctrl *ctrl = test->priv;
	struct nci_test_frame answer[] = {
		FRAME(0x42, 0x00, 0x02, 0x00, 0x01),
		FRAME(0x62, 0x00, 0x05, 0x01, 0x01, 0x01, 0x01, 0x00),
	};
	struct nci_dev *ndev = ctrl->ndev;

	memcpy(ctrl->nfcee_answer, answer, sizeof(answer));
	KUNIT_EXPECT_EQ(test, nci_test_discover(ctrl), 0);
	KUNIT_ASSERT_EQ(test, ndev->num_nfcee, 1);
	KUNIT_EXPECT_EQ(test, ndev->nfcee[0].status, NCI_NFCEE_STATUS_DISABLED);
	KUNIT_EXPECT_EQ(test, ndev->nfcee[0].num_protocols, 1);
	KUNIT_EXPECT_EQ(test, ndev->nfcee[0].protocols[0],
			NCI_NFCEE_INTERFACE_HCI_ACCESS);
	KUNIT_EXPECT_EQ(test, ndev->hci_dev->nfcee_id, 0x01);
}

/* A repeated ID is no further NFCEE, the HCI access is not the last one */
static void nci_test_nfcee_many(struct kunit *test)
{
	struct nci_test_ctrl *ctrl = test->priv;
	struct nci_test_frame answer[] = {
		FRAME(0x42, 0x00, 0x02, 0x00, 0x03),
		FRAME(0x62, 0x00, 0x05, 0x01, 0x00, 0x01, 0x01, 0x00),
		FRAME(0x62, 0x00, 0x06, 0x10, 0x01, 0x02, 0x00, 0x03, 0x00),
		FRAME(0x62, 0x00, 0x06, 0x10, 0x00, 0x02, 0x00, 0x03, 0x00),
		FRAME(0x62, 0x00, 0x04, 0x20, 0x02, 0x00, 0x00),
	};
	struct nci_dev *ndev = ctrl->ndev;

	memcpy(ctrl->nfcee_answer, answer, sizeof(answer));
	KUNIT_EXPECT_EQ(test, nci_test_discover(ctrl), 0);
	KUNIT_ASSERT_EQ(test, ndev->num_nfcee, 3);
	KUNIT_EXPECT_EQ(test, ndev->nfcee[1].id, 0x10);
	KUNIT_EXPECT_EQ(test, ndev->nfcee[1].status, NCI_NFCEE_STATUS_ENABLED);
	KUNIT_EXPECT_EQ(test, ndev->nfcee[1].num_protocols, 2);
	KUNIT_EXPECT_EQ(test, ndev->nfcee[1].protocols[1],
			NCI_NFCEE_INTERFACE_TRANSPARENT);
	KUNIT_EXPECT_EQ(test, ndev->nfcee[2].status,
			NCI_NFCEE_STATUS_UNRESPONSIVE);
	KUNIT_EXPECT_EQ(test, ndev->hci_dev->nfcee_id, 0x01);
}

static void nci_test_nfcee_error(struct kunit *test)
{
	struct nci_test_ctrl *ctrl = test->priv;
	struct nfc_dev *nfc_dev = ctrl->ndev->nfc_dev;
	struct nci_test_frame rejected = FRAME(0x42, 0x00, 0x02, 0x01, 0x00);

	ctrl->nfcee_answer[0] = rejected;
	KUNIT_EXPECT_LT(test, nci_test_discover(ctrl), 0);

	/* The driver must not take a failed discovery for an empty one */
	KUNIT_EXPECT_LT(test, nfc_dev->ops->discover_se(nfc_dev), 0);
	KUNIT_EXPECT_EQ(test, ctrl->num_se_callbacks, 0);
}

/* One announced NFCEE is missing, another notification is cut off */
static void nci_test_nfcee_missing(struct kunit *test)
{
	struct nci_test_ctrl *ctrl = test->priv;
	struct nci_test_frame answer[] = {
		FRAME(0x42, 0x00, 0x02, 0x00, 0x02),
		FRAME(0x62, 0x00, 0x05, 0x01, 0x00, 0x01, 0x01, 0x00),
		FRAME(0x62, 0x00, 0x03, 0x10, 0x00, 0x05),
	};

	memcpy(ctrl->nfcee_answer, answer, sizeof(answer));
	KUNIT_EXPECT_EQ(test, nci_test_discover(ctrl), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, ctrl->ndev->num_nfcee, 1);
}

/* Switching off ends a waiting discovery, the next one starts afresh */
static void nci_test_nfcee_abort(struct kunit *test)
{
	struct nci_test_ctrl *ctrl = test->priv;
	struct nci_test_frame waiting[] = {
		FRAME(0x42, 0x00, 0x02, 0x00, 0x02),
		FRAME(0x62, 0x00, 0x05, 0x01, 0x00, 0x01, 0x01, 0x00),
	};
	struct nci_test_frame none = FRAME(0x42, 0x00, 0x02, 0x00, 0x00);

	memcpy(ctrl->nfcee_answer, waiting, sizeof(waiting));
	schedule_delayed_work(&ctrl->down_work, msecs_to_jiffies(100));
	KUNIT_EXPECT_EQ(test, nci_test_discover(ctrl), -ENODEV);
	flush_delayed_work(&ctrl->down_work);
	KUNIT_EXPECT_EQ(test, nci_test_discover(ctrl), -ENETDOWN);

	KUNIT_ASSERT_EQ(test, nci_test_up(ctrl), 0);
	memset(ctrl->nfcee_answer, 0, sizeof(ctrl->nfcee_answer));
	ctrl->nfcee_answer[0] = none;
	KUNIT_EXPECT_EQ(test, nci_test_discover(ctrl), 0);
	KUNIT_EXPECT_EQ(test, ctrl->ndev->num_nfcee, 0);
}

/* A late notification updates the list but completes no other request */
static void nci_test_nfcee_unsolicited(struct kunit *test)
{
	const struct nci_test_frame ntf =
		FRAME(0x62, 0x00, 0x04, 0x20, 0x00, 0x00, 0x00);
	struct nci_test_ctrl *ctrl = test->priv;
	struct nci_dev *ndev = ctrl->ndev;

	mutex_lock(&ndev->req_lock);
	reinit_completion(&ndev->req_completion);
	ndev->req_status = NCI_REQ_PEND;
	nci_test_reply(ctrl, &ntf);
	flush_workqueue(ndev->rx_wq);
	KUNIT_EXPECT_EQ(test, ndev->req_status, NCI_REQ_PEND);
	ndev->req_status = 0;
	mutex_unlock(&ndev->req_lock);

	KUNIT_EXPECT_EQ(test, ndev->num_nfcee, 1);
}

static void nci_test_start_poll(struct kunit *test, struct nci_test_ctrl *ctrl)
{
	struct nfc_dev *nfc_dev = ctrl->ndev->nfc_dev;

	KUNIT_ASSERT_EQ(test, nfc_dev->ops->start_poll(nfc_dev,
						       NFC_PROTO_ISO14443_MASK,
						       0), 0);
	nfc_dev->polling = true;
}

/* The controller is off during the sleep and comes back as it was */
static void nci_test_suspend_idle(struct kunit *test)
{
	struct nci_test_ctrl *ctrl = test->priv;

	nci_suspend(ctrl->ndev);
	KUNIT_EXPECT_FALSE(test, ctrl->powered);
	nci_resume(ctrl->ndev);
	KUNIT_EXPECT_TRUE(test, ctrl->powered);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctrl->ndev->state), NCI_IDLE);

	/* one switched off before stays off */
	nci_test_down(ctrl);
	nci_suspend(ctrl->ndev);
	nci_resume(ctrl->ndev);
	KUNIT_EXPECT_FALSE(test, ctrl->powered);

	KUNIT_EXPECT_EQ(test, ctrl->num_discover_cmds, 0);
}

static void nci_test_suspend_polling(struct kunit *test)
{
	struct nci_test_ctrl *ctrl = test->priv;
	u8 cmd[sizeof(ctrl->discover_cmd)];

	nci_test_start_poll(test, ctrl);
	memcpy(cmd, ctrl->discover_cmd, sizeof(cmd));
	memset(ctrl->discover_cmd, 0, sizeof(cmd));

	nci_suspend(ctrl->ndev);
	KUNIT_EXPECT_FALSE(test, ctrl->powered);

	nci_resume(ctrl->ndev);
	KUNIT_EXPECT_EQ(test, ctrl->num_discover_cmds, 2);
	KUNIT_EXPECT_MEMEQ(test, ctrl->discover_cmd, cmd, sizeof(cmd));
	KUNIT_EXPECT_EQ(test, atomic_read(&ctrl->ndev->state), NCI_DISCOVERY);
	KUNIT_EXPECT_TRUE(test, ctrl->ndev->nfc_dev->polling);

	/* only once per sleep */
	nci_resume(ctrl->ndev);
	KUNIT_EXPECT_EQ(test, ctrl->num_discover_cmds, 2);
}

/* A card in the field is lost, finding one had ended the polling */
static void nci_test_suspend_target(struct kunit *test)
{
	struct nci_test_ctrl *ctrl = test->priv;
	struct nfc_dev *nfc_dev = ctrl->ndev->nfc_dev;

	nci_test_start_poll(test, ctrl);
	nci_test_reply(ctrl, &activated_ntf);
	flush_workqueue(ctrl->ndev->rx_wq);
	KUNIT_ASSERT_EQ(test, nfc_dev->n_targets, 1);

	nci_suspend(ctrl->ndev);
	KUNIT_EXPECT_FALSE(test, ctrl->powered);
	KUNIT_EXPECT_EQ(test, nfc_dev->n_targets, 0);

	nci_resume(ctrl->ndev);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctrl->ndev->state), NCI_IDLE);
	KUNIT_EXPECT_EQ(test, ctrl->num_discover_cmds, 1);
}

/* User space can start again after a failure */
static void nci_test_resume_failed(struct kunit *test)
{
	struct nci_test_ctrl *ctrl = test->priv;
	struct nfc_dev *nfc_dev = ctrl->ndev->nfc_dev;

	nci_test_start_poll(test, ctrl);
	nci_suspend(ctrl->ndev);
	ctrl->discover_fails = true;
	nci_resume(ctrl->ndev);
	KUNIT_EXPECT_FALSE(test, nfc_dev->polling);

	ctrl->discover_fails = false;
	nci_test_start_poll(test, ctrl);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctrl->ndev->state), NCI_DISCOVERY);

	nfc_dev->dev_up = true;
	nci_suspend(ctrl->ndev);
	ctrl->open_fails = true;
	nci_resume(ctrl->ndev);
	KUNIT_EXPECT_FALSE(test, nfc_dev->dev_up);
	KUNIT_EXPECT_FALSE(test, nfc_dev->polling);

	ctrl->open_fails = false;
	KUNIT_EXPECT_EQ(test, nci_test_up(ctrl), 0);
}

static const bool nci_test_versions[] = { false, true };

static void nci_test_version_desc(const bool *v2, char *desc)
{
	strscpy(desc, *v2 ? "NCI 2.0" : "NCI 1.x", KUNIT_PARAM_DESC_SIZE);
}

KUNIT_ARRAY_PARAM(nci_test_version, nci_test_versions, nci_test_version_desc);

static struct kunit_case nci_test_cases[] = {
	KUNIT_CASE_PARAM(nci_test_capabilities, nci_test_version_gen_params),
	KUNIT_CASE_PARAM(nci_test_discover_map, nci_test_version_gen_params),
	KUNIT_CASE_PARAM(nci_test_nfcee_command, nci_test_version_gen_params),
	KUNIT_CASE_PARAM(nci_test_nfcee_disable, nci_test_version_gen_params),
	KUNIT_CASE_PARAM(nci_test_nfcee_one, nci_test_version_gen_params),
	KUNIT_CASE_PARAM(nci_test_nfcee_many, nci_test_version_gen_params),
	KUNIT_CASE_PARAM(nci_test_nfcee_error, nci_test_version_gen_params),
	KUNIT_CASE_PARAM_ATTR(nci_test_nfcee_missing,
			      nci_test_version_gen_params,
			      { .speed = KUNIT_SPEED_SLOW }),
	KUNIT_CASE_PARAM(nci_test_nfcee_abort, nci_test_version_gen_params),
	KUNIT_CASE_PARAM(nci_test_nfcee_unsolicited,
			 nci_test_version_gen_params),
	KUNIT_CASE_PARAM(nci_test_suspend_idle, nci_test_version_gen_params),
	KUNIT_CASE_PARAM(nci_test_suspend_polling, nci_test_version_gen_params),
	KUNIT_CASE_PARAM(nci_test_suspend_target, nci_test_version_gen_params),
	KUNIT_CASE_PARAM(nci_test_resume_failed, nci_test_version_gen_params),
	{}
};

static struct kunit_suite nci_test_suite = {
	.name = "nci",
	.init = nci_test_init,
	.exit = nci_test_exit,
	.test_cases = nci_test_cases,
};

kunit_test_suite(nci_test_suite);

MODULE_DESCRIPTION("KUnit tests for the NCI core");
MODULE_LICENSE("GPL");
