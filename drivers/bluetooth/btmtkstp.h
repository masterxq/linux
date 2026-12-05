/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek CONNAC1 consys Bluetooth driver (btmtkstp): parts shared between the HCI transport
 * (btmtkstp_main.c), the SCO packet interface (btmtkstp_sco.c) and the CVSD codec
 * (btmtkstp_cvsd.c).
 */

#ifndef __BTMTKSTP_H
#define __BTMTKSTP_H

#include <linux/types.h>

struct device;
struct hci_dev;
struct sk_buff;

#define BTMTKSTP_CVSD_TAPS	128

struct btmtkstp_cvsd_state {
	s32 acc;		/* accumulator (estimate), Q10 */
	s32 step;		/* step size, Q10 */
	u8 run;			/* last bits, for the step adaptation */
};

struct btmtkstp_cvsd_enc {
	struct btmtkstp_cvsd_state st;
	s16 x[BTMTKSTP_CVSD_TAPS / 8];	/* last 8 kHz input samples */
	unsigned int pos;
};

struct btmtkstp_cvsd_dec {
	struct btmtkstp_cvsd_state st;
	s16 y[BTMTKSTP_CVSD_TAPS];	/* last 64 kHz estimates */
	unsigned int pos;
};

void btmtkstp_cvsd_enc_init(struct btmtkstp_cvsd_enc *e);
void btmtkstp_cvsd_dec_init(struct btmtkstp_cvsd_dec *d);
void btmtkstp_cvsd_encode(struct btmtkstp_cvsd_enc *e, const s16 *in, unsigned int n, u8 *out);
void btmtkstp_cvsd_decode(struct btmtkstp_cvsd_dec *d, const u8 *in, unsigned int n, s16 *out);

struct btmtkstp_sco;

struct btmtkstp_sco *btmtkstp_sco_probe(struct device *dev, struct hci_dev *hdev);
void btmtkstp_sco_event(struct btmtkstp_sco *sco, const struct sk_buff *skb);
bool btmtkstp_sco_send(struct btmtkstp_sco *sco, struct sk_buff *skb);
void btmtkstp_sco_stop(struct btmtkstp_sco *sco);

#endif
