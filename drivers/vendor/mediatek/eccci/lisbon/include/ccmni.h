/* SPDX-License-Identifier: GPL-2.0 */
/*
 * lisbon: placeholder for the vendor ccmni.h (network devices, stage M5).
 * Only struct ccmni_ch is needed by the port proxy; it is copied unchanged
 * from drivers/misc/mediatek/ccmni/ccmni.h of the vendor tree (GPL-2.0).
 */
#ifndef __LISBON_CCMNI_PLACEHOLDER_H__
#define __LISBON_CCMNI_PLACEHOLDER_H__

struct ccmni_ch {
	int		   rx;
	int		   rx_ack;
	int		   tx;
	int		   tx_ack;
	int		   dl_ack;
	int		   multiq;
};

#endif
