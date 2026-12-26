/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __PHY_MTK_TPHY_H
#define __PHY_MTK_TPHY_H

/**
 * enum mtk_tphy_usb_submode - submodes of PHY_MODE_USB_DEVICE for a USB2 port
 * @MTK_TPHY_USB_DEFAULT: device role, the data lines are left alone
 * @MTK_TPHY_USB_LINES_RELEASE: stop driving the data lines and connect the PHY
 * @MTK_TPHY_USB_BC12_DETECT: disconnect the PHY from the data lines, so that its
 *	pull-up on D+ does not disturb the BC1.2 detection of another chip
 * @MTK_TPHY_USB_HVDCP_DETECT: D+ at 3.3 V, D- pulled down. phy_set_mode_ext()
 *	returns -ENODEV and releases the lines if D- follows D+, that is if the
 *	source keeps them shorted and is no high voltage charging port.
 * @MTK_TPHY_USB_HVDCP_9V: D+ at 3.3 V, D- at about 0.6 V: ask for 9 V
 *
 * The last three stay in effect until MTK_TPHY_USB_LINES_RELEASE and USB does
 * not work meanwhile. The HVDCP levels are only for a dedicated charging port.
 */
enum mtk_tphy_usb_submode {
	MTK_TPHY_USB_DEFAULT,
	MTK_TPHY_USB_LINES_RELEASE,
	MTK_TPHY_USB_BC12_DETECT,
	MTK_TPHY_USB_HVDCP_DETECT,
	MTK_TPHY_USB_HVDCP_9V,
};

#endif
