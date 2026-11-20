// SPDX-License-Identifier: GPL-2.0
/*
 * lisbon: module entry of the ECCCI port.
 *
 * The vendor tree is built into the 4.14 kernel and starts its parts from
 * initcalls (ccci_util subsys_initcall, ccci core subsys_initcall, modem
 * platform driver module_init). As one module they run here in the same
 * order. Loading the module does not start the modem: the start needs
 * CCCI_IOC_DO_START_MD from lisbon-mdinit.
 *
 * There is no module_exit: the vendor code has no teardown path, the module
 * stays until reboot. "lisbon-modem off" stops the modem through the FSM.
 */

#include <linux/module.h>

#include "lisbon_plat.h"

int ccci_util_init(void);
int ccci_init(void);
int modem_cd_init(void);

static int __init lisbon_eccci_init(void)
{
	int ret;

	lisbon_diag_init();
	lisbon_wwan_init();
	lisbon_tty_init();
	lisbon_diag_event("module load");
	ret = ccci_util_init();
	if (ret)
		return ret;
	ret = ccci_init();
	if (ret)
		return ret;
	return modem_cd_init();
}
module_init(lisbon_eccci_init);

MODULE_DESCRIPTION("MediaTek ECCCI modem driver (vendor 4.14 port) for MT6785 lisbon");
MODULE_LICENSE("GPL");
