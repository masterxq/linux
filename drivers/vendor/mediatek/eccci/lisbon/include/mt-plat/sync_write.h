/* SPDX-License-Identifier: GPL-2.0 */
/* lisbon: register writes followed by a barrier, as in the vendor header */
#ifndef __LISBON_SYNC_WRITE_H__
#define __LISBON_SYNC_WRITE_H__
#include <linux/io.h>

#define mt_reg_sync_writel(v, a) do { writel((v), (void __iomem *)(a)); mb(); } while (0)
#define mt_reg_sync_writew(v, a) do { writew((v), (void __iomem *)(a)); mb(); } while (0)
#define mt_reg_sync_writeb(v, a) do { writeb((v), (void __iomem *)(a)); mb(); } while (0)

#endif
