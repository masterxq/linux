/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Included before every gen4m source file.
 *
 * - Kernel API renames (4.15..7.1) as macros with the same semantics.
 * - Functions removed in 7.1 are only declared: a remaining call shows up
 *   as an undefined symbol in modpost instead of being replaced silently.
 */
#ifndef MTK_FULLBUILD_COMPAT_H
#define MTK_FULLBUILD_COMPAT_H

/* Renames with the same semantics */
#define from_timer(var, callback_timer, timer_fieldname) \
	timer_container_of(var, callback_timer, timer_fieldname)
#define del_timer(t)		timer_delete(t)
#define del_timer_sync(t)	timer_delete_sync(t)
#define ioremap_nocache(a, s)	ioremap(a, s)

/* Removed in 7.1: declared only, modpost reports any use as undefined */
struct net_device;
struct device_node;
void init_dummy_netdev(struct net_device *dev);
int of_get_named_gpio(const struct device_node *np, const char *list_name, int index);

/*
 * strncpy() is removed in 7.2. Replacement with the same semantics (pad the
 * rest with zeros, no terminator at full length), so gen4m behaves the same.
 */
#include <linux/version.h>
#if LINUX_VERSION_CODE >= KERNEL_VERSION(7, 2, 0)
#include <linux/types.h>
static inline char *lisbon_strncpy(char *dst, const char *src, size_t n)
{
	size_t i;

	for (i = 0; i < n && src[i]; i++)
		dst[i] = src[i];
	for (; i < n; i++)
		dst[i] = '\0';
	return dst;
}
#define strncpy(d, s, n)	lisbon_strncpy(d, s, n)
#endif

#endif
