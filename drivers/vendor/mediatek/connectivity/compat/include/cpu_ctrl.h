/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Minimal declarations for building gen4m without the vendor platform
 * drivers. Names and signatures follow the kernel-mtk 4.14 headers
 * (GPL-2.0, MediaTek); constant values are placeholders.
 */
#ifndef FB_CPU_CTRL_H
#define FB_CPU_CTRL_H
enum { CPU_KIR_PERF = 0, CPU_KIR_FPSGO, CPU_KIR_WIFI, CPU_MAX_KIR };
struct cpu_ctrl_data { int min; int max; };
int update_userlimit_cpu_freq(int kicker, int num_cluster, struct cpu_ctrl_data *freq_limit);
int update_userlimit_cpu_core(int kicker, int num_cluster, struct cpu_ctrl_data *core_limit);
#endif
