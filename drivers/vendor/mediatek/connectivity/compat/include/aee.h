/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Minimal declarations for building gen4m without the vendor platform
 * drivers. Names and signatures follow the kernel-mtk 4.14 headers
 * (GPL-2.0, MediaTek); constant values are placeholders.
 */
#ifndef FB_AEE_H
#define FB_AEE_H
#define DB_OPT_DEFAULT		(0)
#define DB_OPT_FTRACE		(1<<0)
#define DB_OPT_WCN_ISSUE_INFO	(1<<19)
void aee_kernel_exception_api_func(const char *file, const int line,
		const int db_opt, const char *module, const char *msg, ...);
void aee_kernel_warning_api_func(const char *file, const int line,
		const int db_opt, const char *module, const char *msg, ...);
void aee_kernel_reminding_api(const char *file, const int line,
		const int db_opt, const char *module, const char *msg, ...);
void aed_combo_exception_api(const int *log, int log_size, const int *phy,
		int phy_size, const char *detail, const int db_opt);
#define aee_kernel_exception(module, msg...) \
	aee_kernel_exception_api_func(__FILE__, __LINE__, DB_OPT_DEFAULT, module, msg)
#define aee_kernel_warning(module, msg...) \
	aee_kernel_warning_api_func(__FILE__, __LINE__, DB_OPT_DEFAULT, module, msg)
#define aee_kernel_exception_api(file, line, db_opt, module, msg...) \
	aee_kernel_exception_api_func(file, line, db_opt, module, msg)
#define aee_kernel_warning_api(file, line, db_opt, module, msg...) \
	aee_kernel_warning_api_func(file, line, db_opt, module, msg)
#define aee_kernel_reminding(module, msg...) \
	aee_kernel_reminding_api(__FILE__, __LINE__, DB_OPT_DEFAULT, module, msg)
#define aed_combo_exception(log, log_size, phy, phy_size, detail) \
	aed_combo_exception_api(log, log_size, phy, phy_size, detail, DB_OPT_DEFAULT)
#endif
