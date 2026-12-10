#ifndef __KSU_H_KLOG
#define __KSU_H_KLOG
#include <linux/version.h>

#if LINUX_VERSION_CODE < KERNEL_VERSION(3, 10, 0)
#include <stdarg.h>
#include <linux/linkage.h>
#endif

#include <linux/printk.h>

#ifdef pr_fmt
#undef pr_fmt
#define pr_fmt(fmt) "KernelSU: " fmt
#endif

#ifndef CONFIG_KSU_DEBUG
#undef pr_info
#define pr_info(fmt, ...) no_printk(pr_fmt(fmt), ##__VA_ARGS__)
#endif

#endif
