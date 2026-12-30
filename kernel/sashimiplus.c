// SPDX-License-Identifier: GPL-2.0
#include <linux/init.h>
#include <linux/kobject.h>
#include <linux/module.h>
#include <linux/sashimiplus.h>
#include <linux/sysfs.h>

bool sashimiplus_disable_thermal;
EXPORT_SYMBOL_GPL(sashimiplus_disable_thermal);

bool sashimiplus_disable_wifi_limit;
EXPORT_SYMBOL_GPL(sashimiplus_disable_wifi_limit);

bool sashimiplus_touch_boost;
EXPORT_SYMBOL_GPL(sashimiplus_touch_boost);
bool sashimiplus_modem_sleeper = true;
EXPORT_SYMBOL_GPL(sashimiplus_modem_sleeper);
bool sashimiplus_modem_batching = false;
EXPORT_SYMBOL_GPL(sashimiplus_modem_batching);
bool sashimiplus_cci_boost = false;
EXPORT_SYMBOL_GPL(sashimiplus_cci_boost);

void __weak sashimiplus_apply_touch_boost(bool enable)
{
}

void __weak mt_ppm_cpu_thermal_protect(unsigned int limited_power)
{
}

static ssize_t disable_thermal_show(struct kobject *kobj,
				    struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 READ_ONCE(sashimiplus_disable_thermal) ? 1 : 0);
}

static ssize_t disable_thermal_store(struct kobject *kobj,
				     struct kobj_attribute *attr,
				     const char *buf, size_t count)
{
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;

	WRITE_ONCE(sashimiplus_disable_thermal, val);
	if (val)
		mt_ppm_cpu_thermal_protect(0);
	return count;
}

static ssize_t disable_wifi_limit_show(struct kobject *kobj,
				       struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 READ_ONCE(sashimiplus_disable_wifi_limit) ? 1 : 0);
}

static ssize_t disable_wifi_limit_store(struct kobject *kobj,
					struct kobj_attribute *attr,
					const char *buf, size_t count)
{
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;

	WRITE_ONCE(sashimiplus_disable_wifi_limit, val);
	return count;
}

static ssize_t touch_boost_show(struct kobject *kobj,
				struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 READ_ONCE(sashimiplus_touch_boost) ? 1 : 0);
}

static ssize_t touch_boost_store(struct kobject *kobj,
				 struct kobj_attribute *attr,
				 const char *buf, size_t count)
{
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;

	WRITE_ONCE(sashimiplus_touch_boost, val);
	sashimiplus_apply_touch_boost(val);
	return count;
}

static struct kobj_attribute sashimiplus_thermal_attr =
	__ATTR_RW(disable_thermal);
static struct kobj_attribute sashimiplus_wifi_attr =
	__ATTR_RW(disable_wifi_limit);
static ssize_t wq_power_efficient_show(struct kobject *kobj,
				       struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 READ_ONCE(wq_power_efficient) ? 1 : 0);
}

static ssize_t wq_power_efficient_store(struct kobject *kobj,
					struct kobj_attribute *attr,
					const char *buf, size_t count)
{
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;

	WRITE_ONCE(wq_power_efficient, val ? 1 : 0);
	return count;
}

static struct kobj_attribute sashimiplus_touch_boost_attr =
	__ATTR_RW(touch_boost);
static ssize_t modem_sleeper_show(struct kobject *kobj,
				  struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 READ_ONCE(sashimiplus_modem_sleeper) ? 1 : 0);
}

static ssize_t modem_sleeper_store(struct kobject *kobj,
				   struct kobj_attribute *attr,
				   const char *buf, size_t count)
{
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;

	WRITE_ONCE(sashimiplus_modem_sleeper, val);
	return count;
}

static struct kobj_attribute sashimiplus_wq_pe_attr =
	__ATTR_RW(wq_power_efficient);
static ssize_t modem_batching_show(struct kobject *kobj,
				   struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 READ_ONCE(sashimiplus_modem_batching) ? 1 : 0);
}

static ssize_t modem_batching_store(struct kobject *kobj,
				    struct kobj_attribute *attr,
				    const char *buf, size_t count)
{
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;

	WRITE_ONCE(sashimiplus_modem_batching, val);
	return count;
}

static struct kobj_attribute sashimiplus_modem_sleeper_attr =
	__ATTR_RW(modem_sleeper);
static struct kobj_attribute sashimiplus_modem_batching_attr =
	__ATTR_RW(modem_batching);

static ssize_t cci_boost_show(struct kobject *kobj,
			      struct kobj_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n",
			 READ_ONCE(sashimiplus_cci_boost) ? 1 : 0);
}

static ssize_t cci_boost_store(struct kobject *kobj,
			       struct kobj_attribute *attr,
			       const char *buf, size_t count)
{
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;

	WRITE_ONCE(sashimiplus_cci_boost, val);
	return count;
}

static struct kobj_attribute sashimiplus_cci_boost_attr =
	__ATTR_RW(cci_boost);

static struct attribute *sashimiplus_attrs[] = {
	&sashimiplus_thermal_attr.attr,
	&sashimiplus_wifi_attr.attr,
	&sashimiplus_touch_boost_attr.attr,
	&sashimiplus_wq_pe_attr.attr,
	&sashimiplus_modem_sleeper_attr.attr,
	&sashimiplus_modem_batching_attr.attr,
	&sashimiplus_cci_boost_attr.attr,
	NULL,
};

static const struct attribute_group sashimiplus_attr_group = {
	.attrs = sashimiplus_attrs,
};

static int __init sashimiplus_sysfs_init(void)
{
	struct kobject *kobj;

	kobj = kobject_create_and_add("sashimiplus", kernel_kobj);
	if (!kobj)
		return -ENOMEM;

	if (sysfs_create_group(kobj, &sashimiplus_attr_group)) {
		kobject_put(kobj);
		return -ENOMEM;
	}
	return 0;
}
late_initcall(sashimiplus_sysfs_init);
