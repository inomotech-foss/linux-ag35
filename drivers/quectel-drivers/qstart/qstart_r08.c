/*
 * Restore flags in the R08 sys_rev layout, as read by the EVD bootloader.
 *
 * Partitions are restored from their backup partition (b_system, b_modem,
 * ...) on the next boot. Partitions without a backup are never touched.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 and
 * only version 2 as published by the Free Software Foundation.
 */

#include <linux/fs.h>
#include <linux/kernel.h>
#include <linux/mtd/mtd.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/proc_fs.h>
#include <linux/reboot.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>

#include "qstart_layout.h"

#define R08_DATA_MAGIC1		0x5F3759DF
#define R08_DATA_MAGIC2		0x43A2E930
#define R08_PARTITIONS		12
#define R08_NAME_LEN		12
#define R08_CRASH_SLOTS		12
#define R08_EFS2_RESTORE	0x10

#define R08_IOCTL_GET_INFO	0x00060001
#define R08_IOCTL_SET_INFO	0x00060002

struct r08_partition_info {
	char name[R08_NAME_LEN];
	char restore_name[R08_NAME_LEN];
	u64 total_size;
	u32 mtd_num;
	u32 restore_flag;
	u32 restore_times;
	u32 backup_times;
	u32 crash[R08_CRASH_SLOTS];
};

struct r08_restore_counters {
	u32 restore_flag;
	u32 restore_times;
	u32 backup_times;
	u32 crash[10];
};

struct r08_backup_info {
	u32 magic1;
	u32 magic2;
	struct r08_restore_counters cefs;
	struct r08_restore_counters linuxfs;
	struct r08_restore_counters modem;
	u32 image_restoring_flag;
	u32 reserved1;
	u32 reserved2[100];
	u32 data_magic1;
	u32 data_magic2;
	struct r08_partition_info partitions[R08_PARTITIONS];
};

/* The ioctl payload, a pointer array in the original definition. */
struct r08_restore_request {
	char partition_name[64 * sizeof(char *)];
	int crash_where;
};

static const struct {
	const char *name;
	const char *restore_name;
} r08_partitions[] = {
	{ "modem", "b_modem" },
	{ "b_modem", "modem" },
	{ "system", "b_system" },
	{ "b_system", "system" },
	{ "oemapp", "b_oemapp" },
	{ "b_oemapp", "oemapp" },
	{ "userdata", "" },
	{ "persist", "" },
	{ "quecrw", "" },
	{ "boot", "b_boot" },
	{ "b_boot", "boot" },
};

static DEFINE_MUTEX(r08_ioctl_lock);

static void r08_refresh_partitions(struct r08_backup_info *info)
{
	struct mtd_info *mtd;
	int i;

	for (i = 0; i < R08_PARTITIONS; i++) {
		struct r08_partition_info *p = &info->partitions[i];

		memset(p->name, 0, sizeof(p->name));
		memset(p->restore_name, 0, sizeof(p->restore_name));
		p->mtd_num = 0;
		p->total_size = 0;
		if (i >= ARRAY_SIZE(r08_partitions))
			continue;

		strlcpy(p->name, r08_partitions[i].name, sizeof(p->name));
		strlcpy(p->restore_name, r08_partitions[i].restore_name,
			sizeof(p->restore_name));
		mtd = get_mtd_device_nm(p->name);
		if (IS_ERR(mtd))
			continue;
		p->mtd_num = mtd->index;
		p->total_size = mtd->size;
		put_mtd_device(mtd);
	}
}

static struct r08_partition_info *r08_find(struct r08_backup_info *info,
					   const char *name, int mtd_num)
{
	struct mtd_info *mtd;
	int i;

	for (i = 0; i < ARRAY_SIZE(r08_partitions); i++) {
		struct r08_partition_info *p = &info->partitions[i];

		if (name[0] ? strcmp(p->name, name) : p->mtd_num != mtd_num)
			continue;
		mtd = get_mtd_device_nm(p->name);
		if (IS_ERR(mtd))
			continue;
		put_mtd_device(mtd);
		return p;
	}
	return NULL;
}

static int r08_write_flag(struct mtd_info *mtd, const char *name, int mtd_num,
			  int where)
{
	struct r08_partition_info *part;
	struct r08_backup_info *info;
	bool update = false;
	loff_t addr;
	u8 *page;
	int err = 0;

	page = qstart_read_info(mtd, &addr);
	if (!page)
		return -ENOMEM;

	info = (struct r08_backup_info *)page;
	if (info->magic1 != QSTART_BACKUP_MAGIC1 ||
	    info->magic2 != QSTART_BACKUP_MAGIC2)
		memset(info, 0, sizeof(*info));

	if (info->linuxfs.backup_times == QSTART_RESTORE_DISABLED) {
		pr_info("qstart: restore disabled, not restoring %s\n", name);
		goto out;
	}

	r08_refresh_partitions(info);
	info->magic1 = QSTART_BACKUP_MAGIC1;
	info->magic2 = QSTART_BACKUP_MAGIC2;
	info->data_magic1 = R08_DATA_MAGIC1;
	info->data_magic2 = R08_DATA_MAGIC2;

	if (!strcmp(name, "efs2")) {
		info->cefs.restore_flag = R08_EFS2_RESTORE;
		update = true;
	}

	part = r08_find(info, name, mtd_num);
	if (part && !part->restore_name[0]) {
		pr_info("qstart: %s has no backup, skip restore\n", part->name);
		goto out;
	}
	if (part) {
		part->restore_flag = 1;
		part->crash[where]++;
		update = true;
	}

	if (!update)
		goto out;

	err = qstart_write_info(mtd, addr, page);
	if (err) {
		pr_err("qstart: writing the restore flag failed: %d\n", err);
		goto out;
	}
	pr_info("qstart: restore flag set, rebooting\n");
	err = 1;
out:
	kfree(page);
	return err;
}

unsigned int quectel_r08_set_restore_flag(const char *name, int mtd_num,
					  int where)
{
	struct mtd_info *mtd;
	int ret;

	if (where < 0 || where >= R08_CRASH_SLOTS)
		where = 0;

	mtd = get_mtd_device_nm("sys_rev");
	if (IS_ERR(mtd)) {
		pr_err("qstart: no sys_rev partition\n");
		return 0;
	}
	ret = r08_write_flag(mtd, name, mtd_num, where);
	put_mtd_device(mtd);

	if (ret == 1)
		machine_restart(NULL);
	return 0;
}

static int r08_read_info(struct r08_backup_info *info)
{
	struct mtd_info *mtd;
	loff_t addr;
	u8 *page;

	mtd = get_mtd_device_nm("sys_rev");
	if (IS_ERR(mtd))
		return -ENODEV;
	page = qstart_read_info(mtd, &addr);
	put_mtd_device(mtd);
	if (!page)
		return -ENOMEM;

	memcpy(info, page, sizeof(*info));
	kfree(page);
	return 0;
}

static bool r08_restorable(const char *name)
{
	int i;

	if (!strcmp(name, "efs2"))
		return true;
	for (i = 0; i < ARRAY_SIZE(r08_partitions); i++)
		if (!strcmp(r08_partitions[i].name, name))
			return true;
	return false;
}

static long r08_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct r08_restore_request request;
	struct r08_backup_info *info;
	long err = -EINVAL;

	mutex_lock(&r08_ioctl_lock);
	switch (cmd) {
	case R08_IOCTL_GET_INFO:
		info = kzalloc(sizeof(*info), GFP_KERNEL);
		if (!info) {
			err = -ENOMEM;
			break;
		}
		err = r08_read_info(info);
		if (!err && copy_to_user((void __user *)arg, info, sizeof(*info)))
			err = -EFAULT;
		kfree(info);
		break;

	case R08_IOCTL_SET_INFO:
		if (copy_from_user(&request, (void __user *)arg,
				   sizeof(request))) {
			err = -EFAULT;
			break;
		}
		request.partition_name[sizeof(request.partition_name) - 1] = 0;
		if (!r08_restorable(request.partition_name))
			break;
		quectel_r08_set_restore_flag(request.partition_name, -1,
					     request.crash_where);
		err = 0;
		break;
	}
	mutex_unlock(&r08_ioctl_lock);
	return err;
}

static const struct file_operations r08_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = r08_ioctl,
};

static int __init r08_proc_init(void)
{
	if (of_machine_is_compatible("quectel,ag35evd"))
		proc_create("quec_sys_rev", 0, NULL, &r08_fops);
	return 0;
}
device_initcall(r08_proc_init);
