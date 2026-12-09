/*
 * Restore flags in the R05 sys_rev layout, as read by the EVA bootloader.
 *
 * Only system, modem and efs2 can be restored. The bootloader restores them
 * from sys_back, qdsp6sw_b and the EFS backup on the next boot.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 and
 * only version 2 as published by the Free Software Foundation.
 */

#include <linux/kernel.h>
#include <linux/mtd/mtd.h>
#include <linux/reboot.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "qstart_layout.h"

#define R05_CRASH_SLOTS		10

struct r05_restore_counters {
	u32 restore_flag;
	u32 restore_times;
	u32 backup_times;
	u32 crash[R05_CRASH_SLOTS];
};

struct r05_backup_info {
	u32 magic1;
	u32 magic2;
	struct r05_restore_counters cefs;
	struct r05_restore_counters linuxfs;
	struct r05_restore_counters modem;
	struct r05_restore_counters recovery;
	u32 image_restoring_flag;
	u32 reserved1;
	u32 reserved2;
};

extern unsigned int Quectel_Is_EFS_Backup_Valid(void);

static bool r05_partition_exists(const char *name)
{
	struct mtd_info *mtd = get_mtd_device_nm(name);

	if (IS_ERR(mtd))
		return false;
	put_mtd_device(mtd);
	return true;
}

static struct r05_restore_counters *r05_counters(struct r05_backup_info *info,
						 const char *name)
{
	if (!strcmp(name, "system"))
		return &info->linuxfs;
	if (!strcmp(name, "modem") && r05_partition_exists("qdsp6sw_b"))
		return &info->modem;
	if (!strcmp(name, "efs2") && Quectel_Is_EFS_Backup_Valid())
		return &info->cefs;
	return NULL;
}

static int r05_write_flag(struct mtd_info *mtd, const char *name, int where)
{
	struct r05_restore_counters *counters;
	struct r05_backup_info *info;
	loff_t addr;
	u8 *page;
	int err = 0;

	page = qstart_read_info(mtd, &addr);
	if (!page)
		return -ENOMEM;

	info = (struct r05_backup_info *)page;
	if (info->linuxfs.backup_times == QSTART_RESTORE_DISABLED) {
		pr_info("qstart: restore disabled, not restoring %s\n", name);
		goto out;
	}

	if (info->magic1 != QSTART_BACKUP_MAGIC1 ||
	    info->magic2 != QSTART_BACKUP_MAGIC2) {
		memset(info, 0, sizeof(*info));
		info->magic1 = QSTART_BACKUP_MAGIC1;
		info->magic2 = QSTART_BACKUP_MAGIC2;
		where = -1;
	}

	counters = r05_counters(info, name);
	if (!counters) {
		pr_info("qstart: %s has no backup, skip restore\n", name);
		goto out;
	}
	counters->restore_flag = 1;
	if (where >= 0 && where < R05_CRASH_SLOTS)
		counters->crash[where]++;

	err = qstart_write_info(mtd, addr, page);
	if (err) {
		pr_err("qstart: writing the %s restore flag failed: %d\n",
		       name, err);
		goto out;
	}

	pr_info("qstart: %s restore flag set, rebooting\n", name);
	err = 1;
out:
	kfree(page);
	return err;
}

unsigned int quectel_r05_set_restore_flag(const char *name, int mtd_num,
					  int where)
{
	char mtd_name[32];
	struct mtd_info *mtd;
	int ret;

	if (!name[0]) {
		mtd = get_mtd_device(NULL, mtd_num);
		if (IS_ERR(mtd))
			return 0;
		strlcpy(mtd_name, mtd->name, sizeof(mtd_name));
		put_mtd_device(mtd);
		name = mtd_name;
	}

	mtd = get_mtd_device_nm("sys_rev");
	if (IS_ERR(mtd)) {
		pr_err("qstart: no sys_rev partition\n");
		return 0;
	}
	ret = r05_write_flag(mtd, name, where);
	put_mtd_device(mtd);

	if (ret == 1)
		machine_restart(NULL);
	return 0;
}
