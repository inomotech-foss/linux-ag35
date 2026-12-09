#ifndef __QSTART_LAYOUT_H
#define __QSTART_LAYOUT_H

#include <linux/mtd/mtd.h>
#include <linux/types.h>

#define QSTART_BACKUP_MAGIC1		0x78E5D4C2
#define QSTART_BACKUP_MAGIC2		0x54F7D60E
#define QSTART_RESTORE_DISABLED		0xAA55

u8 *qstart_read_info(struct mtd_info *mtd, loff_t *addr);
int qstart_write_info(struct mtd_info *mtd, loff_t addr, const u8 *page);

unsigned int quectel_r05_set_restore_flag(const char *name, int mtd_num,
					  int where);
unsigned int quectel_r08_set_restore_flag(const char *name, int mtd_num,
					  int where);

#endif
