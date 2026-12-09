#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/fs.h>
#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/wait.h>
#include <linux/sched.h>
#include <linux/miscdevice.h>
#include <linux/workqueue.h>
#include <linux/uaccess.h>
#include <linux/mtd/mtd.h>
#include <linux/slab.h>
#include <linux/reboot.h>
#include <linux/kernel.h>
#include <linux/qstart.h>
#include <linux/mutex.h>
#include <linux/proc_fs.h>
#include <linux/of.h>

#include "qstart_layout.h"

#if 1 // def  QUECTEL_SYSTEM_BACKUP    // Ramos add for quectel for linuxfs restore

#define CEFS_FILE_MAGIC1        (0x51D24368)
#define CEFS_FILE_MAGIC2        (0x4378AC6E)

#define QUEC_BACKUP_INFO_BLOCK_NUMS (3)  // keep with modem , bootloader aboot.c
//"sys_rev" partiton last QUEC_BACKUP_INFO_BLOCK_NUMS block use record restore information

#define QUEC_ALL_RESTORE_FLAG_BLOCK_INDEX (6) // the 3 block reserved for All parition restoring flag and fota upgraded flag
//the "sys_rev" partition last QUEC_ALL_RESTORE_FLAG_BLOCK_INDEX to QUEC_BACKUP_INFO_BLOCK_NUMS reserved for fota upgraded flag.

#define QUEC_START_TIMER_TOUT    30

#define BACKUP_INFO_BLOCK_NUMS (3)

typedef struct
{
  uint32_t magic1;  
  uint32_t magic2;
  uint32_t page_count;
  uint32_t data_crc;
  
  uint32_t reserve1;  
  uint32_t reserve2;
  uint32_t reserve3;
  uint32_t reserve4;
} quec_cefs_file_header_type;

typedef struct
{
    uint32_t All_Restoring_flag;
    uint32_t fota_upgradedFlag; // module have upgraded fota flag 
    uint32_t reserved2;
} quec_All_RestoringInfo;


struct qstart_device_t{
    struct miscdevice misc;
};

static loff_t qfirst_goodblock_addr = 0;

struct qstart_device_t *qstart_devp;
struct timer_list qstart_poll_timer;
struct work_struct qstart_timer_work;

static DEFINE_MUTEX(qstart_timer_lock);

static int start_mode_set(const char *val, struct kernel_param *kp);
static int start_mode = 0;
module_param_call(start_mode, start_mode_set, param_get_int, &start_mode, 0644);

//add by len, get the recovery value from cmdline, 2018-1-18
bool boot_mode = false;
//static unsigned int bootmode = 1;
//
///**
// * Author : Darren
// * Data : 2017/6/30
// * parse cmdline to get current boot mode
// * the function is compatible when we set 
// * SYSTEM_MTD_NUMBER right.
// */
//static int __init cmdline_parse_bootmode(char *str)
//{
//    unsigned int val;
//    kstrtouint(str,10,&val);
//    if (val == SYSTEM_MTD_NUMBER)
//        bootmode = SYSTEM_MTD_NUMBER;
//    else if (val == RECOVERYFS_MTD_NUMBER)
//        bootmode = RECOVERYFS_MTD_NUMBER;
//    return 0;
//}
//early_param("ubi.mtd", cmdline_parse_bootmode);
static int __init quectel_set_bootmode(char *str)
{
    if (str) {
        boot_mode = true;
    }
    else {
        boot_mode = false;
    }
    return 0;
}
early_param("recovery", quectel_set_bootmode);
//add end

/**
 * Author : Darren
 * Date : 2017/6/30
 * get_bootmode - will return current start mode
 * 0 -- normode, system mount linuxfs as rootfs
 * 1 -- recoverymode, system mount recoveryfs as rootfs
 */
bool get_bootmode(unsigned int *mode)
{
    return boot_mode;
}
EXPORT_SYMBOL(get_bootmode);

static int start_mode_set(const char *val, struct kernel_param *kp)
{
    int ret;

    ret = param_set_int(val,kp);

    if(ret)
        return ret;
    
    return 0;
}

static void qstart_poll_timer_cb(void)
{
    static unsigned int count = 0;

    mutex_lock(&qstart_timer_lock);
    count++;
    if(count >=  QUEC_START_TIMER_TOUT && 0 == start_mode)
    {
        printk("\n\n\nStart mode = %d, count=%d\n\n\n", start_mode,count);
        schedule_work(&qstart_timer_work);    
           //panic("Quec Start Timer error!");     
    }
    mutex_unlock(&qstart_timer_lock);

    if(1 == start_mode)
        del_timer(&qstart_poll_timer);
    else
         mod_timer(&qstart_poll_timer,jiffies + HZ);
}

static struct qstart_device_t qstart_device = {
    .misc = {
        .minor = MISC_DYNAMIC_MINOR,
        .name = "qstart",
    }
};

/******************************************************************************************
who-2018/06/25:Description....
Refer to [Issue-Depot].[IS0000197][Submitter:ramos.zhang,Date:2018-06-25]
<ģ���ֳ�efs�����޷���ԭmodem��ͣ��������cfun=7�޷�����>
******************************************************************************************/
unsigned int Quectel_Is_EFS_Backup_Valid(void)
{
    size_t readlen = 0;
    quec_cefs_file_header_type BackupCefs_Info;
    uint32_t crc = 0;
    uint32_t i =0;
    uint64_t mtd_size;
    unsigned char *onepage = NULL;
    struct mtd_info *mtd = NULL;

    mtd = get_mtd_device_nm("sys_rev");
    if(IS_ERR(mtd))
    {
        printk("@Ramos get sys_rev mtd fail.!\r\n");
        goto efsBackupInvalid;
    }
    else
    {
        mtd_size = mtd->size;
        printk("@Ramos mtd->writesize =%d, mtd->erasesize:%d  blockcount\n",  mtd->writesize,mtd->erasesize);
        for(i=0; qfirst_goodblock_addr < mtd_size; i++)
        {
            qfirst_goodblock_addr = i * mtd->erasesize; 
            if(!mtd_block_isbad(mtd,qfirst_goodblock_addr)) 
                break;
        }

        onepage = kmalloc(mtd->writesize, GFP_KERNEL);
        if(NULL == onepage)
        {
            printk("@Ramos memory is not enough to onepage, line=%d\n", __LINE__);
            goto  efsBackupInvalid;
        }
        
        memset(onepage, 0x00, mtd->writesize);
        mtd_read(mtd, qfirst_goodblock_addr, mtd->writesize, &readlen ,onepage);
        if(readlen != mtd->writesize )
        {
            printk("@Ramos read Flag Failed!!,line=%d\r\n\r\n",__LINE__);
            goto  efsBackupInvalid;
        }
        memset((void *)&BackupCefs_Info, 0x00, sizeof(quec_cefs_file_header_type));
        memcpy((void *)&BackupCefs_Info, onepage, sizeof(quec_cefs_file_header_type));

        if((CEFS_FILE_MAGIC1 != BackupCefs_Info.magic1) || (CEFS_FILE_MAGIC2 != BackupCefs_Info.magic2))
        {
            printk("@Ramos efs2 restore file magic1 error !!!\r\n\r\n");
            goto  efsBackupInvalid;
        }
    }

    return 1;
efsBackupInvalid:
    if(onepage != NULL)
    {
        kfree(onepage);
        onepage = NULL;
    }
    return 0;
}


unsigned int Quectel_Is_Partition_Exist(const char * sourc_partition)
{
    struct mtd_info *mtd = NULL;

    //printk("@Quectel0125 check [%s]partition is exist ? \r\n",sourc_partition);
    mtd = get_mtd_device_nm(sourc_partition);
    if(IS_ERR(mtd))
    {
        printk("@Quectel0125 can't get [%s]partition !!!\r\n",sourc_partition);
        return 0;
    }
    else
    {
        printk("@Quectel0125 get partition[%s] mtd_nm=%d\r\n",sourc_partition, mtd->index);
        return 1;
    }
}

unsigned int Quectel_Is_BackupPartition_Exist(const char * sourc_partition)
{
    struct mtd_info *mtd = NULL;

    //printk("@Quectel0125 check backup [%s]partition is exist ? \r\n",sourc_partition);
    mtd = get_mtd_device_nm(sourc_partition);
    if(IS_ERR(mtd))
    {
        printk("@Quectel0125 can't get backup  [%s]partition !!!\r\n",sourc_partition);
        return 0;
    }
    else
    {
        if(!strcmp(sourc_partition,"efs2"))
        {
            if(Quectel_Is_EFS_Backup_Valid())
            {
                return 1;
            }
            else
            {
                return 0;
            }
        }
        return 1;
    }
}

// modify by [francis.huan],20180417,priortity partition_name > mtd_nub,then setting RestoreFlag
u8 *qstart_read_info(struct mtd_info *mtd, loff_t *addr)
{
    size_t len = 0;
    u8 *page;
    int i;

    for (i = 0; i < QUEC_BACKUP_INFO_BLOCK_NUMS; i++) {
        *addr = mtd->size - (QUEC_BACKUP_INFO_BLOCK_NUMS - i) * mtd->erasesize;
        if (!mtd_block_isbad(mtd, *addr))
            break;
    }

    page = kzalloc(mtd->writesize, GFP_KERNEL);
    if (!page)
        return NULL;
    mtd_read(mtd, *addr, mtd->writesize, &len, page);
    if (len != mtd->writesize)
        memset(page, 0, mtd->writesize);
    return page;
}

int qstart_write_info(struct mtd_info *mtd, loff_t addr, const u8 *page)
{
    struct erase_info ei = { .mtd = mtd, .addr = addr, .len = mtd->erasesize };
    size_t len = 0;
    int err;

    err = mtd_erase(mtd, &ei);
    if (!err)
        err = mtd_write(mtd, addr, mtd->writesize, &len, page);
    if (!err && len != mtd->writesize)
        err = -EIO;
    return err;
}

unsigned int Quectel_Set_Partition_RestoreFlag(const char * partition_name,int mtd_nub, int where)
{
    if (of_machine_is_compatible("quectel,ag35eva"))
        return quectel_r05_set_restore_flag(partition_name, mtd_nub, where);
    if (of_machine_is_compatible("quectel,ag35evd"))
        return quectel_r08_set_restore_flag(partition_name, mtd_nub, where);

    pr_err("qstart: unknown sys_rev layout, not restoring %s\n", partition_name);
    return 0;
}

void Quectel_Partition_Restore(const char * partition_name,int mtd_nub, int where)
{

    Quectel_Set_Partition_RestoreFlag(partition_name, mtd_nub ,where);
    return 0;

}



void Quectel_Erase_Partition(const char * partition_name)
{
    struct mtd_info *mtd = NULL;
    struct erase_info ei;
    int err,i;
    
    printk("@Quectel0125 there are fatal errror on the %s partition , we must erase it !!!\r\n", partition_name);
    mtd = get_mtd_device_nm(partition_name);
    if(IS_ERR(mtd))
    {
        printk("ERROR!!!!!  @Quectel0125 get  %s mtd fail.!\r\n", partition_name);
        return 0;
    }
    else
    {
        memset(&ei, 0, sizeof(struct erase_info));
        ei.mtd = mtd;
        ei.len = mtd->erasesize;
        for(i=0 ;  ; i++)
        {
            ei.addr = i*(mtd->erasesize);
            if(ei.addr  > mtd->size)
            {
                break;
            }
            err = mtd_erase(mtd, &ei); //
        }
    }
        
    machine_restart(NULL);

return 0;
}

EXPORT_SYMBOL(Quectel_Set_Partition_RestoreFlag);
EXPORT_SYMBOL(Quectel_Partition_Restore);
EXPORT_SYMBOL(Quectel_Erase_Partition);

static void qstart_timer_handle(struct work_struct *work)
{

    Quectel_Set_Partition_RestoreFlag("system",-1,10);
}

static void __exit qstart_exit(void)
{
    misc_deregister(&qstart_device.misc);
}

static int __init qstart_init(void)
{
    int ret;

    printk("@Quectel0125 Qstart_init entry !!!\r\n");

#if 0   //QUECTEL_LINUX_APP_DETECT
    qstart_devp = &qstart_device;
    init_timer(&qstart_poll_timer);
                qstart_poll_timer.function = (void *)qstart_poll_timer_cb; 
                qstart_poll_timer.expires = jiffies + HZ;
                add_timer(&qstart_poll_timer);
    
    INIT_WORK(&qstart_timer_work, qstart_timer_handle);        
    
    ret = misc_register(&qstart_device.misc);
#endif

    return ret;
}

module_init(qstart_init);
module_exit(qstart_exit);

MODULE_DESCRIPTION("QUECTEL Start Driver");
MODULE_LICENSE("GPL v2");


#endif
