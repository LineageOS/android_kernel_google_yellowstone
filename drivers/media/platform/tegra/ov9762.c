// SPDX-License-Identifier: GPL-2.0
/*
 * ov9762.c - ov9762 sensor driver
 *
 * Copyright (c) 2014, NVIDIA CORPORATION, All Rights Reserved.
 *
 * Contributors:
 *  Jerry Chang <jerchang@nvidia.com>
 *
 * The Project Tango Tablet (yellowstone) stock kernel shipped this driver
 * built-in without source; it has been reconstructed from that binary to
 * keep the ioctl ABI expected by the stock camera userspace.
 */

#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/i2c.h>
#include <linux/clk.h>
#include <linux/miscdevice.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/regulator/consumer.h>
#include <linux/module.h>
#include <linux/debugfs.h>
#include <linux/seq_file.h>
#include <media/ov9762.h>

#include "ov9762_tables.h"

#define SIZEOF_I2C_TRANSBUF 32
#define OV9762_MAX_RETRIES 3
#define OV9762_MCLK_RATE 24000000

struct ov9762_info {
	struct miscdevice		miscdev_info;
	struct ov9762_power_rail	power;
	struct i2c_client		*i2c_client;
	struct clk			*mclk;
	struct ov9762_platform_data	*pdata;
	struct ov9762_sensordata	sensor_data;
	int				mode;
	u8				i2c_trans_buf[SIZEOF_I2C_TRANSBUF];
	atomic_t			in_use;
#ifdef CONFIG_DEBUG_FS
	struct dentry			*debugfs_root;
	u32				debug_i2c_offset;
#endif
};

enum {
	OV9762_MODE_1384x968,
};

static struct ov9762_reg *mode_table[] = {
	[OV9762_MODE_1384x968] = ov9762_mode_1384x968,
};

static void ov9762_mclk_disable(struct ov9762_info *info)
{
	dev_dbg(&info->i2c_client->dev, "%s: disable MCLK\n", __func__);
	clk_disable_unprepare(info->mclk);
}

static int ov9762_mclk_enable(struct ov9762_info *info)
{
	int err;

	dev_dbg(&info->i2c_client->dev, "%s: enable MCLK with %d Hz\n",
		__func__, OV9762_MCLK_RATE);

	err = clk_set_rate(info->mclk, OV9762_MCLK_RATE);
	if (!err)
		err = clk_prepare_enable(info->mclk);
	return err;
}

static inline int ov9762_get_frame_length_regs(struct ov9762_reg *regs,
						u32 frame_length)
{
	regs->addr = 0x380e;
	regs->val = (frame_length >> 8) & 0xff;
	(regs + 1)->addr = 0x380f;
	(regs + 1)->val = (frame_length) & 0xff;
	return 2;
}

static inline int ov9762_get_coarse_time_regs(struct ov9762_reg *regs,
					      u32 coarse_time)
{
	regs->addr = 0x3500;
	regs->val = (coarse_time >> 12) & 0xff;
	(regs + 1)->addr = 0x3501;
	(regs + 1)->val = (coarse_time >> 4) & 0xff;
	(regs + 2)->addr = 0x3502;
	(regs + 2)->val = (coarse_time & 0xf) << 4;
	return 3;
}

/* Like the OV7251, only an 8-bit analog gain is exposed at 0x350b */
static inline int ov9762_get_gain_reg(struct ov9762_reg *regs, u16 gain)
{
	regs->addr = 0x350b;
	regs->val = gain & 0xff;
	return 1;
}

static int ov9762_read_reg(struct i2c_client *client, u16 addr, u8 *val)
{
	int err;
	struct i2c_msg msg[2];
	unsigned char data[3];

	if (!client->adapter)
		return -ENODEV;

	msg[0].addr = client->addr;
	msg[0].flags = 0;
	msg[0].len = 2;
	msg[0].buf = data;

	/* high byte goes out first */
	data[0] = (u8) (addr >> 8);
	data[1] = (u8) (addr & 0xff);

	msg[1].addr = client->addr;
	msg[1].flags = I2C_M_RD;
	msg[1].len = 1;
	msg[1].buf = data + 2;

	err = i2c_transfer(client->adapter, msg, 2);
	if (err != 2)
		return -EINVAL;

	*val = data[2];
	return 0;
}

static int ov9762_write_reg(struct i2c_client *client, u16 addr, u8 val)
{
	int err;
	struct i2c_msg msg;
	unsigned char data[3];
	int retry = 0;

	if (!client->adapter)
		return -ENODEV;

	data[0] = (u8) (addr >> 8);
	data[1] = (u8) (addr & 0xff);
	data[2] = (u8) (val & 0xff);

	msg.addr = client->addr;
	msg.flags = 0;
	msg.len = 3;
	msg.buf = data;

	do {
		err = i2c_transfer(client->adapter, &msg, 1);
		if (err == 1)
			return 0;
		retry++;
		pr_err("ov9762: i2c transfer failed, retrying %x %x\n",
			addr, val);
		usleep_range(3000, 3100);
	} while (retry <= OV9762_MAX_RETRIES);

	return err;
}

static int ov9762_write_bulk_reg(struct i2c_client *client, u8 *data, int len)
{
	int err;
	struct i2c_msg msg;

	if (!client->adapter)
		return -ENODEV;

	msg.addr = client->addr;
	msg.flags = 0;
	msg.len = len;
	msg.buf = data;

	err = i2c_transfer(client->adapter, &msg, 1);
	if (err == 1)
		return 0;

	pr_err("ov9762: i2c bulk transfer failed at %x\n",
		(int)data[0] << 8 | data[1]);

	return err;
}

static int ov9762_write_table(struct ov9762_info *info,
			      const struct ov9762_reg table[],
			      const struct ov9762_reg override_list[],
			      int num_override_regs)
{
	int err;
	const struct ov9762_reg *next, *n_next;
	u8 *b_ptr = info->i2c_trans_buf;
	unsigned int buf_filled = 0;
	unsigned int i;
	u16 val;

	for (next = table; next->addr != OV9762_TABLE_END; next++) {
		if (next->addr == OV9762_TABLE_WAIT_MS) {
			msleep(next->val);
			continue;
		}

		val = next->val;
		/* When an override list is passed in, replace the reg */
		/* value to write if the reg is in the list            */
		if (override_list) {
			for (i = 0; i < num_override_regs; i++) {
				if (next->addr == override_list[i].addr) {
					val = override_list[i].val;
					break;
				}
			}
		}

		if (!buf_filled) {
			b_ptr = info->i2c_trans_buf;
			*b_ptr++ = next->addr >> 8;
			*b_ptr++ = next->addr & 0xff;
			buf_filled = 2;
		}
		*b_ptr++ = val;
		buf_filled++;

		n_next = next + 1;
		if (n_next->addr != OV9762_TABLE_END &&
			n_next->addr != OV9762_TABLE_WAIT_MS &&
			buf_filled < SIZEOF_I2C_TRANSBUF &&
			n_next->addr == next->addr + 1) {
			continue;
		}

		err = ov9762_write_bulk_reg(info->i2c_client,
			info->i2c_trans_buf, buf_filled);
		if (err)
			return err;
		buf_filled = 0;
	}
	return 0;
}

static int ov9762_set_mode(struct ov9762_info *info, struct ov9762_mode *mode)
{
	int sensor_mode;
	int err;
	struct ov9762_reg reg_list[6];
	int offset = 0;

	if (mode->xres == 1384 && mode->yres == 968) {
		sensor_mode = OV9762_MODE_1384x968;
		pr_info("ov9762_set_mode 1384x968\n");
	} else {
		pr_err("There is no this resolution no support %dX%d!!\n",
			mode->xres, mode->yres);
		return -EINVAL;
	}

	/* get a list of override regs for the asking frame length, */
	/* coarse integration time, and gain.                       */
	offset += ov9762_get_frame_length_regs(reg_list + offset,
					       mode->frame_length);
	offset += ov9762_get_coarse_time_regs(reg_list + offset,
					      mode->coarse_time);
	offset += ov9762_get_gain_reg(reg_list + offset, mode->gain);

	err = ov9762_write_table(info, mode_table[sensor_mode],
				 reg_list, offset);
	if (err)
		return err;

	info->mode = sensor_mode;
	return 0;
}

static int ov9762_set_frame_length(struct ov9762_info *info, u32 frame_length)
{
	u8 *b_ptr = info->i2c_trans_buf;

	*b_ptr++ = 0x38;
	*b_ptr++ = 0x0e;
	*b_ptr++ = (frame_length >> 8) & 0xff;
	*b_ptr++ = frame_length & 0xff;
	return ov9762_write_bulk_reg(info->i2c_client, info->i2c_trans_buf, 4);
}

static int ov9762_set_coarse_time(struct ov9762_info *info, u32 coarse_time)
{
	u8 *b_ptr = info->i2c_trans_buf;

	dev_dbg(&info->i2c_client->dev, "coarse_time 0x%x\n", coarse_time);

	*b_ptr++ = 0x35;
	*b_ptr++ = 0x00;
	*b_ptr++ = (coarse_time >> 12) & 0xff;
	*b_ptr++ = (coarse_time >> 4) & 0xff;
	*b_ptr++ = (coarse_time & 0xf) << 4;
	return ov9762_write_bulk_reg(info->i2c_client, info->i2c_trans_buf, 5);
}

static int ov9762_set_gain(struct ov9762_info *info, u16 gain)
{
	u8 *b_ptr = info->i2c_trans_buf;

	*b_ptr++ = 0x35;
	*b_ptr++ = 0x0b;
	*b_ptr++ = gain & 0xff;
	return ov9762_write_bulk_reg(info->i2c_client, info->i2c_trans_buf, 3);
}

static int ov9762_set_group_hold(struct ov9762_info *info,
				 struct ov9762_grouphold *gh)
{
	struct ov9762_reg reg_list[10];
	int offset = 0;

	reg_list[offset].addr = 0x3208;
	reg_list[offset].val = 0x00;
	offset++;
	if (gh->gain_enable)
		offset += ov9762_get_gain_reg(reg_list + offset, gh->gain);
	if (gh->frame_length_enable)
		offset += ov9762_get_frame_length_regs(reg_list + offset,
						       gh->frame_length);
	if (gh->coarse_time_enable)
		offset += ov9762_get_coarse_time_regs(reg_list + offset,
						      gh->coarse_time);
	reg_list[offset].addr = 0x3208;
	reg_list[offset].val = 0x10;
	offset++;
	reg_list[offset].addr = 0x3208;
	reg_list[offset].val = 0xa0;
	offset++;
	reg_list[offset].addr = OV9762_TABLE_END;

	return ov9762_write_table(info, reg_list, NULL, 0);
}

static int ov9762_get_sensor_id(struct ov9762_info *info)
{
	int ret = 0;
	int i;
	u8 bak = 0;

	dev_dbg(&info->i2c_client->dev, "%s\n", __func__);
	if (info->sensor_data.fuse_id_size)
		return 0;

	/* select bank 31 */
	ov9762_write_reg(info->i2c_client, 0x3d84, 31);
	for (i = 0; i < 8; i++) {
		ret |= ov9762_read_reg(info->i2c_client, 0x300a + i, &bak);
		info->sensor_data.fuse_id[i] = bak;
	}

	/* the stock driver reports two significant bytes */
	if (!ret)
		info->sensor_data.fuse_id_size = 2;

	return ret;
}

static long ov9762_ioctl(struct file *file,
			 unsigned int cmd, unsigned long arg)
{
	int err;
	struct ov9762_info *info = file->private_data;

	switch (cmd) {
	case OV9762_IOCTL_SET_MODE:
	{
		struct ov9762_mode mode;

		if (copy_from_user(&mode, (const void __user *)arg,
				   sizeof(struct ov9762_mode)))
			return -EFAULT;
		return ov9762_set_mode(info, &mode);
	}
	case OV9762_IOCTL_SET_FRAME_LENGTH:
		return ov9762_set_frame_length(info, (u32)arg);
	case OV9762_IOCTL_SET_COARSE_TIME:
		return ov9762_set_coarse_time(info, (u32)arg);
	case OV9762_IOCTL_SET_GAIN:
		return ov9762_set_gain(info, (u16)arg);
	case OV9762_IOCTL_SET_GROUP_HOLD:
	{
		struct ov9762_grouphold gh;

		if (copy_from_user(&gh, (const void __user *)arg,
				   sizeof(struct ov9762_grouphold)))
			return -EFAULT;
		return ov9762_set_group_hold(info, &gh);
	}
	case OV9762_IOCTL_GET_STATUS:
	{
		/* the stock ABI copies out two bytes */
		u8 status[2] = { 0, 0 };

		err = ov9762_read_reg(info->i2c_client, 0x0002, &status[0]);
		if (err)
			return err;
		if (copy_to_user((void __user *)arg, status, sizeof(status)))
			return -EFAULT;
		return 0;
	}
	case OV9762_IOCTL_GET_FUSEID:
		err = ov9762_get_sensor_id(info);
		if (err)
			return err;
		if (copy_to_user((void __user *)arg, &info->sensor_data,
				 sizeof(struct ov9762_sensordata)))
			return -EFAULT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int ov9762_open(struct inode *inode, struct file *file)
{
	struct miscdevice *miscdev = file->private_data;
	struct ov9762_info *info;
	int err;

	info = container_of(miscdev, struct ov9762_info, miscdev_info);
	/* check if the device is in use */
	if (atomic_xchg(&info->in_use, 1)) {
		dev_info(&info->i2c_client->dev, "%s:BUSY!\n", __func__);
		return -EBUSY;
	}

	file->private_data = info;

	if (!info->pdata || !info->pdata->power_on) {
		dev_err(&info->i2c_client->dev,
			"%s:no valid power_on function.\n", __func__);
		atomic_set(&info->in_use, 0);
		return -EEXIST;
	}

	err = ov9762_mclk_enable(info);
	if (err)
		dev_err(&info->i2c_client->dev, "%s: mclk enable failed %d\n",
			__func__, err);
	info->pdata->power_on(&info->power, info->pdata->sh_device);

	return 0;
}

static int ov9762_release(struct inode *inode, struct file *file)
{
	struct ov9762_info *info = file->private_data;

	if (info->pdata && info->pdata->power_off) {
		ov9762_mclk_disable(info);
		info->pdata->power_off(&info->power, info->pdata->sh_device);
	}
	file->private_data = NULL;
	/* warn if device is already released */
	WARN_ON(!atomic_xchg(&info->in_use, 0));
	return 0;
}

static void ov9762_regulator_get(struct ov9762_info *info,
				 struct regulator **vreg, const char *vreg_name)
{
	struct regulator *reg;

	reg = regulator_get(&info->i2c_client->dev, vreg_name);
	if (IS_ERR(reg)) {
		dev_dbg(&info->i2c_client->dev, "%s %s ERR: %ld\n",
			__func__, vreg_name, PTR_ERR(reg));
		reg = NULL;
	}
	*vreg = reg;
}

static void ov9762_power_get(struct ov9762_info *info)
{
	struct ov9762_power_rail *pw = &info->power;

	ov9762_regulator_get(info, &pw->vdd_lv, "vdig_ov9762");
	ov9762_regulator_get(info, &pw->avdd_hv, "avdd_ov9762");
	ov9762_regulator_get(info, &pw->dvdd, "dvdd_ov9762");
}

static void ov9762_power_put(struct ov9762_power_rail *pw)
{
	if (pw->avdd_hv)
		regulator_put(pw->avdd_hv);
	if (pw->vdd_lv)
		regulator_put(pw->vdd_lv);
	if (pw->dvdd)
		regulator_put(pw->dvdd);
	pw->avdd_hv = pw->vdd_lv = pw->dvdd = NULL;
}

static const struct file_operations ov9762_fileops = {
	.owner = THIS_MODULE,
	.open = ov9762_open,
	.unlocked_ioctl = ov9762_ioctl,
	.release = ov9762_release,
};

static struct miscdevice ov9762_device = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "ov9762",
	.fops = &ov9762_fileops,
};

#ifdef CONFIG_DEBUG_FS
static int ov9762_stats_show(struct seq_file *s, void *data)
{
	struct ov9762_info *info = (struct ov9762_info *)(s->private);

	seq_printf(s, "%-20s : %-20s\n", "Name", "ov9762-debugfs-testing");
	seq_printf(s, "%-20s : 0x%X\n", "Current i2c-offset Addr",
			info->debug_i2c_offset);
	return 0;
}

static int ov9762_stats_open(struct inode *inode, struct file *file)
{
	return single_open(file, ov9762_stats_show, inode->i_private);
}

static const struct file_operations ov9762_stats_fops = {
	.open       = ov9762_stats_open,
	.read       = seq_read,
	.llseek     = seq_lseek,
	.release    = single_release,
};

static int debug_i2c_offset_w(void *data, u64 val)
{
	struct ov9762_info *info = (struct ov9762_info *)(data);

	info->debug_i2c_offset = (u32)val;
	return 0;
}

static int debug_i2c_offset_r(void *data, u64 *val)
{
	struct ov9762_info *info = (struct ov9762_info *)(data);

	*val = (u64)info->debug_i2c_offset;
	return 0;
}

static int debug_i2c_read(void *data, u64 *val)
{
	struct ov9762_info *info = (struct ov9762_info *)(data);
	u8 temp1 = 0;
	u8 temp2 = 0;

	if (ov9762_read_reg(info->i2c_client,
				info->debug_i2c_offset, &temp1)
		|| ov9762_read_reg(info->i2c_client,
			info->debug_i2c_offset + 1, &temp2)) {
		dev_err(&info->i2c_client->dev,
				"ov9762:%s failed\n", __func__);
		return -EIO;
	}
	*val = (u64)(temp1 << 8 | temp2);
	return 0;
}

static int debug_i2c_write(void *data, u64 val)
{
	struct ov9762_info *info = (struct ov9762_info *)(data);

	if (ov9762_write_reg(info->i2c_client,
				info->debug_i2c_offset, (u8)val)) {
		dev_err(&info->i2c_client->dev, "ov9762:%s failed\n", __func__);
		return -EIO;
	}
	return 0;
}

DEFINE_SIMPLE_ATTRIBUTE(i2c_offset_fops, debug_i2c_offset_r,
		debug_i2c_offset_w, "0x%llx\n");
DEFINE_SIMPLE_ATTRIBUTE(i2c_read_fops, debug_i2c_read,
		NULL, "0x%llx\n");
DEFINE_SIMPLE_ATTRIBUTE(i2c_write_fops, NULL,
		debug_i2c_write, "0x%llx\n");

static int ov9762_debug_init(struct ov9762_info *info)
{
	info->debugfs_root = debugfs_create_dir(ov9762_device.name, NULL);
	if (!info->debugfs_root)
		goto err_out;

	if (!debugfs_create_file("stats", S_IRUGO,
			info->debugfs_root, info, &ov9762_stats_fops))
		goto err_out;

	if (!debugfs_create_file("offset", S_IRUGO | S_IWUSR,
			info->debugfs_root, info, &i2c_offset_fops))
		goto err_out;

	if (!debugfs_create_file("read", S_IRUGO,
			info->debugfs_root, info, &i2c_read_fops))
		goto err_out;

	if (!debugfs_create_file("write", S_IWUSR,
			info->debugfs_root, info, &i2c_write_fops))
		goto err_out;

	return 0;

err_out:
	dev_err(&info->i2c_client->dev, "ERROR:%s failed", __func__);
	debugfs_remove_recursive(info->debugfs_root);
	return -ENOMEM;
}
#endif

static int ov9762_probe(struct i2c_client *client,
			const struct i2c_device_id *id)
{
	struct ov9762_info *info;
	const char *mclk_name;
	int err;

	pr_info("ov9762: probing sensor.\n");

	if (!client->dev.platform_data) {
		dev_err(&client->dev, "%s: no platform data\n", __func__);
		return -ENODEV;
	}

	info = devm_kzalloc(&client->dev,
			sizeof(struct ov9762_info), GFP_KERNEL);
	if (!info) {
		pr_err("ov9762:%s:Unable to allocate memory!\n", __func__);
		return -ENOMEM;
	}

	info->pdata = client->dev.platform_data;
	info->i2c_client = client;
	atomic_set(&info->in_use, 0);
	info->mode = -1;

	mclk_name = info->pdata->mclk_name ?
		    info->pdata->mclk_name : "default_mclk";
	info->mclk = devm_clk_get(&client->dev, mclk_name);
	if (IS_ERR(info->mclk)) {
		dev_err(&client->dev, "%s: unable to get clock %s\n",
			__func__, mclk_name);
		return PTR_ERR(info->mclk);
	}

	ov9762_power_get(info);

	memcpy(&info->miscdev_info, &ov9762_device, sizeof(struct miscdevice));

	err = misc_register(&info->miscdev_info);
	if (err) {
		ov9762_power_put(&info->power);
		pr_err("ov9762:%s:Unable to register misc device!\n", __func__);
		return err;
	}

	i2c_set_clientdata(client, info);

#ifdef CONFIG_DEBUG_FS
	ov9762_debug_init(info);
#endif

	return 0;
}

static int ov9762_remove(struct i2c_client *client)
{
	struct ov9762_info *info = i2c_get_clientdata(client);

	misc_deregister(&info->miscdev_info);
	ov9762_power_put(&info->power);
#ifdef CONFIG_DEBUG_FS
	debugfs_remove_recursive(info->debugfs_root);
#endif
	return 0;
}

static const struct i2c_device_id ov9762_id[] = {
	{ "ov9762", 0 },
	{ },
};

MODULE_DEVICE_TABLE(i2c, ov9762_id);

static struct i2c_driver ov9762_i2c_driver = {
	.driver = {
		.name = "ov9762",
		.owner = THIS_MODULE,
	},
	.probe = ov9762_probe,
	.remove = ov9762_remove,
	.id_table = ov9762_id,
};

static int __init ov9762_init(void)
{
	pr_info("ov9762 sensor driver loading\n");
	return i2c_add_driver(&ov9762_i2c_driver);
}

static void __exit ov9762_exit(void)
{
	i2c_del_driver(&ov9762_i2c_driver);
}

module_init(ov9762_init);
module_exit(ov9762_exit);
MODULE_LICENSE("GPL v2");
