// SPDX-License-Identifier: GPL-2.0
/*
 * ov7251.c - ov7251 sensor driver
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
#include <media/ov7251.h>

#include "ov7251_tables.h"

#define SIZEOF_I2C_TRANSBUF 32
#define OV7251_MAX_RETRIES 3
#define OV7251_MCLK_RATE 24000000

struct ov7251_info {
	struct miscdevice		miscdev_info;
	struct ov7251_power_rail	power;
	struct i2c_client		*i2c_client;
	struct clk			*mclk;
	struct ov7251_platform_data	*pdata;
	struct ov7251_sensordata	sensor_data;
	int				mode;
	u8				i2c_trans_buf[SIZEOF_I2C_TRANSBUF];
	atomic_t			in_use;
#ifdef CONFIG_DEBUG_FS
	struct dentry			*debugfs_root;
	u32				debug_i2c_offset;
#endif
};

enum {
	OV7251_MODE_640x480,
};

static struct ov7251_reg *mode_table[] = {
	[OV7251_MODE_640x480] = ov7251_mode_640x480,
};

static void ov7251_mclk_disable(struct ov7251_info *info)
{
	dev_dbg(&info->i2c_client->dev, "%s: disable MCLK\n", __func__);
	clk_disable_unprepare(info->mclk);
}

static int ov7251_mclk_enable(struct ov7251_info *info)
{
	int err;

	dev_dbg(&info->i2c_client->dev, "%s: enable MCLK with %d Hz\n",
		__func__, OV7251_MCLK_RATE);

	err = clk_set_rate(info->mclk, OV7251_MCLK_RATE);
	if (!err)
		err = clk_prepare_enable(info->mclk);
	return err;
}

static inline int ov7251_get_frame_length_regs(struct ov7251_reg *regs,
						u32 frame_length)
{
	regs->addr = 0x380e;
	regs->val = (frame_length >> 8) & 0xff;
	(regs + 1)->addr = 0x380f;
	(regs + 1)->val = (frame_length) & 0xff;
	return 2;
}

static inline int ov7251_get_coarse_time_regs(struct ov7251_reg *regs,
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

/* The OV7251 only exposes an 8-bit analog gain at 0x350b */
static inline int ov7251_get_gain_reg(struct ov7251_reg *regs, u16 gain)
{
	regs->addr = 0x350b;
	regs->val = gain & 0xff;
	return 1;
}

static int ov7251_read_reg(struct i2c_client *client, u16 addr, u8 *val)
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

static int ov7251_write_reg(struct i2c_client *client, u16 addr, u8 val)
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
		pr_err("ov7251: i2c transfer failed, retrying %x %x\n",
			addr, val);
		usleep_range(3000, 3100);
	} while (retry <= OV7251_MAX_RETRIES);

	return err;
}

static int ov7251_write_bulk_reg(struct i2c_client *client, u8 *data, int len)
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

	pr_err("ov7251: i2c bulk transfer failed at %x\n",
		(int)data[0] << 8 | data[1]);

	return err;
}

static int ov7251_write_table(struct ov7251_info *info,
			      const struct ov7251_reg table[],
			      const struct ov7251_reg override_list[],
			      int num_override_regs)
{
	int err;
	const struct ov7251_reg *next, *n_next;
	u8 *b_ptr = info->i2c_trans_buf;
	unsigned int buf_filled = 0;
	unsigned int i;
	u16 val;

	for (next = table; next->addr != OV7251_TABLE_END; next++) {
		if (next->addr == OV7251_TABLE_WAIT_MS) {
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
		if (n_next->addr != OV7251_TABLE_END &&
			n_next->addr != OV7251_TABLE_WAIT_MS &&
			buf_filled < SIZEOF_I2C_TRANSBUF &&
			n_next->addr == next->addr + 1) {
			continue;
		}

		err = ov7251_write_bulk_reg(info->i2c_client,
			info->i2c_trans_buf, buf_filled);
		if (err)
			return err;
		buf_filled = 0;
	}
	return 0;
}

static int ov7251_set_mode(struct ov7251_info *info, struct ov7251_mode *mode)
{
	int sensor_mode;
	int err;
	struct ov7251_reg reg_list[6];
	int offset = 0;

	if (mode->xres == 640 && mode->yres == 480) {
		sensor_mode = OV7251_MODE_640x480;
		pr_info("ov7251_set_mode 640x480\n");
	} else {
		pr_err("There is no this resolution no support %dX%d!!\n",
			mode->xres, mode->yres);
		return -EINVAL;
	}

	/* get a list of override regs for the asking frame length, */
	/* coarse integration time, and gain.                       */
	offset += ov7251_get_frame_length_regs(reg_list + offset,
					       mode->frame_length);
	offset += ov7251_get_coarse_time_regs(reg_list + offset,
					      mode->coarse_time);
	offset += ov7251_get_gain_reg(reg_list + offset, mode->gain);

	err = ov7251_write_table(info, mode_table[sensor_mode],
				 reg_list, offset);
	if (err)
		return err;

	info->mode = sensor_mode;
	return 0;
}

static int ov7251_set_frame_length(struct ov7251_info *info, u32 frame_length)
{
	u8 *b_ptr = info->i2c_trans_buf;

	*b_ptr++ = 0x38;
	*b_ptr++ = 0x0e;
	*b_ptr++ = (frame_length >> 8) & 0xff;
	*b_ptr++ = frame_length & 0xff;
	return ov7251_write_bulk_reg(info->i2c_client, info->i2c_trans_buf, 4);
}

static int ov7251_set_coarse_time(struct ov7251_info *info, u32 coarse_time)
{
	u8 *b_ptr = info->i2c_trans_buf;

	dev_dbg(&info->i2c_client->dev, "coarse_time 0x%x\n", coarse_time);

	*b_ptr++ = 0x35;
	*b_ptr++ = 0x00;
	*b_ptr++ = (coarse_time >> 12) & 0xff;
	*b_ptr++ = (coarse_time >> 4) & 0xff;
	*b_ptr++ = (coarse_time & 0xf) << 4;
	return ov7251_write_bulk_reg(info->i2c_client, info->i2c_trans_buf, 5);
}

static int ov7251_set_gain(struct ov7251_info *info, u16 gain)
{
	u8 *b_ptr = info->i2c_trans_buf;

	*b_ptr++ = 0x35;
	*b_ptr++ = 0x0b;
	*b_ptr++ = gain & 0xff;
	return ov7251_write_bulk_reg(info->i2c_client, info->i2c_trans_buf, 3);
}

static int ov7251_set_group_hold(struct ov7251_info *info,
				 struct ov7251_grouphold *gh)
{
	struct ov7251_reg reg_list[10];
	int offset = 0;

	reg_list[offset].addr = 0x3208;
	reg_list[offset].val = 0x00;
	offset++;
	if (gh->gain_enable)
		offset += ov7251_get_gain_reg(reg_list + offset, gh->gain);
	if (gh->frame_length_enable)
		offset += ov7251_get_frame_length_regs(reg_list + offset,
						       gh->frame_length);
	if (gh->coarse_time_enable)
		offset += ov7251_get_coarse_time_regs(reg_list + offset,
						      gh->coarse_time);
	reg_list[offset].addr = 0x3208;
	reg_list[offset].val = 0x10;
	offset++;
	reg_list[offset].addr = 0x3208;
	reg_list[offset].val = 0xa0;
	offset++;
	reg_list[offset].addr = OV7251_TABLE_END;

	return ov7251_write_table(info, reg_list, NULL, 0);
}

static int ov7251_get_sensor_id(struct ov7251_info *info)
{
	int ret = 0;
	int i;
	u8 bak = 0;

	dev_dbg(&info->i2c_client->dev, "%s\n", __func__);
	if (info->sensor_data.fuse_id_size)
		return 0;

	/* select bank 31 */
	ov7251_write_reg(info->i2c_client, 0x3d84, 31);
	for (i = 0; i < 8; i++) {
		ret |= ov7251_read_reg(info->i2c_client, 0x300a + i, &bak);
		info->sensor_data.fuse_id[i] = bak;
	}

	/* the stock driver reports two significant bytes */
	if (!ret)
		info->sensor_data.fuse_id_size = 2;

	return ret;
}

static long ov7251_ioctl(struct file *file,
			 unsigned int cmd, unsigned long arg)
{
	int err;
	struct ov7251_info *info = file->private_data;

	switch (cmd) {
	case OV7251_IOCTL_SET_MODE:
	{
		struct ov7251_mode mode;

		if (copy_from_user(&mode, (const void __user *)arg,
				   sizeof(struct ov7251_mode)))
			return -EFAULT;
		return ov7251_set_mode(info, &mode);
	}
	case OV7251_IOCTL_SET_FRAME_LENGTH:
		return ov7251_set_frame_length(info, (u32)arg);
	case OV7251_IOCTL_SET_COARSE_TIME:
		return ov7251_set_coarse_time(info, (u32)arg);
	case OV7251_IOCTL_SET_GAIN:
		return ov7251_set_gain(info, (u16)arg);
	case OV7251_IOCTL_SET_GROUP_HOLD:
	{
		struct ov7251_grouphold gh;

		if (copy_from_user(&gh, (const void __user *)arg,
				   sizeof(struct ov7251_grouphold)))
			return -EFAULT;
		return ov7251_set_group_hold(info, &gh);
	}
	case OV7251_IOCTL_GET_STATUS:
	{
		/* the stock ABI copies out two bytes */
		u8 status[2] = { 0, 0 };

		err = ov7251_read_reg(info->i2c_client, 0x0002, &status[0]);
		if (err)
			return err;
		if (copy_to_user((void __user *)arg, status, sizeof(status)))
			return -EFAULT;
		return 0;
	}
	case OV7251_IOCTL_GET_FUSEID:
		err = ov7251_get_sensor_id(info);
		if (err)
			return err;
		if (copy_to_user((void __user *)arg, &info->sensor_data,
				 sizeof(struct ov7251_sensordata)))
			return -EFAULT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int ov7251_open(struct inode *inode, struct file *file)
{
	struct miscdevice *miscdev = file->private_data;
	struct ov7251_info *info;
	int err;

	info = container_of(miscdev, struct ov7251_info, miscdev_info);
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

	err = ov7251_mclk_enable(info);
	if (err)
		dev_err(&info->i2c_client->dev, "%s: mclk enable failed %d\n",
			__func__, err);
	info->pdata->power_on(&info->power, info->pdata->sh_device);

	return 0;
}

static int ov7251_release(struct inode *inode, struct file *file)
{
	struct ov7251_info *info = file->private_data;

	if (info->pdata && info->pdata->power_off) {
		ov7251_mclk_disable(info);
		info->pdata->power_off(&info->power, info->pdata->sh_device);
	}
	file->private_data = NULL;
	/* warn if device is already released */
	WARN_ON(!atomic_xchg(&info->in_use, 0));
	return 0;
}

static void ov7251_regulator_get(struct ov7251_info *info,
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

static void ov7251_power_get(struct ov7251_info *info)
{
	struct ov7251_power_rail *pw = &info->power;

	ov7251_regulator_get(info, &pw->vdd_lv, "vdig_ov7251");
	ov7251_regulator_get(info, &pw->avdd_hv, "avdd_ov7251");
	ov7251_regulator_get(info, &pw->dvdd, "dvdd_ov7251");
	ov7251_regulator_get(info, &pw->avdd_af, "af_ov7251");
}

static void ov7251_power_put(struct ov7251_power_rail *pw)
{
	if (pw->avdd_af)
		regulator_put(pw->avdd_af);
	if (pw->avdd_hv)
		regulator_put(pw->avdd_hv);
	if (pw->vdd_lv)
		regulator_put(pw->vdd_lv);
	if (pw->dvdd)
		regulator_put(pw->dvdd);
	pw->avdd_af = pw->avdd_hv = pw->vdd_lv = pw->dvdd = NULL;
}

static const struct file_operations ov7251_fileops = {
	.owner = THIS_MODULE,
	.open = ov7251_open,
	.unlocked_ioctl = ov7251_ioctl,
	.release = ov7251_release,
};

static struct miscdevice ov7251_device = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "ov7251",
	.fops = &ov7251_fileops,
};

#ifdef CONFIG_DEBUG_FS
static int ov7251_stats_show(struct seq_file *s, void *data)
{
	struct ov7251_info *info = (struct ov7251_info *)(s->private);

	seq_printf(s, "%-20s : %-20s\n", "Name", "ov7251-debugfs-testing");
	seq_printf(s, "%-20s : 0x%X\n", "Current i2c-offset Addr",
			info->debug_i2c_offset);
	return 0;
}

static int ov7251_stats_open(struct inode *inode, struct file *file)
{
	return single_open(file, ov7251_stats_show, inode->i_private);
}

static const struct file_operations ov7251_stats_fops = {
	.open       = ov7251_stats_open,
	.read       = seq_read,
	.llseek     = seq_lseek,
	.release    = single_release,
};

static int debug_i2c_offset_w(void *data, u64 val)
{
	struct ov7251_info *info = (struct ov7251_info *)(data);

	info->debug_i2c_offset = (u32)val;
	return 0;
}

static int debug_i2c_offset_r(void *data, u64 *val)
{
	struct ov7251_info *info = (struct ov7251_info *)(data);

	*val = (u64)info->debug_i2c_offset;
	return 0;
}

static int debug_i2c_read(void *data, u64 *val)
{
	struct ov7251_info *info = (struct ov7251_info *)(data);
	u8 temp1 = 0;
	u8 temp2 = 0;

	if (ov7251_read_reg(info->i2c_client,
				info->debug_i2c_offset, &temp1)
		|| ov7251_read_reg(info->i2c_client,
			info->debug_i2c_offset + 1, &temp2)) {
		dev_err(&info->i2c_client->dev,
				"ov7251:%s failed\n", __func__);
		return -EIO;
	}
	*val = (u64)(temp1 << 8 | temp2);
	return 0;
}

static int debug_i2c_write(void *data, u64 val)
{
	struct ov7251_info *info = (struct ov7251_info *)(data);

	if (ov7251_write_reg(info->i2c_client,
				info->debug_i2c_offset, (u8)val)) {
		dev_err(&info->i2c_client->dev, "ov7251:%s failed\n", __func__);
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

static int ov7251_debug_init(struct ov7251_info *info)
{
	info->debugfs_root = debugfs_create_dir(ov7251_device.name, NULL);
	if (!info->debugfs_root)
		goto err_out;

	if (!debugfs_create_file("stats", S_IRUGO,
			info->debugfs_root, info, &ov7251_stats_fops))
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

static int ov7251_probe(struct i2c_client *client,
			const struct i2c_device_id *id)
{
	struct ov7251_info *info;
	const char *mclk_name;
	int err;

	pr_info("ov7251: probing sensor.\n");

	if (!client->dev.platform_data) {
		dev_err(&client->dev, "%s: no platform data\n", __func__);
		return -ENODEV;
	}

	info = devm_kzalloc(&client->dev,
			sizeof(struct ov7251_info), GFP_KERNEL);
	if (!info) {
		pr_err("ov7251:%s:Unable to allocate memory!\n", __func__);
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

	ov7251_power_get(info);

	memcpy(&info->miscdev_info, &ov7251_device, sizeof(struct miscdevice));

	err = misc_register(&info->miscdev_info);
	if (err) {
		ov7251_power_put(&info->power);
		pr_err("ov7251:%s:Unable to register misc device!\n", __func__);
		return err;
	}

	i2c_set_clientdata(client, info);

#ifdef CONFIG_DEBUG_FS
	ov7251_debug_init(info);
#endif

	return 0;
}

static int ov7251_remove(struct i2c_client *client)
{
	struct ov7251_info *info = i2c_get_clientdata(client);

	misc_deregister(&info->miscdev_info);
	ov7251_power_put(&info->power);
#ifdef CONFIG_DEBUG_FS
	debugfs_remove_recursive(info->debugfs_root);
#endif
	return 0;
}

static const struct i2c_device_id ov7251_id[] = {
	{ "ov7251", 0 },
	{ },
};

MODULE_DEVICE_TABLE(i2c, ov7251_id);

static struct i2c_driver ov7251_i2c_driver = {
	.driver = {
		.name = "ov7251",
		.owner = THIS_MODULE,
	},
	.probe = ov7251_probe,
	.remove = ov7251_remove,
	.id_table = ov7251_id,
};

static int __init ov7251_init(void)
{
	pr_info("ov7251 sensor driver loading\n");
	return i2c_add_driver(&ov7251_i2c_driver);
}

static void __exit ov7251_exit(void)
{
	i2c_del_driver(&ov7251_i2c_driver);
}

module_init(ov7251_init);
module_exit(ov7251_exit);
MODULE_LICENSE("GPL v2");
