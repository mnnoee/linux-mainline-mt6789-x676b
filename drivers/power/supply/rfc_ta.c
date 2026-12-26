// SPDX-License-Identifier: GPL-2.0-only
/*
 * Richtek RFC TA transport (X676B, stage 3a).
 *
 * Implements the wire format recovered from the stock rfc_ta.ko 1.0.1_G:
 *   read:  TX [reg][crc8(reg)]        RX [data][crc8(data)]
 *   write: TX [reg][len][data][crc8(reg,len,data)]
 * CRC-8 is polynomial 0x07, MSB-first (crc8_populate_msb).
 * The output setpoint is register 0xB2 (VTA mV[15:0] | ITA mA[31:16]).
 *
 * Deliberately NOT implemented / not enabled:
 *   - switching D+/D- to i2c7 (usb_switch); without it transfers just
 *     fail with -ENXIO and nothing is written;
 *   - authentication (0xB4 + SHA-256); key/order are unknown;
 *   - power writes: set_voltage_current() returns -EPERM unless the
 *     module parameter allow_power_writes=1 (which must not be used
 *     until docs/fastcharge/PE5_SAFETY.md gates are implemented).
 */

#include <linux/crc8.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/seq_file.h>

#define RFC_TA_REG_AUTH		0xb4
#define RFC_TA_REG_SETPOINT	0xb2
#define RFC_TA_MAX_XFER		32

struct rfc_ta {
	struct i2c_client *client;
	struct mutex lock;
	struct dentry *debugfs;
	u8 crc_tbl[256];
};

static bool allow_power_writes;
module_param(allow_power_writes, bool, 0444);
MODULE_PARM_DESC(allow_power_writes,
		 "Allow writing the TA setpoint (0xB2); unsafe until safety gates exist");

static u8 rfc_crc(struct rfc_ta *ta, const u8 *data, size_t len)
{
	return crc8(ta->crc_tbl, data, len, 0);
}

static int rfc_read(struct rfc_ta *ta, u8 reg, u8 *buf, int len)
{
	struct i2c_client *client = ta->client;
	u8 tx[2] = { reg, 0 };
	u8 rx[RFC_TA_MAX_XFER + 1];
	struct i2c_msg msgs[2];
	int ret;

	if (len <= 0 || len > RFC_TA_MAX_XFER)
		return -EINVAL;

	tx[1] = rfc_crc(ta, tx, 1);
	msgs[0].addr = client->addr;
	msgs[0].flags = 0;
	msgs[0].len = sizeof(tx);
	msgs[0].buf = tx;
	msgs[1].addr = client->addr;
	msgs[1].flags = I2C_M_RD;
	msgs[1].len = len + 1;
	msgs[1].buf = rx;

	ret = i2c_transfer(client->adapter, msgs, 2);
	if (ret != 2)
		return ret < 0 ? ret : -EIO;

	if (rfc_crc(ta, rx, len) != rx[len])
		return -EBADMSG;

	memcpy(buf, rx, len);
	return 0;
}

static int rfc_write(struct rfc_ta *ta, u8 reg, const u8 *buf, int len)
{
	struct i2c_client *client = ta->client;
	u8 tx[RFC_TA_MAX_XFER + 3];
	int ret;

	if (len <= 0 || len > RFC_TA_MAX_XFER)
		return -EINVAL;

	tx[0] = reg;
	tx[1] = len;
	memcpy(&tx[2], buf, len);
	tx[len + 2] = rfc_crc(ta, tx, len + 2);

	ret = i2c_transfer(client->adapter, &(struct i2c_msg){
		.addr = client->addr, .flags = 0,
		.len = len + 3, .buf = tx }, 1);
	if (ret != 1)
		return ret < 0 ? ret : -EIO;
	return 0;
}

static int rfc_dump_show(struct seq_file *s, void *unused)
{
	struct rfc_ta *ta = s->private;
	static const u8 regs[] = { 0xa0, 0xa4, 0xa5, 0xa6, 0xa7, 0xb2 };
	int i, ret;

	mutex_lock(&ta->lock);
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		u8 val[4] = { 0 };
		int len = regs[i] == 0xb2 ? 4 : 2;

		ret = rfc_read(ta, regs[i], val, len);
		if (ret)
			seq_printf(s, "0x%02x: error %d\n", regs[i], ret);
		else
			seq_printf(s, "0x%02x: %*phN\n", regs[i], len, val);
	}
	mutex_unlock(&ta->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(rfc_dump);

static int rfc_set_voltage_current(struct rfc_ta *ta, u16 mv, u16 ma)
{
	u32 setpoint, readback;
	int ret;

	if (!allow_power_writes)
		return -EPERM;

	mutex_lock(&ta->lock);
	ret = rfc_read(ta, RFC_TA_REG_SETPOINT, (u8 *)&setpoint, 4);
	if (ret)
		goto out;
	setpoint = (setpoint & 0xffff0000) | mv;
	setpoint = (setpoint & 0x0000ffff) | ((u32)ma << 16);
	ret = rfc_write(ta, RFC_TA_REG_SETPOINT, (u8 *)&setpoint, 4);
	if (ret)
		goto out;
	ret = rfc_read(ta, RFC_TA_REG_SETPOINT, (u8 *)&readback, 4);
	if (ret)
		goto out;
	if (readback != setpoint)
		ret = -EIO;
out:
	mutex_unlock(&ta->lock);
	return ret;
}

static int rfc_ta_probe(struct i2c_client *client)
{
	struct rfc_ta *ta;
	int ret;

	ta = devm_kzalloc(&client->dev, sizeof(*ta), GFP_KERNEL);
	if (!ta)
		return -ENOMEM;

	ta->client = client;
	mutex_init(&ta->lock);
	crc8_populate_msb(ta->crc_tbl, 0x07);
	i2c_set_clientdata(client, ta);

	ta->debugfs = debugfs_create_dir("rfc_ta", NULL);
	if (!IS_ERR_OR_NULL(ta->debugfs))
		debugfs_create_file("dump", 0444, ta->debugfs, ta,
				    &rfc_dump_fops);

	dev_info(&client->dev,
		 "RFC TA transport ready (no DPDM switch, power writes %s)\n",
		 allow_power_writes ? "ENABLED" : "blocked");
	return 0;
}

static void rfc_ta_remove(struct i2c_client *client)
{
	struct rfc_ta *ta = i2c_get_clientdata(client);

	debugfs_remove_recursive(ta->debugfs);
}

static const struct of_device_id rfc_ta_of_match[] = {
	{ .compatible = "richtek,rfc_ta" },
	{ }
};
MODULE_DEVICE_TABLE(of, rfc_ta_of_match);

static const struct i2c_device_id rfc_ta_i2c_id[] = {
	{ "rfc_ta", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, rfc_ta_i2c_id);

static struct i2c_driver rfc_ta_driver = {
	.driver = {
		.name = "rfc_ta",
		.of_match_table = rfc_ta_of_match,
	},
	.probe = rfc_ta_probe,
	.remove = rfc_ta_remove,
	.id_table = rfc_ta_i2c_id,
};
module_i2c_driver(rfc_ta_driver);

MODULE_AUTHOR("X676B mainline project");
MODULE_DESCRIPTION("Richtek RFC TA transport (CRC-8 framing, no DPDM switch)");
MODULE_LICENSE("GPL");
