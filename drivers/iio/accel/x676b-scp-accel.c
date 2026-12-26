// SPDX-License-Identifier: GPL-2.0
/*
 * X676B (MT6789) SCP sensorhub accelerometer via share memory.
 *
 * The tinysys SCP runs the sensorhub middleware and writes sensor records to
 * a ring buffer in the 0x8f000000 share-memory pool.  The vendor stack needs
 * an IPI doorbell to notice new records; this driver polls the ring instead,
 * which makes the accelerometer usable even before the SCP->AP mailbox path
 * is fully understood.
 *
 * Ring:  0x8f24e300, header {rp, wp, buffer_size, item_size=0x24}, data+0x10
 * Record: sensor_type u8, action u8, accuracy u8, pad u8, timestamp s64,
 *         value[6] s32.  For the MXC4005X (sensor_type 1) value[3..5] are
 *         floats in m/s^2.
 * List:  0x8f515e00, header {rp, wp, buffer_size, item_size=0x28}; entries
 *         are {sensor_type u8, pad[3], gain u32, name[16], vendor[16]}.
 */

#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/iio/iio.h>
#include <linux/iio/sysfs.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/seq_file.h>
#include <linux/string.h>
#include <linux/soc/mediatek/mtk-scp-tinysys.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#define X676B_SHARE_BASE	0x8f000000UL
#define X676B_SHARE_SIZE	0x5a0000UL
#define X676B_SENS_RING_OFF	0x24e300UL
#define X676B_SENS_SUPER_OFF	0x505e00UL
#define X676B_SENS_LIST_OFF	0x515e00UL
#define X676B_SENS_DEBUG_OFF	0x516e00UL
#define X676B_SENS_CUSTOM_W_OFF	0x518e00UL
#define X676B_SENS_CUSTOM_R_OFF	0x518f00UL

#define X676B_RING_HDR_SIZE	0x10
#define X676B_RING_ITEM_SIZE	0x24
#define X676B_LIST_ITEM_SIZE	0x28

#define SCP_IPI_OUT_SENSOR_CTRL		0x1d
#define SCP_IPI_IN_SENSOR_CTRL		0x1e
#define SCP_IPI_IN_SENSOR_NOTIFY	0x20

struct mtk_ipi_device {
	const char *name;
	void *scp;
};

struct x676b_accel {
	struct device *dev;
	void __iomem *share;
	struct iio_dev *indio;
	struct delayed_work poll_work;
	struct dentry *debugfs;
	struct mutex lock;
	struct completion ctrl_done;
	struct completion notify_done;
	u8 ctrl_reply[8];
	u32 ctrl_reply_len;
	u8 notify_reply[28];
	u32 notify_reply_len;
	u8 notify_wait_cmd;
/* accel, magnetometer, light, proximity */
#define X676B_NSENS 4
	u32 sensor_type[X676B_NSENS];
	u32 gain[X676B_NSENS];
	s32 latest[X676B_NSENS][3];
	s64 timestamp[X676B_NSENS];
	unsigned int poll_ms;
	bool force;
};

static unsigned int poll_ms = 20;
module_param(poll_ms, uint, 0644);
MODULE_PARM_DESC(poll_ms, "Ring poll interval in ms (0 disables polling)");

static bool force;
module_param(force, bool, 0644);
MODULE_PARM_DESC(force, "Parse stale records even when rp == wp");

static unsigned int step = 7;
module_param(step, uint, 0644);
MODULE_PARM_DESC(step,
		 "Sensorhub init steps: 1=NOTIFY(4), 2=SHM_CFG+list, 4=ENABLE (default 7)");

static u32 rd32(void __iomem *p)
{
	return readl(p);
}

static void wr32(void __iomem *p, u32 v)
{
	writel(v, p);
}

static void x676b_name(char *dst, size_t n, void __iomem *src);

static void x676b_init_defaults(struct x676b_accel *acc)
{
	/* SCP sensor types from the stock X676B sensor list. */
	/* AP-visible (remapped) sensor list types. */
	acc->sensor_type[0] = 1;  acc->gain[0] = 1000; /* mxc4005xc_acc */
	acc->sensor_type[1] = 2;  acc->gain[1] = 1000; /* mmc5603 */
	acc->sensor_type[2] = 5;  acc->gain[2] = 1;    /* stk33562_als */
	acc->sensor_type[3] = 8;  acc->gain[3] = 1;    /* stk33562_ps */
}

static int x676b_find_accel(struct x676b_accel *acc)
{
	void __iomem *list = acc->share + X676B_SENS_LIST_OFF;
	char name[17], extra[17];
	u32 rp = rd32(list + 0);
	u32 wp = rd32(list + 4);
	u32 cap = rd32(list + 8);
	u32 item = rd32(list + 12);
	u32 n, i;

	x676b_init_defaults(acc);
	if (item != X676B_LIST_ITEM_SIZE || cap > 0x100000 || !cap) {
		dev_warn(acc->dev, "bad list: item=%u cap=%u wp=%u\n",
			 item, cap, wp);
		return 0;
	}
	n = cap / item;
	if (!wp) {
		dev_info(acc->dev, "list empty: rp=%u wp=%u cap=%u item=%u\n",
			 rp, wp, cap, item);
		return 0;
	}
	if (wp <= cap)
		n = wp / item;
	if (n > 32)
		n = 32;
	for (i = 0; i < n; i++) {
		void __iomem *e = list + X676B_RING_HDR_SIZE + i * item;
		u8 type = readb(e);
		u32 id = rd32(e + 4);

		if (!type || type == 0xff)
			continue;
		x676b_name(name, sizeof(name), e + 8);
		x676b_name(extra, sizeof(extra), e + 0x18);
		if (!strncmp(name, "mxc4", 4) || !strncmp(name, "mmc5603", 7) ||
		    !strncmp(name, "stk", 3))
			dev_info(acc->dev, "list[%u] type=%u id=%u name=%s extra=%s\n",
				 i, type, id, name, extra);
		if (strstr(name, "mxc4") || strstr(name, "mxc4005")) {
			acc->sensor_type[0] = type;
			acc->gain[0] = id ? id : 1000;
		} else if (strstr(name, "mmc5603")) {
			acc->sensor_type[1] = type;
			acc->gain[1] = id ? id : 1000;
		} else if (strstr(name, "stk") || strstr(name, "stk3a5")) {
			if (strstr(name, "als") || strstr(name, "light")) {
				acc->sensor_type[2] = type;
				acc->gain[2] = id ? id : 1;
			} else if (strstr(name, "ps") || strstr(name, "prox")) {
				acc->sensor_type[3] = type;
				acc->gain[3] = id ? id : 1;
			} else {
				acc->sensor_type[2] = type;
				acc->gain[2] = id ? id : 1;
			}
		}
	}
	dev_info(acc->dev, "sensor types: accel=%u mag=%u light=%u prox=%u (list rp=%u wp=%u)\n",
		 acc->sensor_type[0], acc->sensor_type[1],
		 acc->sensor_type[2], acc->sensor_type[3], rp, wp);
	return 0;
}

static void x676b_read_ring(struct x676b_accel *acc)
{
	void __iomem *ring = acc->share + X676B_SENS_RING_OFF;
	void __iomem *data = ring + X676B_RING_HDR_SIZE;
	u32 rp = rd32(ring + 0);
	u32 wp = rd32(ring + 4);
	u32 capacity = rd32(ring + 8);
	u32 item = rd32(ring + 12);
	u32 pos;

	if (item != X676B_RING_ITEM_SIZE || capacity > 0x100000 || !capacity) {
		dev_warn_once(acc->dev, "bad ring: item=%u cap=%u\n", item, capacity);
		return;
	}
	if (rp == wp && !acc->force)
		return;
	if (rp == wp) {
		if (wp >= 8 * item) {
			rp = wp - 8 * item;
		} else {
			rp = 0;
			wp = min(8 * item, capacity);
		}
	}
	if (wp > capacity)
		wp = capacity;
	if (rp >= capacity)
		rp = 0;
	pos = rp;

	while (pos != wp) {
		u8 type = readb(data + pos);
		u8 action = readb(data + pos + 1);
		s64 ts = 0;
		s32 v0, v1, v2;
		int idx;

		for (idx = 0; idx < X676B_NSENS; idx++)
			if (type == acc->sensor_type[idx])
				break;
		if (idx == X676B_NSENS || action != 0)
			goto next;
		{
			u32 gain = acc->gain[idx] ? acc->gain[idx] : 1000;

			memcpy_fromio(&ts, data + pos + 4, sizeof(ts));
			memcpy_fromio(&v0, data + pos + 0x0c, 4);
			memcpy_fromio(&v1, data + pos + 0x10, 4);
			memcpy_fromio(&v2, data + pos + 0x14, 4);
			/* Vector sensors: value[0..2] raw milli-units/gain. */
			if (idx < 2) {
				acc->latest[idx][0] = div_s64((s64)v0 * 1000, gain);
				acc->latest[idx][1] = div_s64((s64)v1 * 1000, gain);
				acc->latest[idx][2] = div_s64((s64)v2 * 1000, gain);
			} else {
				acc->latest[idx][0] = v0;
			}
			acc->timestamp[idx] = ts;
		}
next:
		pos += item;
		if (pos >= capacity)
			pos = 0;
		if (pos == rp)
			break;
	}
	if (rp != wp)
		wr32(ring + 0, wp); /* publish the read position */
}

static void x676b_poll_work(struct work_struct *work)
{
	struct x676b_accel *acc = container_of(to_delayed_work(work),
					      struct x676b_accel, poll_work);

	mutex_lock(&acc->lock);
	x676b_read_ring(acc);
	mutex_unlock(&acc->lock);

	if (acc->poll_ms)
		schedule_delayed_work(&acc->poll_work,
				      msecs_to_jiffies(acc->poll_ms));
}

static int x676b_read_raw(struct iio_dev *indio_dev,
			  struct iio_chan_spec const *chan,
			  int *val, int *val2, long mask)
{
	struct x676b_accel *acc = iio_priv(indio_dev);

	switch (mask) {
	case IIO_CHAN_INFO_RAW: {
		int idx, axis = 0;

		switch (chan->type) {
		case IIO_ACCEL: idx = 0; break;
		case IIO_MAGN: idx = 1; break;
		case IIO_LIGHT: idx = 2; break;
		case IIO_PROXIMITY: idx = 3; break;
		default: return -EINVAL;
		}
		if (idx < 2) {
			if (chan->channel2 == IIO_MOD_Y)
				axis = 1;
			else if (chan->channel2 == IIO_MOD_Z)
				axis = 2;
		}
		mutex_lock(&acc->lock);
		*val = acc->latest[idx][axis];
		mutex_unlock(&acc->lock);
		return IIO_VAL_INT;
	}
	case IIO_CHAN_INFO_SCALE:
		*val = 0;
		*val2 = (chan->type == IIO_ACCEL || chan->type == IIO_MAGN) ?
			1000 : 1;
		return IIO_VAL_INT_PLUS_MICRO;
	case IIO_CHAN_INFO_SAMP_FREQ:
		*val = acc->poll_ms ? 1000 / acc->poll_ms : 0;
		return IIO_VAL_INT;
	default:
		return -EINVAL;
	}
}

static void x676b_name(char *dst, size_t n, void __iomem *src)
{
	size_t i;

	for (i = 0; i + 1 < n; i++) {
		u8 c = readb(src + i);

		if (!c)
			break;
		dst[i] = (c >= 0x20 && c < 0x7f) ? c : '.';
	}
	dst[i] = 0;
}

static int x676b_debug_show(struct seq_file *s, void *unused)
{
	struct x676b_accel *acc = s->private;
	void __iomem *list = acc->share + X676B_SENS_LIST_OFF;
	void __iomem *ring = acc->share + X676B_SENS_RING_OFF;
	void __iomem *data = ring + X676B_RING_HDR_SIZE;
	u32 rp, wp, cap, item, pos, start;
	char name[17], vendor[17];
	int i;

	{
		u32 lwp = rd32(list + 4), litem = rd32(list + 12);
		u32 n = (litem == X676B_LIST_ITEM_SIZE && lwp <= 0x100000) ?
			lwp / litem : 0;

		if (n > 32)
			n = 32;
		seq_printf(s, "list: rp=%u wp=%u size=%u item=%u (showing %u)\n",
			   rd32(list + 0), lwp, rd32(list + 8), litem, n);
		for (i = 0; i < n; i++) {
			void __iomem *e = list + X676B_RING_HDR_SIZE + i * litem;
			u8 type = readb(e);

			if (type == 0 || type == 0xff)
				continue;
			x676b_name(name, sizeof(name), e + 8);
			x676b_name(vendor, sizeof(vendor), e + 24);
			seq_printf(s, "  type=%u gain=%u name=%s vendor=%s\n",
				   type, rd32(e + 4), name, vendor);
		}
	}

	rp = rd32(ring + 0);
	wp = rd32(ring + 4);
	cap = rd32(ring + 8);
	item = rd32(ring + 12);
	seq_printf(s, "ring: rp=%u wp=%u size=%u item=%u\n", rp, wp, cap, item);
	if (item != X676B_RING_ITEM_SIZE || wp > cap)
		return 0;
	{
		u32 counts[256] = { };
		u32 p;

		for (p = 0; p < wp; p += item)
			counts[readb(data + p)]++;
		seq_puts(s, "ring type counts:");
		for (i = 0; i < 256; i++)
			if (counts[i])
				seq_printf(s, " %d:%u", i, counts[i]);
		seq_puts(s, "\n");
	}
	start = (wp >= 64 * item) ? wp - 64 * item : 0;
	for (pos = start; pos < wp; pos += item) {
		u8 type = readb(data + pos);
		u8 action = readb(data + pos + 1);
		s64 ts;
		s32 v[6];
		int j;

		memcpy_fromio(&ts, data + pos + 4, sizeof(ts));
		for (j = 0; j < 6; j++)
			memcpy_fromio(&v[j], data + pos + 12 + j * 4, 4);
		seq_printf(s, "  type=%u act=%u ts=%lld v=%d,%d,%d,%d,%d,%d\n",
			   type, action, ts, v[0], v[1], v[2], v[3], v[4], v[5]);
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(x676b_debug);

static const struct iio_info x676b_info = {
	.read_raw = x676b_read_raw,
};

#define X676B_VEC_CHAN(_type, _axis) {				\
	.type = _type,						\
	.modified = 1,						\
	.channel2 = IIO_MOD_##_axis,				\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),		\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |	\
				    BIT(IIO_CHAN_INFO_SAMP_FREQ), \
	.scan_index = 0,					\
	.scan_type = { .sign = 's', .realbits = 32,		\
		       .storagebits = 32, .endianness = IIO_LE }, \
}

#define X676B_SCALAR_CHAN(_type) {				\
	.type = _type,						\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |		\
			      BIT(IIO_CHAN_INFO_SCALE),		\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ), \
	.scan_index = 0,					\
	.scan_type = { .sign = 's', .realbits = 32,		\
		       .storagebits = 32, .endianness = IIO_LE }, \
}

static const struct iio_chan_spec x676b_channels[] = {
	X676B_VEC_CHAN(IIO_ACCEL, X),
	X676B_VEC_CHAN(IIO_ACCEL, Y),
	X676B_VEC_CHAN(IIO_ACCEL, Z),
	X676B_VEC_CHAN(IIO_MAGN, X),
	X676B_VEC_CHAN(IIO_MAGN, Y),
	X676B_VEC_CHAN(IIO_MAGN, Z),
	X676B_SCALAR_CHAN(IIO_LIGHT),
	X676B_SCALAR_CHAN(IIO_PROXIMITY),
};

static u8 tiny_crc8(const u8 *p, int len)
{
	static const u8 t[32] = {
		0x00, 0x5e, 0xbc, 0xe2, 0x61, 0x3f, 0xdd, 0x83,
		0xc2, 0x9c, 0x7e, 0x20, 0xa3, 0xfd, 0x1f, 0x41,
		0x00, 0x9d, 0x23, 0xbe, 0x46, 0xdb, 0x65, 0xf8,
		0x8c, 0x11, 0xaf, 0x32, 0xca, 0x57, 0xe9, 0x74,
	};
	u8 crc = 0;

	while (len-- > 0) {
		crc ^= *p++;
		crc = t[crc & 0xf] ^ t[0x10 | (crc >> 4)];
	}
	return crc;
}

static int x676b_ipi_cb(unsigned int id, void *prdata, void *data,
			unsigned int len)
{
	struct x676b_accel *acc = prdata;
	const u8 *b = data;

	if (id == SCP_IPI_IN_SENSOR_CTRL) {
		memset(acc->ctrl_reply, 0, sizeof(acc->ctrl_reply));
		acc->ctrl_reply_len = min_t(u32, len, sizeof(acc->ctrl_reply));
		memcpy(acc->ctrl_reply, b, acc->ctrl_reply_len);
		dev_info(acc->dev, "ctrl reply len=%u: %02x %02x %02x %02x %02x %02x %02x %02x\n",
			 len, acc->ctrl_reply[0], acc->ctrl_reply[1],
			 acc->ctrl_reply[2], acc->ctrl_reply[3],
			 acc->ctrl_reply[4], acc->ctrl_reply[5],
			 acc->ctrl_reply[6], acc->ctrl_reply[7]);
		complete(&acc->ctrl_done);
	} else if (id == SCP_IPI_IN_SENSOR_NOTIFY) {
		if (len >= 5 && acc->notify_wait_cmd &&
		    b[2] == acc->notify_wait_cmd) {
			acc->notify_reply_len = min_t(u32, len,
						      sizeof(acc->notify_reply));
			memcpy(acc->notify_reply, b, acc->notify_reply_len);
			dev_info(acc->dev, "notify reply len=%u: %02x %02x %02x %02x %02x\n",
				 len, b[0], b[1], b[2], b[3], b[4]);
			complete(&acc->notify_done);
		}
	}
	return 0;
}

static void x676b_init_ring_hdr(void __iomem *base, u32 total_sz, u32 item_sz)
{
	u32 cap = ((total_sz - X676B_RING_HDR_SIZE) / item_sz) * item_sz;

	wr32(base + 0x00, 0);
	wr32(base + 0x04, 0);
	wr32(base + 0x08, cap);
	wr32(base + 0x0c, item_sz);
}

static int x676b_ctrl_cmd(struct x676b_accel *acc, u8 *pkt, unsigned int bytes,
			  const char *what)
{
	unsigned int slots = DIV_ROUND_UP(bytes, 4);
	int ret;

	if (!mtk_scp_is_ready()) {
		dev_warn(acc->dev, "%s: SCP not ready, skip IPI\n", what);
		return -ENODEV;
	}
	reinit_completion(&acc->ctrl_done);
	acc->ctrl_reply_len = 0;
	ret = mtk_ipi_send(&scp_ipidev, SCP_IPI_OUT_SENSOR_CTRL, 0, pkt,
			   slots, 200);
	if (ret) {
		dev_warn(acc->dev, "%s IPI send -> %d\n", what, ret);
		return ret;
	}
	if (!wait_for_completion_timeout(&acc->ctrl_done,
					 msecs_to_jiffies(400))) {
		dev_warn(acc->dev, "%s control reply timeout\n", what);
		return -ETIMEDOUT;
	}
	dev_info(acc->dev, "%s reply: %02x %02x %02x %02x %02x\n", what,
		 acc->ctrl_reply[0], acc->ctrl_reply[1],
		 acc->ctrl_reply[2], acc->ctrl_reply[3],
		 acc->ctrl_reply[4]);
	return 0;
}

static int x676b_notify_cmd(struct x676b_accel *acc, u8 *pkt,
			    const char *what, int wait_ms)
{
	int ret;

	if (!mtk_scp_is_ready()) {
		dev_warn(acc->dev, "%s: SCP not ready, skip IPI\n", what);
		return -ENODEV;
	}
	reinit_completion(&acc->notify_done);
	acc->notify_reply_len = 0;
	ret = mtk_ipi_send(&scp_ipidev, 0x1f, 0, pkt, 7, 200);
	if (ret) {
		dev_warn(acc->dev, "%s notify IPI send -> %d\n", what, ret);
		return ret;
	}
	if (wait_ms > 0) {
		if (!wait_for_completion_timeout(&acc->notify_done,
						 msecs_to_jiffies(wait_ms))) {
			dev_warn(acc->dev, "%s notify reply timeout\n", what);
			return -ETIMEDOUT;
		}
		dev_info(acc->dev, "%s reply: %02x %02x %02x %02x %02x ...\n", what,
			 acc->notify_reply[0], acc->notify_reply[1],
			 acc->notify_reply[2], acc->notify_reply[3],
			 acc->notify_reply[4]);
	}
	return 0;
}

static int x676b_get_phys_list_types(struct x676b_accel *acc, u8 *out, int max)
{
	void __iomem *list = acc->share + X676B_SENS_LIST_OFF;
	u32 cap = rd32(list + 8);
	u32 item = rd32(list + 12);
	u32 wp = rd32(list + 4);
	u32 n, i;
	int cnt = 0;

	if (item != X676B_LIST_ITEM_SIZE || !cap || wp > cap)
		return 0;
	n = min_t(u32, wp / item, 64);
	for (i = 0; i < n; i++) {
		void __iomem *e = list + X676B_RING_HDR_SIZE + i * item;
		u8 type = readb(e);
		char name[17];
		bool phys = false;
		int j;

		if (!type || type == 0xff)
			continue;
		x676b_name(name, sizeof(name), e + 8);
		phys = strstr(name, "mxc4") || strstr(name, "mxc4005") ||
		       strstr(name, "mmc5603") || strstr(name, "stk");
		if (!phys)
			continue;
		for (j = 0; j < cnt; j++)
			if (out[j] == type)
				break;
		if (j == cnt && cnt < max)
			out[cnt++] = type;
	}
	return cnt;
}

static void x676b_scp_sensorhub_init(struct x676b_accel *acc)
{
	static const u32 shm_addrs[6] = {
		X676B_SHARE_BASE + X676B_SENS_RING_OFF,
		X676B_SHARE_BASE + X676B_SENS_SUPER_OFF,
		X676B_SHARE_BASE + X676B_SENS_LIST_OFF,
		X676B_SHARE_BASE + X676B_SENS_DEBUG_OFF,
		X676B_SHARE_BASE + X676B_SENS_CUSTOM_W_OFF,
		X676B_SHARE_BASE + X676B_SENS_CUSTOM_R_OFF,
	};
	u8 pkt[44];
	u8 seq = 1;
	int i, ret;

	if (!scp_ipidev.scp || !mtk_scp_is_ready()) {
		dev_info(acc->dev, "SCP not ready (scp=%p), passive ring poll only\n",
			 scp_ipidev.scp);
		return;
	}

	ret = mtk_ipi_register(&scp_ipidev, SCP_IPI_IN_SENSOR_CTRL,
			       x676b_ipi_cb, acc, NULL);
	if (ret)
		dev_warn(acc->dev, "register ctrl IPI -> %d\n", ret);
	ret = mtk_ipi_register(&scp_ipidev, SCP_IPI_IN_SENSOR_NOTIFY,
			       x676b_ipi_cb, acc, NULL);
	if (ret)
		dev_warn(acc->dev, "register notify IPI -> %d\n", ret);

	/*
	 * The sensorhub drivers probe their chips when NOTIFY(4) wakes the
	 * tasks.  In the stock boot the AP only reacts seconds after SCP
	 * boots; right after the ready IPI the SCP I2C/power path is not
	 * ready yet and mxc4005 fails its first ID read (I2C NAK 0x80).
	 * Give the SCP ~1 s before triggering the probe.
	 */
	msleep(1000);

	/* Wake SCP sensorhub tasks: NOTIFY(4) with seq=0 sets 0x521ec = 1. */
	if (step & 1) {
		memset(pkt, 0, 28);
		pkt[0] = 0x00;
		pkt[1] = 0x00;
		pkt[2] = 0x04;
		pkt[3] = 0x00;
		pkt[4] = tiny_crc8(pkt, 4);
		/*
		 * The reply rides on IPI 0x20 together with sensor data
		 * notifications; waiting for it is not required (and the stock
		 * sensorhub answer was only observed before the rings were set
		 * up).  Give the wake task time to run instead.
		 */
		acc->notify_wait_cmd = 0;
		ret = x676b_notify_cmd(acc, pkt, "NOTIFY(4)", 0);
		dev_info(acc->dev, "NOTIFY(4) IPI -> %d\n", ret);
		msleep(100);
	}

	if (step & 2) {
		static const u32 ring_sz[6] = {
			0x100000, 0x10000, 0x1000, 0x2000, 0x100, 0x100,
		};
		static const u32 ring_item[6] = {
			0x24, 0x4c, 0x28, 0xfc8, 0x40, 0x40,
		};
		static const u32 ring_off[6] = {
			X676B_SENS_RING_OFF, X676B_SENS_SUPER_OFF,
			X676B_SENS_LIST_OFF, X676B_SENS_DEBUG_OFF,
			X676B_SENS_CUSTOM_W_OFF, X676B_SENS_CUSTOM_R_OFF,
		};
		int part, count, start;

		for (i = 0; i < 6; i++)
			x676b_init_ring_hdr(acc->share + ring_off[i],
					    ring_sz[i], ring_item[i]);
		wmb();

		/* Stock share_mem_config() sends 4 pairs, then the last 2. */
		for (part = 0; part < 2; part++) {
			start = part ? 4 : 0;
			count = part ? 2 : 4;
			memset(pkt, 0, sizeof(pkt));
			pkt[0] = seq++;
			pkt[1] = 0x01; /* non-zero type: firmware rejects remap==0 */
			pkt[2] = 0x0b; /* SHM_CFG */
			pkt[3] = 0x24; /* element size */
			pkt[4] = tiny_crc8(pkt, 4);
			pkt[8] = count;
			for (i = 0; i < count; i++) {
				u32 phys = shm_addrs[start + i];

				pkt[9 + i * 8] = start + i;
				put_unaligned_le32(phys, &pkt[13 + i * 8]);
			}
			ret = x676b_ctrl_cmd(acc, pkt, sizeof(pkt), "SHM_CFG");
			dev_info(acc->dev,
				 "SHM_CFG[%d] types %d..%d IPI -> %d\n",
				 part, start, start + count - 1, ret);
			msleep(50);
		}
		msleep(100);

		/* Request sensor list via NOTIFY(5): {seq, 0, 5, 0, crc}.
		 * The answer and data notifications share IPI 0x20, so do
		 * not use notify_done here: just allow publication to settle
		 * and scan the list ring directly. */
		memset(pkt, 0, 28);
		pkt[0] = seq++;
		pkt[1] = 0x00;
		pkt[2] = 0x05;
		pkt[3] = 0x00;
		pkt[4] = tiny_crc8(pkt, 4);
		acc->notify_wait_cmd = 0;
		ret = x676b_notify_cmd(acc, pkt, "GET_LIST", 0);
		dev_info(acc->dev, "GET_LIST IPI -> %d\n", ret);
		for (i = 0; i < 15; i++) {
			u8 found[8];

			if (x676b_get_phys_list_types(acc, found,
						      ARRAY_SIZE(found)) >= 4)
				break;
			msleep(100);
		}
		x676b_find_accel(acc);
	}

	if (step & 4) {
		/* ENABLE byte1 uses the AP-visible sensor type (the same
		 * value as the first byte of the sensor list record), which
		 * firmware remaps internally via the 0x4ab64 table. */
		static const u8 fallback_types[] = { 1, 2, 5, 8 };
		u8 types[8];
		int ntypes;

		ntypes = x676b_get_phys_list_types(acc, types, ARRAY_SIZE(types));
		if (!ntypes) {
			for (i = 0; i < ARRAY_SIZE(fallback_types); i++)
				types[i] = fallback_types[i];
			ntypes = ARRAY_SIZE(fallback_types);
			dev_info(acc->dev, "no list types yet, using defaults\n");
		}
		for (i = 0; i < ntypes; i++) {
			memset(pkt, 0, 24);
			pkt[0] = seq++;
			pkt[1] = types[i];
			pkt[2] = 0x01; /* ENABLE */
			pkt[3] = 0x10; /* 16 bytes */
			pkt[4] = tiny_crc8(pkt, 4);
			*(__le64 *)&pkt[8] = cpu_to_le64(20000000ULL);
			*(__le64 *)&pkt[16] = 0;
			ret = x676b_ctrl_cmd(acc, pkt, 24, "ENABLE");
			dev_info(acc->dev, "ENABLE sensor %u -> %d\n",
				 types[i], ret);
			msleep(20);
		}
		msleep(50);
		x676b_find_accel(acc);
	}
}

static int x676b_probe(struct platform_device *pdev)
{
	struct x676b_accel *acc;
	struct iio_dev *indio;
	int ret;

	indio = devm_iio_device_alloc(&pdev->dev, sizeof(*acc));
	if (!indio)
		return -ENOMEM;
	acc = iio_priv(indio);
	acc->dev = &pdev->dev;
	acc->poll_ms = poll_ms;
	acc->force = force;
	mutex_init(&acc->lock);
	init_completion(&acc->ctrl_done);
	init_completion(&acc->notify_done);
	INIT_DELAYED_WORK(&acc->poll_work, x676b_poll_work);

	acc->share = devm_ioremap_wc(&pdev->dev, X676B_SHARE_BASE,
				     X676B_SHARE_SIZE);
	if (!acc->share)
		return -ENOMEM;

	ret = x676b_find_accel(acc);
	if (ret)
		return ret;

	x676b_scp_sensorhub_init(acc);
	x676b_read_ring(acc);

	indio->name = "x676b-scp-accel";
	indio->info = &x676b_info;
	indio->modes = INDIO_DIRECT_MODE;
	indio->channels = x676b_channels;
	indio->num_channels = ARRAY_SIZE(x676b_channels);
	platform_set_drvdata(pdev, indio);
	acc->indio = indio;

	ret = devm_iio_device_register(&pdev->dev, indio);
	if (ret)
		return ret;

	acc->debugfs = debugfs_create_file("x676b_scp_accel", 0444, NULL,
					   acc, &x676b_debug_fops);

	if (acc->poll_ms)
		schedule_delayed_work(&acc->poll_work,
				      msecs_to_jiffies(acc->poll_ms));
	dev_info(&pdev->dev, "registered, accel=%u mag=%u light=%u prox=%u poll=%ums\n",
		 acc->sensor_type[0], acc->sensor_type[1],
		 acc->sensor_type[2], acc->sensor_type[3], acc->poll_ms);
	return 0;
}

static void x676b_remove(struct platform_device *pdev)
{
	struct iio_dev *indio = platform_get_drvdata(pdev);
	struct x676b_accel *acc = iio_priv(indio);

	cancel_delayed_work_sync(&acc->poll_work);
	if (scp_ipidev.scp) {
		mtk_ipi_unregister(&scp_ipidev, SCP_IPI_IN_SENSOR_CTRL);
		mtk_ipi_unregister(&scp_ipidev, SCP_IPI_IN_SENSOR_NOTIFY);
	}
	debugfs_remove(acc->debugfs);
}

static struct platform_driver x676b_driver = {
	.probe = x676b_probe,
	.remove = x676b_remove,
	.driver = {
		.name = "x676b-scp-accel",
	},
};

static struct platform_device *x676b_pdev;

static int __init x676b_accel_init(void)
{
	int ret;

	ret = platform_driver_register(&x676b_driver);
	if (ret)
		return ret;
	x676b_pdev = platform_device_register_simple("x676b-scp-accel", -1,
						     NULL, 0);
	if (IS_ERR(x676b_pdev)) {
		platform_driver_unregister(&x676b_driver);
		return PTR_ERR(x676b_pdev);
	}
	return 0;
}

static void __exit x676b_accel_exit(void)
{
	platform_device_unregister(x676b_pdev);
	platform_driver_unregister(&x676b_driver);
}
module_init(x676b_accel_init);
module_exit(x676b_accel_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("X676B SCP share-memory accelerometer");
