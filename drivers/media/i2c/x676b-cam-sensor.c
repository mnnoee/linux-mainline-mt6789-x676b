// SPDX-License-Identifier: GPL-2.0
/*
 * X676B (MT6789) camera sensor driver.
 *
 * Probes the three fitted raw sensors, routes the 24 MHz MCLK, powers the
 * shared camera rails (through the cam-mclk helper) and registers a V4L2
 * subdev.  GC02M1 streaming is fully implemented; S5KHM6SX/HI1631Q provide
 * identification and format negotiation until their init tables land.
 */
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/regulator/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/x676b-cam-mclk.h>
#include <media/media-entity.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-subdev.h>

#include "x676b-cam-gc02m1.h"
#include "x676b-cam-s5khm6sx.h"
#include "x676b-cam-hi1631q.h"

#define X676B_BURST_SIZE 128

enum x676b_sensor_model {
	X676B_S5KHM6SX,
	X676B_HI1631Q,
	X676B_GC02M1,
};

struct x676b_sensor {
	struct i2c_client *client;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrl_handler;
	struct gpio_desc *reset;
	struct gpio_desc *pdn;
	struct gpio_desc *vcama;
	struct gpio_desc *af;
	struct regulator *vcamd;
	enum x676b_sensor_model model;
	u32 mux;
	u32 chip_id;
	u32 width;
	u32 height;
	u32 code;
	u32 lanes;
	u32 link_freq;
	s64 link_freq_menu;
	u64 pixel_rate;
	bool streaming;
};

static int x676b_i2c_read(struct i2c_client *c, const u8 *w, int wlen,
			  u8 *r, int rlen)
{
	struct i2c_msg m[2] = {
		{ .addr = c->addr, .flags = 0, .len = wlen, .buf = (u8 *)w },
		{ .addr = c->addr, .flags = I2C_M_RD, .len = rlen, .buf = r },
	};

	return i2c_transfer(c->adapter, m, 2) == 2 ? 0 : -EIO;
}

static int x676b_i2c_write8(struct i2c_client *c, u8 reg, u8 val)
{
	u8 b[2] = { reg, val };
	struct i2c_msg m = { .addr = c->addr, .flags = 0, .len = 2, .buf = b };

	return i2c_transfer(c->adapter, &m, 1) == 1 ? 0 : -EIO;
}

static int x676b_i2c_write16x8(struct i2c_client *c, u16 reg, u8 val)
{
	u8 b[3] = { reg >> 8, reg & 0xff, val };
	struct i2c_msg m = { .addr = c->addr, .flags = 0, .len = 3, .buf = b };

	return i2c_transfer(c->adapter, &m, 1) == 1 ? 0 : -EIO;
}

static int x676b_i2c_write16x16(struct i2c_client *c, u16 reg, u16 val)
{
	u8 b[4] = { reg >> 8, reg & 0xff, val >> 8, val & 0xff };
	struct i2c_msg m = { .addr = c->addr, .flags = 0, .len = 4, .buf = b };

	return i2c_transfer(c->adapter, &m, 1) == 1 ? 0 : -EIO;
}

static int x676b_i2c_write_burst(struct i2c_client *c, const u8 *buf, int len)
{
	struct i2c_msg m = { .addr = c->addr, .flags = 0, .len = len,
			     .buf = (u8 *)buf };

	return i2c_transfer(c->adapter, &m, 1) == 1 ? 0 : -EIO;
}

/*
 * Samsung "long" write protocol: 0x6028/0x602a latch a 32-bit address,
 * 0x6f12 is the data port for it; every other register is a plain
 * 16-bit address + 16-bit data write.
 */
static int x676b_sensor_write_table16(struct x676b_sensor *s,
				      const struct x676b_reg16 *tab,
				      unsigned int n)
{
	u32 addr = 0;
	u32 hw_addr = 0;
	u8 burst[X676B_BURST_SIZE];
	int burst_len = 0;
	bool hw_valid = false;
	unsigned int i;

	for (i = 0; i < n; i++) {
		u16 reg = tab[i].reg;
		u16 val = tab[i].val;
		int ret;

		if (reg == 0x6028) {
			addr = (addr & 0x0000ffff) | ((u32)val << 16);
			continue;
		}
		if (reg == 0x602a) {
			addr = (addr & 0xffff0000) | val;
			continue;
		}
		if (reg == 0x6f12) {
			u8 *b = burst + burst_len;

			/* pack consecutive words into one I2C burst */
			b[0] = 0x6f;
			b[1] = 0x12;
			b[2] = val >> 8;
			b[3] = val & 0xff;
			burst_len += 4;
			addr += 2;
			if (burst_len + 4 <= X676B_BURST_SIZE &&
			    i + 1 < n && tab[i + 1].reg == 0x6f12)
				continue;

			/* flush */
			if (!hw_valid || hw_addr != addr - burst_len / 2) {
				ret = x676b_i2c_write16x16(s->client, 0x6028,
							   (addr - burst_len / 2) >> 16);
				if (!ret)
					ret = x676b_i2c_write16x16(s->client,
								   0x602a,
								   (addr - burst_len / 2) & 0xffff);
				if (ret) {
					dev_err(&s->client->dev,
						"addr write fail at [%d]\n", i);
					return ret;
				}
			}
			ret = x676b_i2c_write_burst(s->client, burst, burst_len);
			if (ret) {
				dev_err(&s->client->dev,
					"burst fail at [%d] addr=%#x len=%d ret=%d\n",
					i, addr - burst_len / 2, burst_len, ret);
				return ret;
			}
			hw_addr = addr;
			hw_valid = true;
			burst_len = 0;
			continue;
		}

		ret = x676b_i2c_write16x16(s->client, reg, val);
		if (ret) {
			dev_err(&s->client->dev,
				"i2c fail at [%d] reg=0x%04x val=0x%04x ret=%d\n",
				i, reg, val, ret);
			return ret;
		}
		/* this sensor NAKs when written back to back */
		usleep_range(150, 250);
	}
	return 0;
}

static unsigned int gc02m1_test_pattern;
module_param(gc02m1_test_pattern, uint, 0644);
MODULE_PARM_DESC(gc02m1_test_pattern, "GC02M1 test pattern (page1 0x8c = 0x11)");

static unsigned int gc02m1_vts = 1276;
module_param(gc02m1_vts, uint, 0644);
MODULE_PARM_DESC(gc02m1_vts, "GC02M1 frame length (vertical total, vendor: 1276)");

static int x676b_sensor_write_table(struct x676b_sensor *s,
				    const struct x676b_reg *tab,
				    unsigned int n)
{
	unsigned int i;
	int ret;

	for (i = 0; i < n; i++) {
		if (tab[i].reg == X676B_REG_DELAY) {
			usleep_range(tab[i].val * 1000, tab[i].val * 1000 + 500);
			continue;
		}
		ret = x676b_i2c_write8(s->client, tab[i].reg, tab[i].val);
		if (ret)
			return ret;
	}
	return 0;
}

static int x676b_sensor_read_id(struct x676b_sensor *s, u32 *id)
{
	u8 w[2] = { 0x00, 0x00 };
	u8 r[2] = { 0, 0 };
	int ret;

	switch (s->model) {
	case X676B_S5KHM6SX:
		ret = x676b_i2c_read(s->client, w, 2, r, 2);
		if (ret)
			return ret;
		*id = (r[0] << 8) | r[1];
		return 0;
	case X676B_HI1631Q:
		w[0] = 0x07;
		w[1] = 0x16;
		ret = x676b_i2c_read(s->client, w, 2, &r[0], 1);
		if (ret)
			return ret;
		w[1] = 0x17;
		ret = x676b_i2c_read(s->client, w, 2, &r[1], 1);
		if (ret)
			return ret;
		*id = (r[0] << 8) | r[1];
		return 0;
	case X676B_GC02M1:
		w[0] = 0xf0;
		ret = x676b_i2c_read(s->client, w, 1, r, 2);
		if (ret)
			return ret;
		*id = (r[0] << 8) | r[1];
		return 0;
	}
	return -EINVAL;
}

/* ------------------------------------------------------------------------- */
/* controls                                                                  */
/* ------------------------------------------------------------------------- */

static int x676b_gc02m1_set_exposure(struct x676b_sensor *s, u32 val)
{
	int ret;

	if (val < 4)
		val = 4;
	if (val > 0x3fff)
		val = 0x3fff;

	ret = x676b_i2c_write8(s->client, 0xfe, 0x00);
	if (ret)
		return ret;
	ret = x676b_i2c_write8(s->client, 0x03, (val >> 8) & 0x3f);
	if (ret)
		return ret;
	return x676b_i2c_write8(s->client, 0x04, val & 0xff);
}

static int x676b_gc02m1_set_gain(struct x676b_sensor *s, u32 gain)
{
	static const u16 agc[16][2] = {
		{ 1024, 0 }, { 1536, 1 }, { 2035, 2 }, { 2519, 3 },
		{ 3165, 4 }, { 3626, 5 }, { 4147, 6 }, { 4593, 7 },
		{ 5095, 8 }, { 5697, 9 }, { 6270, 10 }, { 6714, 11 },
		{ 7210, 12 }, { 7686, 13 }, { 8214, 14 }, { 10337, 15 },
	};
	u32 temp_gain;
	int idx;
	int ret;

	if (gain < 1024)
		gain = 1024;
	if (gain > 12 * 1024)
		gain = 12 * 1024;

	for (idx = 15; idx >= 0; idx--)
		if (gain >= agc[idx][0])
			break;
	if (idx < 0)
		idx = 0;

	ret = x676b_i2c_write8(s->client, 0xfe, 0x00);
	if (ret)
		return ret;
	ret = x676b_i2c_write8(s->client, 0xb6, agc[idx][1]);
	if (ret)
		return ret;
	temp_gain = gain * 1024 / agc[idx][0];
	ret = x676b_i2c_write8(s->client, 0xb1, (temp_gain >> 8) & 0x1f);
	if (ret)
		return ret;
	return x676b_i2c_write8(s->client, 0xb2, temp_gain & 0xff);
}

static int x676b_sensor_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct x676b_sensor *s = container_of(ctrl->handler,
					     struct x676b_sensor,
					     ctrl_handler);

	if (!s->streaming)
		return 0;
	if (s->model != X676B_GC02M1)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		return x676b_gc02m1_set_exposure(s, ctrl->val);
	case V4L2_CID_ANALOGUE_GAIN:
		return x676b_gc02m1_set_gain(s, ctrl->val);
	}
	return 0;
}

static const struct v4l2_ctrl_ops x676b_sensor_ctrl_ops = {
	.s_ctrl = x676b_sensor_s_ctrl,
};

/* ------------------------------------------------------------------------- */
/* streaming                                                                 */
/* ------------------------------------------------------------------------- */

static int x676b_sensor_power_up(struct x676b_sensor *s)
{
	int ret;

	ret = x676b_cam_power_on();
	if (ret)
		return ret;
	x676b_cam_mclk_select(s->mux);

	if (!IS_ERR_OR_NULL(s->vcamd)) {
		int r = regulator_set_voltage(s->vcamd, 1200000, 1200000);

		if (r)
			dev_warn(&s->client->dev, "vcamd set 1.2V: %d\n", r);
		r = regulator_enable(s->vcamd);
		if (r)
			dev_warn(&s->client->dev, "vcamd enable: %d\n", r);
	}
	if (s->vcama)
		gpiod_set_value_cansleep(s->vcama, 1);
	if (s->af)
		gpiod_set_value_cansleep(s->af, 1);
	if (s->pdn)
		gpiod_set_value_cansleep(s->pdn, 0);
	usleep_range(3000, 4000);

	if (s->reset) {
		gpiod_set_value_cansleep(s->reset, 0);
		usleep_range(2000, 3000);
		gpiod_set_value_cansleep(s->reset, 1);
	}
	usleep_range(10000, 12000);
	return 0;
}

static void x676b_sensor_power_down(struct x676b_sensor *s)
{
	if (s->reset)
		gpiod_set_value_cansleep(s->reset, 0);
	if (s->pdn)
		gpiod_set_value_cansleep(s->pdn, 1);
	if (s->af)
		gpiod_set_value_cansleep(s->af, 0);
	if (s->vcama)
		gpiod_set_value_cansleep(s->vcama, 0);
	if (!IS_ERR_OR_NULL(s->vcamd))
		regulator_disable(s->vcamd);
}

static int x676b_sensor_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct x676b_sensor *s = container_of(sd, struct x676b_sensor, sd);
	int ret;

	if (!enable) {
		if (s->streaming) {
			if (s->model == X676B_GC02M1) {
				x676b_i2c_write8(s->client, 0xfe, 0x00);
				x676b_i2c_write8(s->client, 0x3e, 0x00);
				msleep(20);
			} else if (s->model == X676B_S5KHM6SX) {
				x676b_i2c_write16x8(s->client, 0x0100, 0x00);
				msleep(20);
			} else if (s->model == X676B_HI1631Q) {
				x676b_i2c_write16x16(s->client, 0x0b00, 0x0000);
				msleep(20);
			}
			s->streaming = false;
			x676b_sensor_power_down(s);
		}
		return 0;
	}

	if (s->streaming)
		return 0;

	ret = x676b_sensor_power_up(s);
	if (ret)
		return ret;

	switch (s->model) {
	case X676B_GC02M1:
		ret = x676b_sensor_write_table(s, gc02m1_init_table,
					       ARRAY_SIZE(gc02m1_init_table));
		if (ret) {
			dev_err(&s->client->dev, "init table failed: %d\n", ret);
			break;
		}
		/*
		 * The vendor driver always updates the frame length through
		 * set_dummy() before streaming; the init table's 0x04f4
		 * (1268) is 8 lines shorter than the vendor's 1276.  The
		 * CAMSV IMGO pipeline needs those 8 lines of vertical
		 * blanking, otherwise the last 8 lines of every frame are
		 * lost and IMGO_ERR is raised at the frame end.
		 */
		x676b_i2c_write8(s->client, 0xfe, 0x00);
		x676b_i2c_write8(s->client, 0x41, (gc02m1_vts >> 8) & 0x3f);
		if (gc02m1_test_pattern) {
			x676b_i2c_write8(s->client, 0xfe, 0x01);
			x676b_i2c_write8(s->client, 0x8c, 0x11);
			x676b_i2c_write8(s->client, 0xfe, 0x00);
		}
		x676b_i2c_write8(s->client, 0x42, gc02m1_vts & 0xff);

		/* stream on */
		ret = x676b_i2c_write8(s->client, 0xfe, 0x00);
		if (!ret)
			ret = x676b_i2c_write8(s->client, 0x3e, 0x90);
		usleep_range(4000, 5000);
		if (!ret) {
			u8 page = 0xfe, reg, val, dump[6];
			unsigned int i;
			static const u8 probe[] = { 0x00, 0x03, 0x04, 0x3e, 0xf0 };
			static const u8 extra[] = { 0x01, 0x0e, 0x17, 0x18, 0x0f, 0x12,
						    0x24, 0x25, 0x26, 0x30,
						    0x31, 0x32, 0x33, 0xf7,
						    0xf8, 0xf9, 0xfa, 0xfc,
						    0xfd, 0x41, 0x42 };
			u8 ev[ARRAY_SIZE(extra)];

			x676b_i2c_write8(s->client, 0xfe, 0x00);
			x676b_i2c_read(s->client, &page, 1, &val, 1);
			dump[0] = val;
			for (i = 0; i < ARRAY_SIZE(probe); i++) {
				reg = probe[i];
				val = 0;
				x676b_i2c_read(s->client, &reg, 1, &val, 1);
				dump[i + 1] = val;
			}
			dev_info(&s->client->dev,
				 "stream_on rb: page=%#x id_hi=%#x shutter=%#x%02x 0x3e=%#x 0xf0=%#x\n",
				 dump[0], dump[1], dump[2], dump[3], dump[4],
				 dump[5]);
			for (i = 0; i < ARRAY_SIZE(extra); i++) {
				reg = extra[i];
				val = 0;
				x676b_i2c_read(s->client, &reg, 1, &val, 1);
				ev[i] = val;
			}
			dev_info(&s->client->dev,
				 "gc02m1 regs: 01=%#x 0e=%#x 17=%#x 18=%#x 0f=%#x 12=%#x 24=%#x 25=%#x 26=%#x 30=%#x 31=%#x 32=%#x 33=%#x f7=%#x f8=%#x f9=%#x fa=%#x fc=%#x fd=%#x\n",
				 ev[0], ev[1], ev[2], ev[3], ev[4], ev[5], ev[6],
				 ev[7], ev[8], ev[9], ev[10], ev[11], ev[12],
				 ev[13], ev[14], ev[15], ev[16], ev[17], ev[18]);
			dev_info(&s->client->dev, "vts: 41=%#x 42=%#x\n",
				 ev[19], ev[20]);
			if (dump[4] != 0x90)
				dev_warn(&s->client->dev,
					 "0x3e reads %#x (write-only or not streaming)\n",
					 dump[4]);
		}
		break;
	case X676B_S5KHM6SX:
		x676b_i2c_write16x16(s->client, 0xfcfc, 0x4000);
		x676b_i2c_write16x16(s->client, 0x0000, 0x0120);
		x676b_i2c_write16x16(s->client, 0x0000, 0x1ad6);
		x676b_i2c_write16x16(s->client, 0xfcfc, 0x4000);
		x676b_i2c_write16x16(s->client, 0x6010, 0x0001);
		msleep(50);
		ret = x676b_sensor_write_table16(s, s5khm6sx_init_table,
						 ARRAY_SIZE(s5khm6sx_init_table));
		if (!ret)
			usleep_range(10000, 12000);
		if (ret) {
			dev_err(&s->client->dev, "init table failed: %d\n",
				ret);
			break;
		}
		ret = x676b_sensor_write_table16(s, s5khm6sx_mode_table,
						 ARRAY_SIZE(s5khm6sx_mode_table));
		if (ret) {
			dev_err(&s->client->dev, "mode table failed: %d\n",
				ret);
			break;
		}
		usleep_range(10000, 12000);
		/* short_pre_hm6 sets 0x0b10=0x0100 (forces flat 64 black level) and 0x0202/0x0204=0 */
		x676b_i2c_write16x16(s->client, 0x0b10, 0x0000);
		x676b_i2c_write16x16(s->client, 0x0202, 0x0c00);
		x676b_i2c_write16x16(s->client, 0x0204, 0x0200);
		ret = x676b_i2c_write16x8(s->client, 0x0100, 0x01);
		usleep_range(20000, 22000);
		{
			u8 r16[2] = { 0x01, 0x00 }, v8 = 0;

			ret = x676b_i2c_read(s->client, r16, 2, &v8, 1);
			dev_info(&s->client->dev,
				 "s5khm6sx 0x0100 readback=%#x (ret %d)\n",
				 v8, ret);
		}
		break;
	case X676B_HI1631Q:
		ret = x676b_sensor_write_table16(s, hi1631q_init_table,
						 ARRAY_SIZE(hi1631q_init_table));
		if (!ret)
			ret = x676b_sensor_write_table16(s, hi1631q_preview_table,
							 ARRAY_SIZE(hi1631q_preview_table));
		if (!ret) {
			/* vendor streaming_control(): bytes [0x0b, 0x00, 0x01, 0x00] */
			ret = x676b_i2c_write16x16(s->client, 0x0b00, 0x0100);
			usleep_range(20000, 22000);
		}
		{
			u8 r16[2] = { 0x0b, 0x00 }, v16[2] = { 0, 0 };
			int rret = x676b_i2c_read(s->client, r16, 2, v16, 2);

			dev_info(&s->client->dev,
				 "hi1631q 0x0b00 readback=%#x%02x (ret %d)\n",
				 v16[0], v16[1], rret);
		}
		break;
	default:
		dev_err(&s->client->dev,
			"streaming not implemented for this sensor yet\n");
		ret = -EOPNOTSUPP;
		break;
	}

	if (ret) {
		x676b_sensor_power_down(s);
		dev_err(&s->client->dev, "stream on failed: %d\n", ret);
		return ret;
	}

	s->streaming = true;
	dev_info(&s->client->dev, "stream on (%ux%u, %u lane(s))\n",
		 s->width, s->height, s->lanes);
	return 0;
}

/* ------------------------------------------------------------------------- */
/* pads                                                                      */
/* ------------------------------------------------------------------------- */

static int x676b_sensor_enum_mbus_code(struct v4l2_subdev *sd,
				       struct v4l2_subdev_state *state,
				       struct v4l2_subdev_mbus_code_enum *code)
{
	struct x676b_sensor *s = container_of(sd, struct x676b_sensor, sd);

	if (code->index)
		return -EINVAL;
	code->code = s->code;
	return 0;
}

static int x676b_sensor_enum_frame_size(struct v4l2_subdev *sd,
					struct v4l2_subdev_state *state,
					struct v4l2_subdev_frame_size_enum *fse)
{
	struct x676b_sensor *s = container_of(sd, struct x676b_sensor, sd);

	if (fse->index || fse->code != s->code)
		return -EINVAL;
	fse->min_width = s->width;
	fse->max_width = s->width;
	fse->min_height = s->height;
	fse->max_height = s->height;
	return 0;
}

static int x676b_sensor_get_fmt(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_format *fmt)
{
	struct x676b_sensor *s = container_of(sd, struct x676b_sensor, sd);

	fmt->format.code = s->code;
	fmt->format.width = s->width;
	fmt->format.height = s->height;
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;
	return 0;
}

static int x676b_sensor_set_fmt(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *client_info,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_format *fmt)
{
	return x676b_sensor_get_fmt(sd, state, fmt);
}

static const struct v4l2_subdev_video_ops x676b_sensor_video_ops = {
	.s_stream = x676b_sensor_s_stream,
};

static const struct v4l2_subdev_pad_ops x676b_sensor_pad_ops = {
	.enum_mbus_code = x676b_sensor_enum_mbus_code,
	.enum_frame_size = x676b_sensor_enum_frame_size,
	.get_fmt = x676b_sensor_get_fmt,
	.set_fmt = x676b_sensor_set_fmt,
};

static const struct v4l2_subdev_ops x676b_sensor_ops = {
	.video = &x676b_sensor_video_ops,
	.pad = &x676b_sensor_pad_ops,
};

static DEFINE_MUTEX(x676b_sensor_lock);

static int x676b_sensor_ctrl_init(struct x676b_sensor *s)
{
	struct v4l2_ctrl_handler *hdl = &s->ctrl_handler;
	int ret;

	s->link_freq_menu = s->link_freq;
	ret = v4l2_ctrl_handler_init(hdl, 6);
	if (ret)
		return ret;

	v4l2_ctrl_new_int_menu(hdl, &x676b_sensor_ctrl_ops, V4L2_CID_LINK_FREQ,
			       0, 0, &s->link_freq_menu);

	v4l2_ctrl_new_std(hdl, &x676b_sensor_ctrl_ops, V4L2_CID_PIXEL_RATE,
			  s->pixel_rate, s->pixel_rate, 1, s->pixel_rate);
	v4l2_ctrl_new_std(hdl, &x676b_sensor_ctrl_ops, V4L2_CID_HBLANK,
			  0, 0xffff, 1, 592);
	v4l2_ctrl_new_std(hdl, &x676b_sensor_ctrl_ops, V4L2_CID_VBLANK,
			  0, 0xffff, 1, 76);
	v4l2_ctrl_new_std(hdl, &x676b_sensor_ctrl_ops, V4L2_CID_EXPOSURE,
			  4, 0x3fff, 1, 0x47d);
	v4l2_ctrl_new_std(hdl, &x676b_sensor_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  1024, 12 * 1024, 1, 1024);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}
	s->sd.ctrl_handler = hdl;
	return 0;
}

static int x676b_sensor_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct x676b_sensor *s;
	u32 id = 0;
	int ret;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	s->client = client;

	if (of_device_is_compatible(dev->of_node, "infinix,x676b-s5khm6sx")) {
		s->model = X676B_S5KHM6SX;
		s->code = MEDIA_BUS_FMT_SBGGR10_1X10;
		s->width = S5KHM6SX_WIDTH;
		s->height = S5KHM6SX_HEIGHT;
		s->lanes = S5KHM6SX_LANES;
		s->link_freq = 700000000ULL;
		s->pixel_rate = 1400000000ULL;
	} else if (of_device_is_compatible(dev->of_node,
					 "infinix,x676b-hi1631q")) {
		s->model = X676B_HI1631Q;
		s->code = MEDIA_BUS_FMT_SBGGR10_1X10;
		s->width = HI1631Q_WIDTH;
		s->height = HI1631Q_HEIGHT;
		s->lanes = HI1631Q_LANES;
		s->link_freq = 456000000ULL;
		s->pixel_rate = 1824000000ULL;
	} else {
		s->model = X676B_GC02M1;
		s->code = MEDIA_BUS_FMT_SBGGR10_1X10;
		s->width = 1600;
		s->height = 1200;
		s->lanes = 1;
		s->link_freq = 336000000ULL;
		s->pixel_rate = 67200000ULL;
	}

	of_property_read_u32(dev->of_node, "mclk-mux", &s->mux);
	of_property_read_u32(dev->of_node, "data-lanes", &s->lanes);
	s->vcamd = devm_regulator_get_optional(dev, "vcamd");
	if (IS_ERR(s->vcamd)) {
		if (PTR_ERR(s->vcamd) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		s->vcamd = NULL;
	}
	s->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	s->pdn = devm_gpiod_get_optional(dev, "pdn", GPIOD_OUT_HIGH);
	s->vcama = devm_gpiod_get_optional(dev, "vcama", GPIOD_OUT_LOW);
	s->af = devm_gpiod_get_optional(dev, "af", GPIOD_OUT_LOW);
	if (IS_ERR(s->reset) || IS_ERR(s->pdn) || IS_ERR(s->vcama) ||
	    IS_ERR(s->af))
		return -EPROBE_DEFER;

	mutex_lock(&x676b_sensor_lock);
	ret = x676b_cam_mclk_select(s->mux);
	if (ret) {
		mutex_unlock(&x676b_sensor_lock);
		return ret == -ENODEV ? -EPROBE_DEFER : ret;
	}
	ret = x676b_cam_power_on();
	if (ret) {
		mutex_unlock(&x676b_sensor_lock);
		return ret == -ENODEV ? -EPROBE_DEFER : ret;
	}

	if (s->vcama)
		gpiod_set_value_cansleep(s->vcama, 1);
	if (s->af)
		gpiod_set_value_cansleep(s->af, 1);
	if (s->pdn)
		gpiod_set_value_cansleep(s->pdn, 0);
	usleep_range(5000, 6000);
	if (s->reset) {
		gpiod_set_value_cansleep(s->reset, 0);
		usleep_range(5000, 6000);
		gpiod_set_value_cansleep(s->reset, 1);
	}
	msleep(50);

	ret = x676b_sensor_read_id(s, &id);
	s->chip_id = id;
	dev_info(dev, "chip id 0x%04x (read %s), %ux%u, %u lane(s)\n", id,
		 ret ? "failed" : "ok", s->width, s->height, s->lanes);
	mutex_unlock(&x676b_sensor_lock);

	v4l2_i2c_subdev_init(&s->sd, client, &x676b_sensor_ops);
	s->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&s->sd.entity, 1, &s->pad);
	if (ret)
		return ret;

	ret = x676b_sensor_ctrl_init(s);
	if (ret)
		goto err_entity;

	ret = v4l2_async_register_subdev(&s->sd);
	if (ret)
		goto err_ctrl;
	return 0;

err_ctrl:
	v4l2_ctrl_handler_free(&s->ctrl_handler);
err_entity:
	media_entity_cleanup(&s->sd.entity);
	return ret;
}

static void x676b_sensor_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct x676b_sensor *s = container_of(sd, struct x676b_sensor, sd);

	x676b_cam_power_off();
	v4l2_async_unregister_subdev(sd);
	v4l2_ctrl_handler_free(&s->ctrl_handler);
	media_entity_cleanup(&sd->entity);
}

static const struct of_device_id x676b_sensor_of_match[] = {
	{ .compatible = "infinix,x676b-s5khm6sx" },
	{ .compatible = "infinix,x676b-hi1631q" },
	{ .compatible = "infinix,x676b-gc02m1" },
	{ }
};
MODULE_DEVICE_TABLE(of, x676b_sensor_of_match);

static struct i2c_driver x676b_sensor_driver = {
	.driver = {
		.name = "x676b-cam-sensor",
		.of_match_table = x676b_sensor_of_match,
	},
	.probe = x676b_sensor_probe,
	.remove = x676b_sensor_remove,
};
module_i2c_driver(x676b_sensor_driver);

MODULE_DESCRIPTION("X676B camera sensor bring-up");
MODULE_LICENSE("GPL");
