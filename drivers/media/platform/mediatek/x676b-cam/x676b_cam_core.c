// SPDX-License-Identifier: GPL-2.0
/*
 * X676B (MT6789) camera capture driver: SENINF + MIPI CSI-2 RX -> CAMSV DMA.
 *
 * Media pipeline:
 *
 *     sensor subdev ---> x676b-cam (sink pad N) ---> /dev/video0
 *
 * Only one sensor is streamed at a time; the pad that userspace configures
 * with VIDIOC_SUBDEV_S_FMT selects the active CSI port.
 */
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/seq_file.h>
#include <linux/vmalloc.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>

#include "x676b_cam.h"
#include "x676b_cam_regs.h"


#define XCAM_DRIVER_NAME	"x676b-cam"

/*
 * Physical CSI port of each DT port, measured on stock Android:
 * cam0 (S5KHM6SX) sits on CSI1, cam2 (GC02M1) on CSI2, cam1 is a guess.
 */
static const unsigned int xcam_pad_to_csi[XCAM_MAX_CSI_PORTS] = { 1, 0, 2 };

static int force_csi_port = -1;
module_param(force_csi_port, int, 0644);
MODULE_PARM_DESC(force_csi_port, "force the CSI port of every pad (-1 = table)");
#define XCAM_MAX_BUFFERS	8

static struct xcam_dev *g_cam;

struct xcam_async {
	struct v4l2_async_connection asc;
	unsigned int port;
};

struct xcam_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

static inline struct xcam_buffer *to_xcam_buffer(struct vb2_v4l2_buffer *vb)
{
	return container_of(vb, struct xcam_buffer, vb);
}

/* ------------------------------------------------------------------------- */
/* V4L2 subdev                                                               */
/* ------------------------------------------------------------------------- */

static inline struct xcam_dev *sd_to_cam(struct v4l2_subdev *sd)
{
	return container_of(sd, struct xcam_dev, sd);
}

static int xcam_enum_mbus_code(struct v4l2_subdev *sd,
			       struct v4l2_subdev_state *state,
			       struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = MEDIA_BUS_FMT_SBGGR10_1X10;
	return 0;
}

static int xcam_enum_frame_size(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != MEDIA_BUS_FMT_SBGGR10_1X10)
		return -EINVAL;
	fse->min_width = 160;
	fse->max_width = 12000;
	fse->min_height = 120;
	fse->max_height = 9000;
	return 0;
}

static int xcam_get_fmt(struct v4l2_subdev *sd,
			struct v4l2_subdev_state *state,
			struct v4l2_subdev_format *fmt)
{
	struct xcam_dev *cam = sd_to_cam(sd);
	struct xcam_port *port;

	if (fmt->pad >= XCAM_MAX_CSI_PORTS) {
		fmt->format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
		fmt->format.width = 1600;
		fmt->format.height = 1200;
		fmt->format.field = V4L2_FIELD_NONE;
		fmt->format.colorspace = V4L2_COLORSPACE_RAW;
		return 0;
	}

	port = &cam->ports[fmt->pad];
	fmt->format.code = port->code ?: MEDIA_BUS_FMT_SBGGR10_1X10;
	fmt->format.width = port->width ?: 1600;
	fmt->format.height = port->height ?: 1200;
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;
	fmt->format.ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->format.quantization = V4L2_QUANTIZATION_DEFAULT;
	fmt->format.xfer_func = V4L2_XFER_FUNC_DEFAULT;
	return 0;
}

static int xcam_set_fmt(struct v4l2_subdev *sd,
			const struct v4l2_subdev_client_info *client_info,
			struct v4l2_subdev_state *state,
			struct v4l2_subdev_format *fmt)
{
	struct xcam_dev *cam = sd_to_cam(sd);
	struct xcam_port *port;
	struct v4l2_subdev_format src;

	if (fmt->pad >= XCAM_MAX_CSI_PORTS)
		return xcam_get_fmt(sd, state, fmt);

	port = &cam->ports[fmt->pad];
	mutex_lock(&cam->lock);
	port->code = fmt->format.code;
	port->width = fmt->format.width;
	port->height = fmt->format.height;
	cam->active = port;
	mutex_unlock(&cam->lock);

	xcam_get_fmt(sd, state, fmt);

	/* Propagate to the source pad so the video node sees it. */
	memset(&src, 0, sizeof(src));
	src.pad = XCAM_MAX_CSI_PORTS;
	src.which = V4L2_SUBDEV_FORMAT_ACTIVE;
	src.format.code = fmt->format.code;
	src.format.width = fmt->format.width;
	src.format.height = fmt->format.height;
	src.format.field = V4L2_FIELD_NONE;

	dev_dbg(cam->dev, "port%u fmt %ux%u code=%#x\n", fmt->pad,
		fmt->format.width, fmt->format.height, fmt->format.code);
	return 0;
}

static const struct v4l2_subdev_pad_ops xcam_pad_ops = {
	.enum_mbus_code = xcam_enum_mbus_code,
	.enum_frame_size = xcam_enum_frame_size,
	.get_fmt = xcam_get_fmt,
	.set_fmt = xcam_set_fmt,
};

static const struct v4l2_subdev_ops xcam_sd_ops = {
	.pad = &xcam_pad_ops,
};

static unsigned int active_port = 0xffffffff;
module_param(active_port, uint, 0644);
MODULE_PARM_DESC(active_port, "force the active camera port (0..2)");

static struct xcam_port *xcam_pick_port(struct xcam_dev *cam)
{
	unsigned int i;

	if (active_port < XCAM_MAX_CSI_PORTS &&
	    cam->ports[active_port].sensor)
		return &cam->ports[active_port];
	for (i = 0; i < XCAM_MAX_CSI_PORTS; i++) {
		struct media_link *link;

		if (!cam->ports[i].sensor)
			continue;
		list_for_each_entry(link, &cam->sd.entity.links, list) {
			if (link->sink->entity == &cam->sd.entity &&
			    link->sink->index == i &&
			    (link->flags & MEDIA_LNK_FL_ENABLED))
				return &cam->ports[i];
		}
	}
	if (cam->active && cam->active->sensor)
		return cam->active;
	for (i = 0; i < XCAM_MAX_CSI_PORTS; i++)
		if (cam->ports[i].sensor)
			return &cam->ports[i];
	return NULL;
}

/* ------------------------------------------------------------------------- */
/* vb2                                                                       */
/* ------------------------------------------------------------------------- */

static int xcam_queue_setup(struct vb2_queue *q, unsigned int *num_buffers,
			    unsigned int *num_planes, unsigned int sizes[],
			    struct device *alloc_devs[])
{
	struct xcam_dev *cam = vb2_get_drv_priv(q);
	struct xcam_port *port = xcam_pick_port(cam);
	unsigned int size;

	if (!port)
		return -EINVAL;
	cam->active = port;

	size = xcam_raw10_stride(port->width) * port->height;
	if (*num_planes) {
		if (sizes[0] < size)
			return -EINVAL;
		return 0;
	}
	sizes[0] = size;
	*num_planes = 1;
	return 0;
}

static int xcam_buf_prepare(struct vb2_buffer *vb)
{
	struct xcam_dev *cam = vb2_get_drv_priv(vb->vb2_queue);
	struct xcam_port *port = cam->active ?: xcam_pick_port(cam);
	unsigned int size;

	if (!port)
		return -EINVAL;
	size = xcam_raw10_stride(port->width) * port->height;

	if (vb2_plane_size(vb, 0) < size) {
		dev_err(cam->dev, "buffer too small\n");
		return -EINVAL;
	}
	vb2_set_plane_payload(vb, 0, size);
	return 0;
}

static void xcam_buf_queue(struct vb2_buffer *vb)
{
	struct xcam_dev *cam = vb2_get_drv_priv(vb->vb2_queue);
	struct xcam_buffer *buf = to_xcam_buffer(to_vb2_v4l2_buffer(vb));
	unsigned long flags;

	spin_lock_irqsave(&cam->buf_lock, flags);
	list_add_tail(&buf->list, &cam->buf_queue);
	spin_unlock_irqrestore(&cam->buf_lock, flags);
}

static int xcam_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct xcam_dev *cam = vb2_get_drv_priv(q);
	struct xcam_port *port = xcam_pick_port(cam);
	struct xcam_buffer *buf;
	unsigned long flags;
	dma_addr_t daddr;
	u32 stride;
	int ret;

	if (!port) {
		dev_err(cam->dev, "no camera sensor bound\n");
		return -ENODEV;
	}
	cam->active = port;

	spin_lock_irqsave(&cam->buf_lock, flags);
	buf = list_first_entry_or_null(&cam->buf_queue, struct xcam_buffer,
				       list);
	if (buf)
		list_del_init(&buf->list);
	spin_unlock_irqrestore(&cam->buf_lock, flags);
	if (!buf)
		return -ENOMEM;

	stride = xcam_raw10_stride(port->width);	/* 8-byte aligned RAW10 */

	ret = xcam_hw_power_on(cam);
	if (ret)
		return ret;

	ret = xcam_hw_port_config(cam, port);
	if (ret)
		goto err_power;

	{
		dma_addr_t *cookie = vb2_plane_cookie(&buf->vb.vb2_buf, 0);

		if (!cookie || !*cookie) {
			dev_err(cam->dev,
				"buffer %u has no DMA cookie (mem_priv %p)\n",
				buf->vb.vb2_buf.index,
				buf->vb.vb2_buf.planes[0].mem_priv);
			return -EINVAL;
		}
		daddr = *cookie;
	}
	xcam_hw_camsv_config(cam, port, daddr, stride, port->height);

	cam->cur_buf = &buf->vb;
	cam->sequence = 0;
	cam->stats.frames = 0;
	cam->stats.irq_count = 0;
	cam->stats.storm = 0;
	cam->irq_muted = false;

	dev_info(cam->dev, "stream on: csi%u %ux%u lanes=%u stride=%u iova=%pad\n",
		 port->csi_port, port->width, port->height, port->lanes,
		 stride, &daddr);

	{
		struct v4l2_subdev_format fmt = {
			.which = V4L2_SUBDEV_FORMAT_ACTIVE,
			.pad = 0,
		};

		fmt.format.code = port->code;
		fmt.format.width = port->width;
		fmt.format.height = port->height;
		fmt.format.field = V4L2_FIELD_NONE;
		v4l2_subdev_call(port->sensor, pad, set_fmt, NULL, NULL, &fmt);
	}

	xcam_dump_regs(cam, "before stream");

	if (xcam_hw_start_before_sensor())
		xcam_hw_camsv_start(cam);

	ret = v4l2_subdev_call(port->sensor, video, s_stream, 1);
	if (ret) {
		dev_err(cam->dev, "sensor s_stream failed: %d\n", ret);
		goto err_port;
	}

	if (!xcam_hw_start_before_sensor())
		xcam_hw_camsv_start(cam);
	port->streaming = true;
	return 0;

err_port:
	xcam_hw_port_disable(cam, port);
err_power:
	xcam_hw_power_off(cam);
	spin_lock_irqsave(&cam->buf_lock, flags);
	if (cam->cur_buf) {
		vb2_buffer_done(&cam->cur_buf->vb2_buf, VB2_BUF_STATE_QUEUED);
		cam->cur_buf = NULL;
	}
	list_for_each_entry(buf, &cam->buf_queue, list)
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_QUEUED);
	INIT_LIST_HEAD(&cam->buf_queue);
	spin_unlock_irqrestore(&cam->buf_lock, flags);
	return ret;
}

static void xcam_stop_streaming(struct vb2_queue *q)
{
	struct xcam_dev *cam = vb2_get_drv_priv(q);
	struct xcam_port *port = xcam_pick_port(cam);
	struct xcam_buffer *buf, *tmp;
	unsigned long flags;

	if (port && port->streaming) {
		xcam_hw_camsv_stop(cam);
		v4l2_subdev_call(port->sensor, video, s_stream, 0);
		xcam_hw_port_disable(cam, port);
		port->streaming = false;
	}
	xcam_dump_regs(cam, "after stream");
	xcam_hw_power_off(cam);

	spin_lock_irqsave(&cam->buf_lock, flags);
	list_for_each_entry_safe(buf, tmp, &cam->buf_queue, list) {
		list_del_init(&buf->list);
		if (buf->vb.vb2_buf.state == VB2_BUF_STATE_ACTIVE)
			vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	}
	if (cam->cur_buf && cam->cur_buf->vb2_buf.state == VB2_BUF_STATE_ACTIVE)
		vb2_buffer_done(&cam->cur_buf->vb2_buf, VB2_BUF_STATE_ERROR);
	cam->cur_buf = NULL;
	INIT_LIST_HEAD(&cam->buf_queue);
	spin_unlock_irqrestore(&cam->buf_lock, flags);
}

static unsigned int err_deliver;
module_param(err_deliver, uint, 0644);
MODULE_PARM_DESC(err_deliver,
		 "diagnostic: deliver the buffer on the first IMGO_ERR (copies the test buffer if one is used)");

static const struct vb2_ops xcam_vb2_ops = {
	.queue_setup = xcam_queue_setup,
	.buf_prepare = xcam_buf_prepare,
	.buf_queue = xcam_buf_queue,
	.start_streaming = xcam_start_streaming,
	.stop_streaming = xcam_stop_streaming,
};

/* ------------------------------------------------------------------------- */
/* IRQ                                                                       */
/* ------------------------------------------------------------------------- */

static void xcam_next_buffer(struct xcam_dev *cam)
{
	struct xcam_buffer *buf;
	unsigned long flags;

	spin_lock_irqsave(&cam->buf_lock, flags);
	buf = list_first_entry_or_null(&cam->buf_queue, struct xcam_buffer,
				       list);
	if (buf)
		list_del(&buf->list);
	spin_unlock_irqrestore(&cam->buf_lock, flags);

	/*
	 * The vendor HAL increments the FBC read counter for every buffer it
	 * enqueues.  Without it only the first frame has a buffer credit.
	 */
	if (buf)
		writel(1, cam->camsv + 0x002c);

	cam->cur_buf = buf ? &buf->vb : NULL;
	if (!buf) {
		dev_dbg(cam->dev, "no more buffers queued\n");
		return;
	}
	{
		dma_addr_t *cookie = vb2_plane_cookie(&buf->vb.vb2_buf, 0);

		if (cookie && *cookie)
			xcam_hw_camsv_set_addr(cam, *cookie);
	}
	/* restart the frame buffer counter for the new buffer */
	xcam_hw_camsv_fbc_reset(cam);
}

irqreturn_t xcam_irq(int irq, void *data)
{
	struct xcam_dev *cam = data;
	u32 st;
	unsigned int i;
	bool first;
	bool first_err = false;

	st = readl(cam->camsv + CAMSV_INT_STATUS);
	if (!st)
		return IRQ_NONE;

	/* Acknowledge immediately: these are write-1-to-clear. */
	writel(st, cam->camsv + CAMSV_INT_STATUS);

	spin_lock(&cam->buf_lock);
	cam->stats.last_irq = st;
	cam->stats.irq_count++;
	first = cam->stats.irq_count <= 4;
	if (st & CAMSV_IRQ_SOF)
		cam->stats.sof++;
	if (st & CAMSV_IRQ_PASS1_DON)
		cam->stats.pass1_done++;
	if (st & CAMSV_IRQ_ERR) {
		cam->stats.errors++;
		if (st & CAMSV_IRQ_IMGO_OVERRUN)
			cam->stats.overrun++;
		if (cam->stats.errors == 1)
			first_err = true;
	}
	/*
	 * Storm guard: if the block keeps raising interrupts without a single
	 * completed frame, mute it instead of locking the whole SoC up.
	 */
	if (!cam->irq_muted && cam->stats.irq_count > 2000 &&
	    !cam->stats.pass1_done) {
		cam->irq_muted = true;
		cam->stats.storm = 1;
	}
	spin_unlock(&cam->buf_lock);

	if (first)
		dev_info(cam->dev, "camsv irq %u: int_st=%#x tg_st=%#x vf=%#x\n",
			 cam->stats.irq_count, st,
			 readl(cam->camsv + CAMSV_TG_INTER_ST),
			 readl(cam->camsv + CAMSV_TG_VF_CON));

	if (cam->irq_muted) {
		writel(0, cam->camsv + CAMSV_INT_EN);
		return IRQ_HANDLED;
	}

	if (st & CAMSV_IRQ_ERR)
		dev_err_ratelimited(cam->dev, "camsv error %#x\n", st);

	/*
	 * First error after a stream start: dump the whole context once.  The
	 * registers live in the CAM domain and are safe to read here; the
	 * disp_iommu block is only touched when use_iommu keeps it clocked.
	 */
	if (first_err) {
		struct vb2_v4l2_buffer *done = cam->cur_buf;
		void *v = NULL;

		if (done)
			v = vb2_plane_vaddr(&done->vb2_buf, 0);
		if (v)
			dev_info(cam->dev,
				 "buf after err: %08x %08x %08x %08x %08x %08x %08x %08x\n",
				 ((u32 *)v)[0], ((u32 *)v)[1], ((u32 *)v)[2],
				 ((u32 *)v)[3], ((u32 *)v)[4], ((u32 *)v)[5],
				 ((u32 *)v)[6], ((u32 *)v)[7]);
		xcam_hw_dump_error(cam);

		if (err_deliver && done) {
			/*
			 * Diagnostic path: the DMA has written the frame (the
			 * last lines are still in its pipeline), but the
			 * hardware raises IMGO_ERR at the frame end instead of
			 * PASS1_DONE.  Copy the test buffer (if any) into the
			 * vb2 buffer and hand it to user space so the frame can
			 * be inspected.
			 */
			if (v && cam->test_cpu) {
				size_t n = vb2_plane_size(&done->vb2_buf, 0);

				if (n > cam->test_size)
					n = cam->test_size;
				memcpy(v, cam->test_cpu, n);
			}
			done->vb2_buf.timestamp = ktime_get_ns();
			done->sequence = cam->sequence++;
			done->field = V4L2_FIELD_NONE;
			cam->stats.frames++;
			vb2_buffer_done(&done->vb2_buf, VB2_BUF_STATE_DONE);
			cam->cur_buf = NULL;
			/* Stop the error storm; the DMA is stalled anyway. */
			writel(0, cam->camsv + CAMSV_INT_EN);
		}
	}

	if (st & CAMSV_IRQ_SOF)
		xcam_hw_rcnt_sof(cam);

	if (st & CAMSV_IRQ_PASS1_DON) {
		struct vb2_v4l2_buffer *done = cam->cur_buf;

		if (done && cam->stats.frames < 4) {
			u32 *p = vb2_plane_vaddr(&done->vb2_buf, 0);
			dma_addr_t *cookie = vb2_plane_cookie(&done->vb2_buf, 0);

			dev_info(cam->dev,
				 "pass1: dma=%#x cookie=%#x data=%08x %08x %08x %08x\n",
				 readl(cam->camsv + CAMSV_IMGO_BASE_ADDR),
				 cookie ? (u32)*cookie : 0,
				 p ? p[0] : 0, p ? p[1] : 0,
				 p ? p[2] : 0, p ? p[3] : 0);
			dev_info(cam->dev,
				 "pass1 regs: 420=%#x 510=%#x 514=%#x 518=%#x 804=%#x 818=%#x a18=%#x b18=%#x\n",
				 readl(cam->camsv + 0x420),
				 readl(cam->camsv + 0x510), readl(cam->camsv + 0x514),
				 readl(cam->camsv + 0x518), readl(cam->camsv + 0x804),
				 readl(cam->camsv + 0x818), readl(cam->camsv + 0xa18),
				 readl(cam->camsv + 0xb18));
		}
		if (done && done->vb2_buf.state == VB2_BUF_STATE_ACTIVE) {
			done->vb2_buf.timestamp = ktime_get_ns();
			done->sequence = cam->sequence++;
			done->field = V4L2_FIELD_NONE;
			cam->stats.frames++;
			vb2_buffer_done(&done->vb2_buf, VB2_BUF_STATE_DONE);
		}
		cam->cur_buf = NULL;
		xcam_next_buffer(cam);
	}

	/* drain any pending CAM_MUX / SENINF mux check interrupts */
	{
		u32 muxst = readl(cam->seninf_top + SENINF_CAM_MUX_IRQ_STATUS);

		if (muxst)
			writel(muxst,
			       cam->seninf_top + SENINF_CAM_MUX_IRQ_STATUS);
	}
	for (i = 0; i < XCAM_MAX_SENINF; i++) {
		u32 mst = readl(cam->seninf[i] + SENINF_MUX_IRQ_STATUS);

		if (mst)
			writel(mst, cam->seninf[i] + SENINF_MUX_IRQ_STATUS);
	}

	return IRQ_HANDLED;
}

/* ------------------------------------------------------------------------- */
/* V4L2 ioctls                                                               */
/* ------------------------------------------------------------------------- */

static int xcam_querycap(struct file *file, void *priv,
			 struct v4l2_capability *cap)
{
	strscpy(cap->driver, XCAM_DRIVER_NAME, sizeof(cap->driver));
	strscpy(cap->card, "MT6789 CAMSV", sizeof(cap->card));
	return 0;
}

static int xcam_enum_fmt(struct file *file, void *priv,
			 struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_SBGGR10P;
	strscpy(f->description, "Bayer RAW10 packed", sizeof(f->description));
	return 0;
}

static int xcam_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct xcam_dev *cam = video_drvdata(file);
	struct xcam_port *port = xcam_pick_port(cam) ?: &cam->ports[0];

	memset(&f->fmt.pix, 0, sizeof(f->fmt.pix));
	f->fmt.pix.width = port->width ?: 1600;
	f->fmt.pix.height = port->height ?: 1200;
	f->fmt.pix.pixelformat = V4L2_PIX_FMT_SBGGR10P;
	f->fmt.pix.field = V4L2_FIELD_NONE;
	f->fmt.pix.bytesperline = xcam_raw10_stride(f->fmt.pix.width);
	f->fmt.pix.sizeimage = f->fmt.pix.bytesperline * f->fmt.pix.height;
	f->fmt.pix.colorspace = V4L2_COLORSPACE_RAW;
	return 0;
}

static int xcam_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	f->fmt.pix.field = V4L2_FIELD_NONE;
	f->fmt.pix.pixelformat = V4L2_PIX_FMT_SBGGR10P;
	f->fmt.pix.bytesperline = xcam_raw10_stride(f->fmt.pix.width);
	f->fmt.pix.sizeimage = f->fmt.pix.bytesperline * f->fmt.pix.height;
	f->fmt.pix.colorspace = V4L2_COLORSPACE_RAW;
	return 0;
}

static int xcam_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct xcam_dev *cam = video_drvdata(file);
	struct xcam_port *port = xcam_pick_port(cam) ?: &cam->ports[0];

	if (vb2_is_busy(&cam->queue))
		return -EBUSY;

	xcam_try_fmt(file, priv, f);
	cam->active = port;
	port->width = f->fmt.pix.width;
	port->height = f->fmt.pix.height;
	return 0;
}

static const struct v4l2_ioctl_ops xcam_ioctl_ops = {
	.vidioc_querycap = xcam_querycap,
	.vidioc_enum_fmt_vid_cap = xcam_enum_fmt,
	.vidioc_g_fmt_vid_cap = xcam_g_fmt,
	.vidioc_try_fmt_vid_cap = xcam_try_fmt,
	.vidioc_s_fmt_vid_cap = xcam_s_fmt,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static const struct v4l2_file_operations xcam_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
	.poll = vb2_fop_poll,
};

/* ------------------------------------------------------------------------- */
/* async binding                                                             */
/* ------------------------------------------------------------------------- */

static int xcam_notify_bound(struct v4l2_async_notifier *notifier,
			     struct v4l2_subdev *sd,
			     struct v4l2_async_connection *asc)
{
	struct xcam_dev *cam = container_of(notifier, struct xcam_dev, notifier);
	struct xcam_async *xasc = container_of(asc, struct xcam_async, asc);
	struct xcam_port *port = &cam->ports[xasc->port];

	port->sensor = sd;
	if (!cam->active)
		cam->active = port;
	dev_info(cam->dev, "bound %s to csi%u\n", sd->name, port->csi_port);
	return 0;
}

static void xcam_notify_unbind(struct v4l2_async_notifier *notifier,
			       struct v4l2_subdev *sd,
			       struct v4l2_async_connection *asc)
{
	struct xcam_dev *cam = container_of(notifier, struct xcam_dev, notifier);
	struct xcam_async *xasc = container_of(asc, struct xcam_async, asc);

	cam->ports[xasc->port].sensor = NULL;
}

static int xcam_notify_complete(struct v4l2_async_notifier *notifier)
{
	struct xcam_dev *cam = container_of(notifier, struct xcam_dev, notifier);
	unsigned int i;
	int ret;

	for (i = 0; i < XCAM_MAX_CSI_PORTS; i++) {
		struct xcam_port *port = &cam->ports[i];

		if (!port->sensor)
			continue;
		ret = media_create_pad_link(&port->sensor->entity, 0,
					    &cam->sd.entity, i,
					    MEDIA_LNK_FL_ENABLED);
		if (ret) {
			dev_err(cam->dev, "failed to link %s: %d\n",
				port->sensor->name, ret);
			return ret;
		}
	}

	ret = media_create_pad_link(&cam->sd.entity, XCAM_MAX_CSI_PORTS,
				    &cam->vdev.entity, 0,
				    MEDIA_LNK_FL_ENABLED |
				    MEDIA_LNK_FL_IMMUTABLE);
	if (ret)
		return ret;

	ret = v4l2_device_register_subdev_nodes(&cam->v4l2_dev);
	if (ret)
		return ret;

	return 0;
}

static const struct v4l2_async_notifier_operations xcam_notify_ops = {
	.bound = xcam_notify_bound,
	.unbind = xcam_notify_unbind,
	.complete = xcam_notify_complete,
};

static int xcam_parse_ports(struct xcam_dev *cam)
{
	struct device_node *np = cam->dev->of_node;
	struct device_node *ep, *port_np;
	unsigned int idx;
	u32 v;

	for (idx = 0; idx < XCAM_MAX_CSI_PORTS; idx++) {
		struct xcam_port *port = &cam->ports[idx];

		port->csi_port = force_csi_port >= 0 ? force_csi_port :
						       xcam_pad_to_csi[idx];
		port->seninf_id = 2 * port->csi_port;	/* getCSIInfo: 2*port */
		port->mux = 2 * port->csi_port;
		port->cam_mux = 5;	/* CAMSV2 (LARB13 port 6, 14016000.iommu) */
		port->camsv_id = 2;
		port->lanes = 1;
		port->code = MEDIA_BUS_FMT_SBGGR10_1X10;
		port->width = 1600;
		port->height = 1200;
	}

	for (idx = 0; idx < XCAM_MAX_CSI_PORTS; idx++) {
		struct xcam_port *port = &cam->ports[idx];
		struct xcam_async *xasc;
		struct fwnode_handle *fwnode;

		port_np = of_graph_get_port_by_id(np, idx);
		if (!port_np)
			continue;

		of_property_read_u32(port_np, "infinix,seninf-id",
				     &port->seninf_id);
		of_property_read_u32(port_np, "infinix,mux", &port->mux);
		of_property_read_u32(port_np, "infinix,cam-mux",
				     &port->cam_mux);
		of_property_read_u32(port_np, "infinix,camsv-id",
				     &port->camsv_id);

		ep = of_graph_get_endpoint_by_regs(np, idx, 0);
		if (!ep) {
			of_node_put(port_np);
			continue;
		}

		if (of_property_read_u32(ep, "infinix,lanes", &v) == 0)
			port->lanes = v;
		if (of_property_read_u32(ep, "infinix,width", &v) == 0)
			port->width = v;
		if (of_property_read_u32(ep, "infinix,height", &v) == 0)
			port->height = v;

		fwnode = of_fwnode_handle(ep);
		{
			xasc = v4l2_async_nf_add_fwnode_remote(&cam->notifier,
							       fwnode,
							       struct xcam_async);
			if (IS_ERR(xasc)) {
				dev_err(cam->dev, "failed to add %pOF: %ld\n",
					ep, PTR_ERR(xasc));
				of_node_put(ep);
				of_node_put(port_np);
				return PTR_ERR(xasc);
			}
			xasc->port = idx;
		}

		dev_info(cam->dev,
			 "csi%u: lanes=%u seninf=%u mux=%u cam_mux=%u camsv=%u\n",
			 idx, port->lanes, port->seninf_id, port->mux,
			 port->cam_mux, port->camsv_id);

		of_node_put(ep);
		of_node_put(port_np);
	}

	return 0;
}

/* ------------------------------------------------------------------------- */
/* debugfs                                                                   */
/* ------------------------------------------------------------------------- */

static int xcam_status_show(struct seq_file *s, void *unused)
{
	struct xcam_dev *cam = s->private;
	struct xcam_port *port = cam->active;
	unsigned int i;

	seq_printf(s, "active port: %u (csi%u) streaming=%u\n",
		   port ? port->csi_port : 0, port ? port->csi_port : 0,
		   port ? port->streaming : 0);
	if (port)
		seq_printf(s, "  fmt %ux%u lanes=%u seninf=%u mux=%u cam_mux=%u camsv=%u\n",
			   port->width, port->height, port->lanes,
			   port->seninf_id, port->mux, port->cam_mux,
			   port->camsv_id);

	seq_printf(s, "frames=%u pass1_done=%u sof=%u errors=%u overrun=%u last_irq=%#x\n",
		   cam->stats.frames, cam->stats.pass1_done, cam->stats.sof,
		   cam->stats.errors, cam->stats.overrun, cam->stats.last_irq);

	if (!cam->powered) {
		seq_puts(s, "hardware powered off\n");
		return 0;
	}

	seq_printf(s, "seninf_top ctrl=%#x mux0=%#x mux1=%#x\n",
		   readl(cam->seninf_top + SENINF_TOP_CTRL),
		   readl(cam->seninf_top + SENINF_TOP_MUX_CTRL0),
		   readl(cam->seninf_top + SENINF_TOP_MUX_CTRL1));
	for (i = 0; i < XCAM_MAX_SENINF; i++) {
		void __iomem *si = cam->seninf[i];

		seq_printf(s, "seninf%u: csi2_ctl=%#x pkt_cnt=%#x csi2_irq=%#x mux_ctrl=%#x mux_irq=%#x\n",
			   i, readl(si + SENINF_CSI2_CTL),
			   readl(si + SENINF_CSI2_PACKET_CNT),
			   readl(si + SENINF_CSI2_IRQ_STATUS),
			   readl(si + SENINF_MUX_CTRL),
			   readl(si + SENINF_MUX_IRQ_STATUS));
	}
	for (i = 0; i < 3; i++) {
		void __iomem *phy = cam->mipi_rx + 0x100 * i;

		seq_printf(s, "csi%u phy: con0=%#x con1=%#x\n", i,
			   readl(phy + MIPI_RX_PHY_CON0),
			   readl(phy + MIPI_RX_PHY_CON1));
	}
	seq_printf(s, "camsv: module_en=%#x int_en=%#x int_st=%#x vf_con=%#x tg_mode=%#x inter_st=%#x\n",
		   readl(cam->camsv + CAMSV_MODULE_EN),
		   readl(cam->camsv + CAMSV_INT_EN),
		   readl(cam->camsv + CAMSV_INT_STATUS),
		   readl(cam->camsv + CAMSV_TG_VF_CON),
		   readl(cam->camsv + CAMSV_TG_SEN_MODE),
		   readl(cam->camsv + CAMSV_TG_INTER_ST));
	seq_printf(s, "camsv imgo: base=%#x size=%#x dim=%#x fbc1=%#x fbc2=%#x\n",
		   readl(cam->camsv + CAMSV_IMGO_BASE_ADDR),
		   readl(cam->camsv + 0x1a8), readl(cam->camsv + 0x1ac),
		   readl(cam->camsv + CAMSV_FBC_IMGO_CTL1),
		   readl(cam->camsv + CAMSV_FBC_IMGO_CTL2));
	seq_printf(s, "camsv frame_cnt=%#x tg_inter_st=%#x\n",
		   readl(cam->camsv + 0x000), readl(cam->camsv + 0x16c));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(xcam_status);

/*
 * Register dump helper for bring-up: prints a hex dump of the MIPI RX ANA
 * block (0x11c80000..0x11c87fff) so the per-port layout can be identified
 * on real silicon.
 */
static int xcam_ana_show(struct seq_file *s, void *unused)
{
	struct xcam_dev *cam = s->private;
	unsigned int base;

	xcam_hw_power_on(cam);
	for (base = 0; base < 0x10000; base += 0x10) {
		u32 v0 = readl(cam->mipi_rx + base);
		u32 v1 = readl(cam->mipi_rx + base + 4);
		u32 v2 = readl(cam->mipi_rx + base + 8);
		u32 v3 = readl(cam->mipi_rx + base + 12);

		if (!v0 && !v1 && !v2 && !v3)
			continue;
		seq_printf(s, "%04x: %08x %08x %08x %08x\n", base, v0, v1, v2,
			   v3);
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(xcam_ana);

/* Full unconditional dump of one port's MIPI RX sub-blocks. */
static int xcam_dphy_show(struct seq_file *s, void *unused)
{
	struct xcam_dev *cam = s->private;
	unsigned int sub, ofs;
	unsigned int port = cam->active ? cam->active->csi_port : 2;

	xcam_hw_power_on(cam);
	for (sub = 0; sub < 0x4000; sub += 0x1000) {
		for (ofs = 0; ofs < 0x300; ofs += 4)
			seq_printf(s, "%04x=%08x\n", sub + ofs,
				   readl(cam->mipi_rx + 0x4000 * port + sub +
					 ofs));
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(xcam_dphy);

/* Full SENINF dump (top page + 5 instances), non-zero registers only. */
static int xcam_seninf_show(struct seq_file *s, void *unused)
{
	struct xcam_dev *cam = s->private;
	unsigned int inst, ofs;

	xcam_hw_power_on(cam);
	for (inst = 0; inst < XCAM_MAX_SENINF; inst++) {
		void __iomem *si = cam->seninf[inst];

		for (ofs = 0; ofs < 0x2f0; ofs += 4) {
			u32 v = readl(si + ofs);

			if (v)
				seq_printf(s, "seninf%u+%03x=%08x\n", inst,
					   ofs, v);
		}
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(xcam_seninf);

/* Full CAMSV page dump, used to compare against the vendor streams. */
static int xcam_camsvregs_show(struct seq_file *s, void *unused)
{
	struct xcam_dev *cam = s->private;
	unsigned int ofs;

	xcam_hw_power_on(cam);
	for (ofs = 0; ofs < 0x1000; ofs += 4)
		seq_printf(s, "%03x=%08x\n", ofs, readl(cam->camsv + ofs));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(xcam_camsvregs);

/* SENINF TOP page dump (0x000..0x5ff): mux selects and CAM_MUX state. */
static int xcam_topregs_show(struct seq_file *s, void *unused)
{
	struct xcam_dev *cam = s->private;
	unsigned int ofs;

	xcam_hw_power_on(cam);
	for (ofs = 0; ofs < 0x600; ofs += 4)
		seq_printf(s, "%03x=%08x\n", ofs, readl(cam->seninf_top + ofs));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(xcam_topregs);

/*
 * Write-only poke helper:  echo "ana 0x8000 0xdeadbeef" > poke
 * Regions: ana, seninf (seninf<N>), camsv.
 */
static ssize_t xcam_testdump_read(struct file *f, char __user *ubuf,
				   size_t len, loff_t *ppos)
{
	struct xcam_dev *cam = f->private_data;	/* simple_open */

	if (!cam->test_cpu)
		return -ENODEV;
	return simple_read_from_buffer(ubuf, len, ppos, cam->test_cpu,
				       cam->test_size);
}

static const struct file_operations xcam_testdump_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = xcam_testdump_read,
	.llseek = default_llseek,
};

static ssize_t xcam_kick_write(struct file *f, const char __user *ubuf,
				size_t len, loff_t *ppos)
{
	struct xcam_dev *cam = f->private_data;	/* simple_open */
	char buf[16];
	unsigned int val;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = 0;
	if (sscanf(buf, "%x", &val) != 1)
		return -EINVAL;
	if (val & 1)
		xcam_hw_kick(cam);
	if (val & 2)
		xcam_hw_testbuf_stats(cam);
	return len;
}

static const struct file_operations xcam_kick_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = xcam_kick_write,
	.llseek = noop_llseek,
};

static ssize_t xcam_poke_write(struct file *f, const char __user *ubuf,
			       size_t len, loff_t *ppos)
{
	struct seq_file *sf = f->private_data;
	struct xcam_dev *cam = sf->private;
	char buf[64], region[16];
	unsigned int off, val;
	void __iomem *base = NULL;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = 0;
	if (sscanf(buf, "%15s %x %x", region, &off, &val) != 3)
		return -EINVAL;
	/* The registers are 32-bit; an unaligned access faults the CPU. */
	if (off & 3)
		return -EINVAL;

	if (!strcmp(region, "ana"))
		base = cam->mipi_rx;
	else if (!strcmp(region, "camsv"))
		base = cam->camsv;
	else if (!strcmp(region, "larb0"))
		base = cam->larb0;
	else if (!strcmp(region, "larb13"))
		base = cam->larb13;
	else if (!strcmp(region, "larb14"))
		base = cam->larb14;
	else if (!strcmp(region, "camsys"))
		base = cam->camsys;
	else if (!strcmp(region, "smicam0"))
		base = cam->smicam0;
	else if (!strcmp(region, "smicam1"))
		base = cam->smicam1;
	else if (!strcmp(region, "smidisp"))
		base = cam->smidisp;
	else if (!strcmp(region, "iommu"))
		base = cam->iommu;
	else if (!strcmp(region, "mmsys"))
		base = cam->mmsys;
	else if (!strncmp(region, "seninf", 6))
		base = cam->seninf[region[6] ? region[6] - '0' : 0];
	if (!base)
		return -EINVAL;

	xcam_hw_power_on(cam);
	if (val == 0xffffffff) {
		dev_info(cam->dev, "poke %s+%03x = %#x\n",
			 region, off, readl(base + off));
		return len;
	}
	writel(val, base + off);
	dev_info(cam->dev, "poke %s+%03x <= %#x (read back %#x)\n",
		 region, off, val, readl(base + off));
	return len;
}

static int xcam_poke_open(struct inode *inode, struct file *file)
{
	return single_open(file, NULL, inode->i_private);
}

static const struct file_operations xcam_poke_fops = {
	.owner = THIS_MODULE,
	.open = xcam_poke_open,
	.write = xcam_poke_write,
	.llseek = noop_llseek,
};

/* ------------------------------------------------------------------------- */
/* probe / remove                                                            */
/* ------------------------------------------------------------------------- */

static int xcam_clk_init(struct xcam_dev *cam)
{
	static const char * const names[] = {
		"seninf", "cam", "camsv1", "camsv2", "camsv3", "cam2mm",
		"larb13", "larb14",
	};
	struct clk_bulk_data *clks;
	unsigned int i;
	int n = ARRAY_SIZE(names);

	clks = devm_kcalloc(cam->dev, n, sizeof(*clks), GFP_KERNEL);
	if (!clks)
		return -ENOMEM;
	for (i = 0; i < n; i++)
		clks[i].id = names[i];

	/* Optional clocks are tolerated. */
	for (i = 0; i < n; i++) {
		struct clk *c = devm_clk_get_optional(cam->dev, names[i]);

		if (IS_ERR(c))
			return dev_err_probe(cam->dev, PTR_ERR(c),
					     "failed to get clock %s\n",
					     names[i]);
		if (!c)
			continue;
		clks[i].clk = c;
	}

	cam->clks = clks;
	cam->num_clks = n;
	return 0;
}

static unsigned int camsv_index = 0xffffffff;
module_param(camsv_index, uint, 0644);
MODULE_PARM_DESC(camsv_index, "override CAMSV instance 0..3 (default: from DT)");

static int xcam_hw_map(struct xcam_dev *cam)
{
	struct platform_device *pdev = to_platform_device(cam->dev);
	unsigned int i;
	int n;

	cam->seninf_top = devm_platform_ioremap_resource_byname(pdev,
							       "seninf-top");
	if (IS_ERR(cam->seninf_top))
		return PTR_ERR(cam->seninf_top);

	n = platform_irq_count(pdev);
	if (n <= 0)
		return dev_err_probe(cam->dev, -ENODEV, "no irq\n");
	cam->irq = platform_get_irq(pdev, 0);
	if (cam->irq < 0)
		return cam->irq;

	cam->mipi_rx = devm_platform_ioremap_resource_byname(pdev, "mipi-rx");
	if (IS_ERR(cam->mipi_rx))
		return PTR_ERR(cam->mipi_rx);

	if (camsv_index <= 7)
		cam->camsv = devm_ioremap(&pdev->dev,
					  0x1a090000 + camsv_index * 0x1000,
					  0x1000);
	else
		cam->camsv = devm_platform_ioremap_resource_byname(pdev,
								    "camsv");
	if (IS_ERR(cam->camsv))
		return PTR_ERR(cam->camsv);

	cam->larb0 = devm_ioremap(cam->dev, 0x14003000, 0x1000);
	cam->larb13 = devm_ioremap(cam->dev, 0x1a001000, 0x1000);
	cam->larb14 = devm_ioremap(cam->dev, 0x1a002000, 0x1000);
	cam->camsys = devm_ioremap(cam->dev, 0x1a000000, 0x1000);
	cam->smicam0 = devm_ioremap(cam->dev, 0x1a00d000, 0x1000);
	cam->smicam1 = devm_ioremap(cam->dev, 0x1a00c000, 0x1000);
	cam->smidisp = devm_ioremap(cam->dev, 0x14002000, 0x1000);
	cam->iommu = devm_ioremap(cam->dev, 0x14016000, 0x3000);
	cam->iommu2 = devm_ioremap(cam->dev, 0x14018000, 0x1000);
	cam->mmsys = devm_ioremap(cam->dev, 0x14000000, 0x1000);
	if (!cam->larb0 || !cam->larb13 || !cam->larb14 || !cam->camsys ||
	    !cam->smicam0 || !cam->smicam1 || !cam->smidisp || !cam->iommu ||
	    !cam->iommu2 || !cam->mmsys)
		return -ENOMEM;

	cam->has_dt_iommu = of_property_present(cam->dev->of_node, "iommus");
	if (cam->has_dt_iommu) {
		/*
		 * Proper mtk_iommu/IOMMU path: the device is attached to
		 * 14016000.iommu through the "iommus" property and VB2
		 * buffers are mapped by the IOMMU DMA API.  Do not allocate
		 * a private ARM v7s page table (it also clashes with the
		 * mtk_iommu io-pgtable_armv7s_l2 slab cache).
		 */
		dev_info(cam->dev, "using DT IOMMU (iommus property)\n");
	} else {
		/*
		 * Legacy fallback without DT IOMMU: minimal ARM v7s page table
		 * for the manual identity mapping (use_iommu=1).
		 */
		cam->iop_cfg = (struct io_pgtable_cfg) {
			.quirks = IO_PGTABLE_QUIRK_ARM_NS |
				  IO_PGTABLE_QUIRK_NO_PERMS |
				  IO_PGTABLE_QUIRK_ARM_MTK_EXT,
			.pgsize_bitmap = SZ_4K | SZ_64K | SZ_1M | SZ_16M,
			.ias = 34,
			.oas = 32,
			.iommu_dev = cam->dev,
		};
		cam->iop = alloc_io_pgtable_ops(ARM_V7S, &cam->iop_cfg, NULL);
		if (!cam->iop)
			dev_warn(cam->dev, "io-pgtable allocation failed\n");
	}

	/*
	 * SENINF instances live one 4 KiB page apart, starting at seninf_top.
	 * Instance 0 shares its page with the top-level registers.
	 */
	for (i = 0; i < XCAM_MAX_SENINF; i++)
		cam->seninf[i] = cam->seninf_top + 0x1000 * i;

	return 0;
}

static int xcam_probe(struct platform_device *pdev)
{
	struct xcam_dev *cam;
	struct video_device *vdev;
	int ret;
	unsigned int i;

	cam = devm_kzalloc(&pdev->dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;
	cam->dev = &pdev->dev;
	mutex_init(&cam->lock);
	spin_lock_init(&cam->buf_lock);
	INIT_LIST_HEAD(&cam->buf_queue);

	ret = xcam_hw_map(cam);
	if (ret)
		return ret;

	ret = xcam_clk_init(cam);
	if (ret)
		return ret;

	pm_runtime_enable(cam->dev);
	ret = pm_runtime_resume_and_get(cam->dev);
	if (ret) {
		pm_runtime_disable(cam->dev);
		return dev_err_probe(cam->dev, ret, "power domain\n");
	}

	/* media device */
	cam->mdev.dev = cam->dev;
	strscpy(cam->mdev.model, "mt6789-cam", sizeof(cam->mdev.model));
	media_device_init(&cam->mdev);

	/* v4l2 device */
	ret = v4l2_device_register(cam->dev, &cam->v4l2_dev);
	if (ret)
		goto err_media;
	cam->v4l2_dev.mdev = &cam->mdev;

	/* subdev */
	v4l2_subdev_init(&cam->sd, &xcam_sd_ops);
	cam->sd.dev = cam->dev;
	strscpy(cam->sd.name, XCAM_DRIVER_NAME, sizeof(cam->sd.name));
	cam->sd.entity.function = MEDIA_ENT_F_VID_IF_BRIDGE;
	cam->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	for (i = 0; i < XCAM_MAX_CSI_PORTS; i++)
		cam->pads[i].flags = MEDIA_PAD_FL_SINK;
	cam->pads[XCAM_MAX_CSI_PORTS].flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&cam->sd.entity,
				     XCAM_MAX_CSI_PORTS + 1, cam->pads);
	if (ret)
		goto err_v4l2;
	ret = v4l2_device_register_subdev(&cam->v4l2_dev, &cam->sd);
	if (ret)
		goto err_entity;

	/* vb2 queue + video node */
	cam->queue.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	cam->queue.drv_priv = cam;
	cam->queue.io_modes = VB2_MMAP | VB2_DMABUF;
	cam->queue.dev = cam->dev;
	cam->queue.ops = &xcam_vb2_ops;
	cam->queue.mem_ops = &vb2_dma_contig_memops;
	cam->queue.buf_struct_size = sizeof(struct xcam_buffer);
	cam->queue.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	cam->queue.lock = &cam->lock;
	cam->queue.min_queued_buffers = 1;
	ret = vb2_queue_init(&cam->queue);
	if (ret)
		goto err_sd;

	vdev = &cam->vdev;
	strscpy(vdev->name, "x676b-cam", sizeof(vdev->name));
	vdev->release = video_device_release_empty;
	vdev->fops = &xcam_fops;
	vdev->ioctl_ops = &xcam_ioctl_ops;
	vdev->v4l2_dev = &cam->v4l2_dev;
	vdev->lock = &cam->lock;
	vdev->queue = &cam->queue;
	vdev->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
	vdev->vfl_dir = VFL_DIR_RX;
	video_set_drvdata(vdev, cam);

	vdev->entity.function = MEDIA_ENT_F_IO_V4L;
	cam->vdev_pad.flags = MEDIA_PAD_FL_SINK;
	ret = media_entity_pads_init(&vdev->entity, 1, &cam->vdev_pad);
	if (ret)
		goto err_queue;

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_queue;

	/* irq */
	ret = devm_request_irq(cam->dev, cam->irq, xcam_irq, 0,
			       XCAM_DRIVER_NAME, cam);
	if (ret)
		goto err_vdev;

	/* async graph */
	v4l2_async_nf_init(&cam->notifier, &cam->v4l2_dev);
	cam->notifier.ops = &xcam_notify_ops;
	ret = xcam_parse_ports(cam);
	if (ret)
		goto err_nf;
	ret = v4l2_async_nf_register(&cam->notifier);
	if (ret)
		goto err_nf;

	ret = media_device_register(&cam->mdev);
	if (ret)
		goto err_nf_reg;

	debugfs_create_file("status", 0444, NULL, cam, &xcam_status_fops);
	debugfs_create_file("ana", 0444, NULL, cam, &xcam_ana_fops);
	debugfs_create_file("seninf", 0444, NULL, cam, &xcam_seninf_fops);
	debugfs_create_file("dphy", 0444, NULL, cam, &xcam_dphy_fops);
	debugfs_create_file("camsvregs", 0444, NULL, cam, &xcam_camsvregs_fops);
	debugfs_create_file("topregs", 0444, NULL, cam, &xcam_topregs_fops);
	debugfs_create_file("poke", 0200, NULL, cam, &xcam_poke_fops);
	debugfs_create_file("kick", 0200, NULL, cam, &xcam_kick_fops);
	debugfs_create_file("testdump", 0400, NULL, cam, &xcam_testdump_fops);

	platform_set_drvdata(pdev, cam);
	g_cam = cam;
	dev_info(cam->dev, "MT6789 camera receiver registered as %s\n",
		 video_device_node_name(vdev));
	return 0;

err_nf_reg:
	v4l2_async_nf_unregister(&cam->notifier);
err_nf:
err_vdev:
	video_unregister_device(vdev);
err_queue:
	vb2_queue_release(&cam->queue);
err_sd:
	v4l2_device_unregister_subdev(&cam->sd);
err_entity:
	media_entity_cleanup(&cam->sd.entity);
err_v4l2:
	v4l2_device_unregister(&cam->v4l2_dev);
err_media:
	media_device_cleanup(&cam->mdev);
	return ret;
}

static void xcam_remove(struct platform_device *pdev)
{
	struct xcam_dev *cam = platform_get_drvdata(pdev);
	struct dentry *d;

	if (cam->iop)
		free_io_pgtable_ops(cam->iop);
	pm_runtime_put_sync(cam->dev);
	pm_runtime_disable(cam->dev);

	d = debugfs_lookup("status", NULL);
	if (d) {
		debugfs_remove(d);
		dput(d);
	}
	d = debugfs_lookup("ana", NULL);
	if (d) {
		debugfs_remove(d);
		dput(d);
	}
	d = debugfs_lookup("dphy", NULL);
	if (d) {
		debugfs_remove(d);
		dput(d);
	}
	d = debugfs_lookup("seninf", NULL);
	if (d) {
		debugfs_remove(d);
		dput(d);
	}
	d = debugfs_lookup("poke", NULL);
	if (d) {
		debugfs_remove(d);
		dput(d);
	}
	d = debugfs_lookup("kick", NULL);
	if (d) {
		debugfs_remove(d);
		dput(d);
	}
	d = debugfs_lookup("testdump", NULL);
	if (d) {
		debugfs_remove(d);
		dput(d);
	}
	d = debugfs_lookup("camsvregs", NULL);
	if (d) {
		debugfs_remove(d);
		dput(d);
	}
	d = debugfs_lookup("topregs", NULL);
	if (d) {
		debugfs_remove(d);
		dput(d);
	}

	v4l2_async_nf_unregister(&cam->notifier);
	v4l2_async_nf_cleanup(&cam->notifier);
	video_unregister_device(&cam->vdev);
	vb2_queue_release(&cam->queue);
	v4l2_device_unregister_subdev(&cam->sd);
	media_entity_cleanup(&cam->sd.entity);
	v4l2_device_unregister(&cam->v4l2_dev);
	media_device_unregister(&cam->mdev);
	media_device_cleanup(&cam->mdev);
	if (g_cam == cam)
		g_cam = NULL;
}

static const struct of_device_id xcam_of_match[] = {
	{ .compatible = "infinix,x676b-cam" },
	{ }
};
MODULE_DEVICE_TABLE(of, xcam_of_match);

static struct platform_driver xcam_driver = {
	.probe = xcam_probe,
	.remove = xcam_remove,
	.driver = {
		.name = XCAM_DRIVER_NAME,
		.of_match_table = xcam_of_match,
	},
};
module_platform_driver(xcam_driver);

MODULE_DESCRIPTION("X676B MT6789 camera capture (SENINF + CAMSV)");
MODULE_LICENSE("GPL");
