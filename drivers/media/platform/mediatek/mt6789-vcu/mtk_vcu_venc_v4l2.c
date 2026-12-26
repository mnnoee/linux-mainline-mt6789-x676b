// SPDX-License-Identifier: GPL-2.0-only
/*
 * mtk_vcu_venc_v4l2 - V4L2 M2M H.264/HEVC encoder frontend for MT6789 VENC.
 *
 * Single video node (V4L2_CAP_VIDEO_M2M):
 *   OUTPUT : NV12 frames (single plane, tightly packed)
 *   CAPTURE: H.264 or HEVC Annex-B bitstream
 *
 * All encoding is done by the direct in-kernel mtk_vcu_venc_h264 /
 * mtk_vcu_venc_hevc backends; v3avpud and /dev/vcu are not used.  Buffers
 * come from vb2_dma_sg on the vcu-dma IOMMU device, internal work buffers
 * use alloc_page(__GFP_DMA32) (no CMA usage).
 */
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/list.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/vmalloc.h>
#include <linux/wait.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-dev.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-sg.h>
#include <media/videobuf2-v4l2.h>

#include "mtk_vcu_venc_h264.h"
#include "mtk_vcu_venc_h264_rc.h"
#include "mtk_vcu_venc_hevc.h"
#include "mtk_vcu_venc_hevc_rc.h"

void __iomem *mtk_venc_get_base(void);
struct device *mtk_venc_get_dma_dev(void);
void mtk_venc_hw_lock(void);
void mtk_venc_hw_unlock(void);

#define VENC_DEF_W		1920
#define VENC_DEF_H		1080
#define VENC_CAP_BUF_SIZE	(2U * 1024 * 1024)
#define VENC_DST_OFF_BASE	(1UL << 30)
#define VENC_FILLER_MARKER	5
#define VENC_BS_ALIGN		128
#define VENC_WORK1_SIZE		32960
#define VENC_WORK2_SIZE		2176

struct venc_int_buf {
	void *va;
	dma_addr_t da;
	size_t size;
	struct page **pages;
	unsigned int npages;
	unsigned int map_nents;
	struct sg_table sgt;
};

struct venc_vb2_buf {
	struct vb2_v4l2_buffer vb;
	struct list_head node;
	u64 iova;
	u32 size;
};

struct venc_dev {
	struct platform_device *pdev;
	struct v4l2_device v4l2_dev;
	struct video_device *vdev;
	struct mutex lock;	/* ioctl serialization + vb2 queue lock */
	struct device *dma_dev;
	void __iomem *base;
};

struct venc_ctx {
	struct v4l2_fh fh;
	struct venc_dev *dev;
	struct v4l2_ctrl_handler ctrl_hdl;

	struct vb2_queue out_q;
	struct vb2_queue cap_q;
	struct mutex job_lock;
	struct list_head out_ready;
	struct list_head cap_ready;
	spinlock_t qlock;
	wait_queue_head_t wq;
	struct task_struct *worker;

	bool out_streaming;
	bool cap_streaming;
	bool halting;
	bool draining;
	bool eos_sent;
	bool header_sent;

	u32 width;
	u32 height;
	u32 out_sizeimage;
	u32 cap_sizeimage;
	u32 cap_pixfmt;
	u32 colorspace;
	u32 xfer_func;
	u32 ycbcr_enc;
	u32 quantization;

	/* controls */
	u32 bitrate;
	u32 gop_size;
	u32 tp_num;		/* timeperframe numerator (seconds) */
	u32 tp_den;		/* timeperframe denominator (fps) */
	u32 level_v4l2;
	u32 hevc_level_v4l2;
	bool ctrls_ready;
	bool hevc_level_auto;
	u32 header_mode;
	u32 qp_min;
	u32 qp_max;
	u32 hevc_qp_min;
	u32 hevc_qp_max;
	bool force_key;

	u32 frame_idx;
	u32 last_idr_idx;
	u32 seq_no;

	struct venc_int_buf rec_y[2];
	struct venc_int_buf rec_c[2];
	struct venc_int_buf mv[2];
	struct venc_int_buf work1;
	struct venc_int_buf work2;
	struct venc_int_buf work3;
	bool bufs_ready;
};

static inline struct venc_ctx *venc_ctx_from_file(struct file *file)
{
	struct v4l2_fh *fh = file->private_data;

	return container_of(fh, struct venc_ctx, fh);
}

static inline struct venc_vb2_buf *to_venc_buf(struct vb2_buffer *vb)
{
	return container_of(to_vb2_v4l2_buffer(vb), struct venc_vb2_buf, vb);
}

static struct vb2_queue *venc_queue_by_type(struct venc_ctx *ctx, u32 type)
{
	if (type == V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return &ctx->out_q;
	if (type == V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return &ctx->cap_q;
	return NULL;
}

/* ------------------------------------------------------------------ */
/* Internal DMA buffers (alloc_page + vcu-dma IOMMU, never CMA)       */
/* ------------------------------------------------------------------ */
static int venc_alloc_int_buf(struct device *dev, struct venc_int_buf *b,
			      size_t sz)
{
	unsigned int npages = PAGE_ALIGN(sz) >> PAGE_SHIFT;
	struct scatterlist *sg;
	unsigned int i;
	int ret;

	memset(b, 0, sizeof(*b));
	b->pages = kvmalloc_array(npages, sizeof(*b->pages), GFP_KERNEL);
	if (!b->pages)
		return -ENOMEM;
	for (i = 0; i < npages; i++) {
		b->pages[i] = alloc_page(GFP_KERNEL | __GFP_ZERO | __GFP_DMA32);
		if (!b->pages[i]) {
			while (i--)
				__free_page(b->pages[i]);
			kvfree(b->pages);
			b->pages = NULL;
			return -ENOMEM;
		}
	}
	ret = sg_alloc_table_from_pages(&b->sgt, b->pages, npages, 0,
					npages << PAGE_SHIFT, GFP_KERNEL);
	if (ret)
		goto err_pages;
	b->map_nents = dma_map_sg(dev, b->sgt.sgl, b->sgt.orig_nents,
				  DMA_BIDIRECTIONAL);
	if (!b->map_nents) {
		ret = -EIO;
		goto err_sgt;
	}
	b->da = sg_dma_address(b->sgt.sgl);
	{
		dma_addr_t exp = b->da;
		unsigned int total = 0;

		for_each_sg(b->sgt.sgl, sg, b->map_nents, i) {
			if (sg_dma_address(sg) != exp || !sg_dma_len(sg)) {
				dev_err(dev, "non-contiguous internal sg: exp=%pad got=%pad len=%u\n",
					&exp, &sg_dma_address(sg), sg_dma_len(sg));
				ret = -EINVAL;
				goto err_unmap;
			}
			exp += sg_dma_len(sg);
			total += sg_dma_len(sg);
		}
		if (total != (npages << PAGE_SHIFT)) {
			dev_err(dev, "internal sg total %u != %u\n", total,
				npages << PAGE_SHIFT);
			ret = -EIO;
			goto err_unmap;
		}
	}
	b->va = vmap(b->pages, npages, VM_MAP, PAGE_KERNEL);
	if (!b->va) {
		ret = -ENOMEM;
		goto err_unmap;
	}
	b->npages = npages;
	b->size = npages << PAGE_SHIFT;
	return 0;

err_unmap:
	/* dma_unmap_sg() takes the original nents, not the mapped count */
	dma_unmap_sg(dev, b->sgt.sgl, b->sgt.orig_nents, DMA_BIDIRECTIONAL);
err_sgt:
	sg_free_table(&b->sgt);
err_pages:
	for (i = 0; i < npages; i++)
		__free_page(b->pages[i]);
	kvfree(b->pages);
	b->pages = NULL;
	return ret;
}

static void venc_free_int_buf(struct device *dev, struct venc_int_buf *b)
{
	unsigned int i;

	if (!b->pages)
		return;
	if (b->va)
		vunmap(b->va);
	dma_unmap_sg(dev, b->sgt.sgl, b->sgt.orig_nents, DMA_BIDIRECTIONAL);
	sg_free_table(&b->sgt);
	for (i = 0; i < b->npages; i++)
		__free_page(b->pages[i]);
	kvfree(b->pages);
	memset(b, 0, sizeof(*b));
}

static void venc_int_sync(struct device *dev, struct venc_int_buf *b)
{
	dma_sync_sg_for_device(dev, b->sgt.sgl, b->sgt.orig_nents,
			       DMA_BIDIRECTIONAL);
}

static void venc_free_internal(struct venc_ctx *ctx)
{
	struct device *d = ctx->dev->dma_dev;
	int i;

	venc_free_int_buf(d, &ctx->work3);
	venc_free_int_buf(d, &ctx->work2);
	venc_free_int_buf(d, &ctx->work1);
	for (i = 0; i < 2; i++) {
		venc_free_int_buf(d, &ctx->mv[i]);
		venc_free_int_buf(d, &ctx->rec_c[i]);
		venc_free_int_buf(d, &ctx->rec_y[i]);
	}
	ctx->bufs_ready = false;
}

static int venc_alloc_internal(struct venc_ctx *ctx)
{
	struct device *d = ctx->dev->dma_dev;
	struct mtk_venc_h264_layout hl;
	struct mtk_venc_hevc_layout vl;
	u32 luma_size, chroma_size, mv_size;
	bool hevc = ctx->cap_pixfmt == V4L2_PIX_FMT_HEVC;
	int ret, i;

	if (ctx->bufs_ready)
		return 0;
	if (hevc) {
		ret = mtk_venc_hevc_get_layout(ctx->width, ctx->height, &vl);
		if (ret)
			return ret;
		luma_size = vl.luma_size;
		chroma_size = vl.chroma_size;
		mv_size = vl.mv_size;
	} else {
		ret = mtk_venc_h264_get_layout(ctx->width, ctx->height, &hl);
		if (ret)
			return ret;
		luma_size = hl.luma_size;
		chroma_size = hl.chroma_size;
		mv_size = hl.mv_size;
	}

	ret = venc_alloc_int_buf(d, &ctx->work1, VENC_WORK1_SIZE);
	if (ret)
		goto err;
	ret = venc_alloc_int_buf(d, &ctx->work2, VENC_WORK2_SIZE);
	if (ret)
		goto err;
	if (hevc) {
		ret = venc_alloc_int_buf(d, &ctx->work3, VENC_WORK2_SIZE);
		if (ret)
			goto err;
	}
	for (i = 0; i < 2; i++) {
		ret = venc_alloc_int_buf(d, &ctx->rec_y[i], luma_size);
		if (ret)
			goto err;
		ret = venc_alloc_int_buf(d, &ctx->rec_c[i], chroma_size);
		if (ret)
			goto err;
		ret = venc_alloc_int_buf(d, &ctx->mv[i], mv_size);
		if (ret)
			goto err;
	}

	if (hevc)
		memcpy(ctx->work1.va, venc_hevc_rc_code_fr_cbr,
		       sizeof(venc_hevc_rc_code_fr_cbr));
	else
		memcpy(ctx->work1.va, venc_h264_rc_code_aq,
		       sizeof(venc_h264_rc_code_aq));
	/* work2 (rRCInfo) / work3 (rFRRCInfo) and rec/ref/mv start zeroed. */
	venc_int_sync(d, &ctx->work1);
	venc_int_sync(d, &ctx->work2);
	if (hevc)
		venc_int_sync(d, &ctx->work3);
	for (i = 0; i < 2; i++) {
		venc_int_sync(d, &ctx->rec_y[i]);
		venc_int_sync(d, &ctx->rec_c[i]);
		venc_int_sync(d, &ctx->mv[i]);
	}
	ctx->bufs_ready = true;
	return 0;

err:
	venc_free_internal(ctx);
	return ret;
}

/* ------------------------------------------------------------------ */
/* Controls                                                           */
/* ------------------------------------------------------------------ */
static u32 venc_level_to_idc(u32 level)
{
	switch (level) {
	case V4L2_MPEG_VIDEO_H264_LEVEL_1_0:
		return 10;
	case V4L2_MPEG_VIDEO_H264_LEVEL_1_1:
		return 11;
	case V4L2_MPEG_VIDEO_H264_LEVEL_1_2:
		return 12;
	case V4L2_MPEG_VIDEO_H264_LEVEL_1_3:
		return 13;
	case V4L2_MPEG_VIDEO_H264_LEVEL_2_0:
		return 20;
	case V4L2_MPEG_VIDEO_H264_LEVEL_2_1:
		return 21;
	case V4L2_MPEG_VIDEO_H264_LEVEL_2_2:
		return 22;
	case V4L2_MPEG_VIDEO_H264_LEVEL_3_0:
		return 30;
	case V4L2_MPEG_VIDEO_H264_LEVEL_3_1:
		return 31;
	case V4L2_MPEG_VIDEO_H264_LEVEL_3_2:
		return 32;
	case V4L2_MPEG_VIDEO_H264_LEVEL_4_0:
		return 40;
	case V4L2_MPEG_VIDEO_H264_LEVEL_4_1:
		return 41;
	case V4L2_MPEG_VIDEO_H264_LEVEL_4_2:
		return 42;
	case V4L2_MPEG_VIDEO_H264_LEVEL_5_0:
		return 50;
	case V4L2_MPEG_VIDEO_H264_LEVEL_5_1:
		return 51;
	default:
		return 40;
	}
}

static u32 venc_hevc_level_to_idc(u32 level)
{
	static const u32 idc[] = {
		30, 60, 63, 90, 93, 120, 123,
		150, 153, 156, 180, 183, 186,
	};

	if (level >= ARRAY_SIZE(idc))
		level = V4L2_MPEG_VIDEO_HEVC_LEVEL_4;
	return idc[level];
}

static u32 venc_hevc_selected_level(struct venc_ctx *ctx)
{
	if (ctx->hevc_level_auto)
		return mtk_venc_hevc_auto_level_idc(ctx->width, ctx->height);
	return venc_hevc_level_to_idc(ctx->hevc_level_v4l2);
}

static int venc_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct venc_ctx *ctx = container_of(ctrl->handler, struct venc_ctx,
					    ctrl_hdl);

	switch (ctrl->id) {
	case V4L2_CID_MPEG_VIDEO_BITRATE:
		ctx->bitrate = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_BITRATE_MODE:
		if (ctrl->val != V4L2_MPEG_VIDEO_BITRATE_MODE_CBR)
			return -EINVAL;
		break;
	case V4L2_CID_MPEG_VIDEO_B_FRAMES:
		if (ctrl->val != 0)
			return -EINVAL;
		break;
	case V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE:
		/* hardware RCPU rate control is always active */
		break;
	case V4L2_CID_MPEG_VIDEO_H264_MIN_QP:
		ctx->qp_min = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_MAX_QP:
		ctx->qp_max = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_HEVC_MIN_QP:
		ctx->hevc_qp_min = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_HEVC_MAX_QP:
		ctx->hevc_qp_max = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_GOP_SIZE:
		ctx->gop_size = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_HEADER_MODE:
		ctx->header_mode = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_PROFILE:
		if (ctrl->val != V4L2_MPEG_VIDEO_H264_PROFILE_MAIN)
			return -EINVAL;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_LEVEL:
		ctx->level_v4l2 = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_HEVC_PROFILE:
		if (ctrl->val != V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN)
			return -EINVAL;
		break;
	case V4L2_CID_MPEG_VIDEO_HEVC_LEVEL:
		ctx->hevc_level_v4l2 = ctrl->val;
		if (ctx->ctrls_ready)
			ctx->hevc_level_auto = false;
		break;
	case V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME:
		ctx->force_key = true;
		break;
	default:
		break;
	}
	return 0;
}

static const struct v4l2_ctrl_ops venc_ctrl_ops = {
	.s_ctrl = venc_s_ctrl,
};

static int venc_ctrls_init(struct venc_ctx *ctx)
{
	struct v4l2_ctrl_handler *h = &ctx->ctrl_hdl;
	const struct v4l2_ctrl_ops *ops = &venc_ctrl_ops;

	v4l2_ctrl_handler_init(h, 20);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MIN_BUFFERS_FOR_OUTPUT,
			  1, 1, 1, 1);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_BITRATE,
			  100000, 200000000, 1, 4000000);
	v4l2_ctrl_new_std_menu(h, ops, V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
			       V4L2_MPEG_VIDEO_BITRATE_MODE_CBR,
			       ~(1U << V4L2_MPEG_VIDEO_BITRATE_MODE_CBR),
			       V4L2_MPEG_VIDEO_BITRATE_MODE_CBR);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_B_FRAMES,
			  0, 0, 1, 0);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE,
			  0, 1, 1, 1);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_H264_MIN_QP,
			  0, 51, 1, 0);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_H264_MAX_QP,
			  0, 51, 1, 51);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_HEVC_MIN_QP,
			  0, 51, 1, 0);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_HEVC_MAX_QP,
			  0, 51, 1, 51);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_GOP_SIZE,
			  0, 65535, 1, 10);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME,
			  0, 0, 0, 0);
	v4l2_ctrl_new_std_menu(h, ops, V4L2_CID_MPEG_VIDEO_HEADER_MODE,
			       V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME,
			       0,
			       V4L2_MPEG_VIDEO_HEADER_MODE_SEPARATE);
	v4l2_ctrl_new_std_menu(h, ops, V4L2_CID_MPEG_VIDEO_H264_PROFILE,
			       V4L2_MPEG_VIDEO_H264_PROFILE_MAIN,
			       ~(1U << V4L2_MPEG_VIDEO_H264_PROFILE_MAIN),
			       V4L2_MPEG_VIDEO_H264_PROFILE_MAIN);
	v4l2_ctrl_new_std_menu(h, ops, V4L2_CID_MPEG_VIDEO_H264_LEVEL,
			       V4L2_MPEG_VIDEO_H264_LEVEL_5_1, 0,
			       V4L2_MPEG_VIDEO_H264_LEVEL_4_0);
	v4l2_ctrl_new_std_menu(h, ops, V4L2_CID_MPEG_VIDEO_HEVC_PROFILE,
			       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN,
			       ~(1U << V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN),
			       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN);
	v4l2_ctrl_new_std_menu(h, ops, V4L2_CID_MPEG_VIDEO_HEVC_LEVEL,
			       V4L2_MPEG_VIDEO_HEVC_LEVEL_6_2, 0,
			       V4L2_MPEG_VIDEO_HEVC_LEVEL_4);
	if (h->error)
		return h->error;

	v4l2_ctrl_handler_setup(h);
	ctx->ctrls_ready = true;
	ctx->hevc_level_auto = true;
	return 0;
}

/* ------------------------------------------------------------------ */
/* vb2 queue ops                                                      */
/* ------------------------------------------------------------------ */
static int venc_queue_setup(struct vb2_queue *q, unsigned int *num_buffers,
			    unsigned int *num_planes, unsigned int sizes[],
			    struct device *alloc_devs[])
{
	struct venc_ctx *ctx = q->drv_priv;

	*num_planes = 1;
	if (!*num_buffers)
		*num_buffers = 2;
	if (q->type == V4L2_BUF_TYPE_VIDEO_OUTPUT) {
		if (!sizes[0])
			sizes[0] = ctx->out_sizeimage;
		else if (sizes[0] < ctx->out_sizeimage)
			return -EINVAL;
	} else {
		if (!sizes[0])
			sizes[0] = ctx->cap_sizeimage;
		else if (sizes[0] < ctx->cap_sizeimage)
			return -EINVAL;
	}
	if (alloc_devs)
		alloc_devs[0] = ctx->dev->dma_dev;
	return 0;
}

static int venc_buf_out_validate(struct vb2_buffer *vb)
{
	return 0;
}

static int venc_buf_init(struct vb2_buffer *vb)
{
	struct venc_vb2_buf *b = to_venc_buf(vb);
	struct sg_table *sgt;
	struct scatterlist *sg;
	dma_addr_t exp;
	u64 total = 0;
	unsigned int i;

	sgt = vb2_dma_sg_plane_desc(vb, 0);
	if (!sgt || !sgt->sgl)
		return -EINVAL;
	exp = sg_dma_address(sgt->sgl);
	b->iova = exp;
	b->size = vb2_plane_size(vb, 0);
	for_each_sg(sgt->sgl, sg, sgt->nents, i) {
		if (!sg_dma_len(sg) || sg_dma_address(sg) != exp) {
			pr_err("venc_v4l2: non-contiguous vb2 sg at %u\n", i);
			return -EINVAL;
		}
		exp += sg_dma_len(sg);
		total += sg_dma_len(sg);
	}
	if (total < b->size) {
		pr_err("venc_v4l2: sg total %llu < size %u\n", total, b->size);
		return -EINVAL;
	}
	INIT_LIST_HEAD(&b->node);
	return 0;
}

static void venc_buf_cleanup(struct vb2_buffer *vb)
{
	struct venc_vb2_buf *b = to_venc_buf(vb);

	b->iova = 0;
}

static int venc_buf_prepare(struct vb2_buffer *vb)
{
	struct venc_ctx *ctx = vb->vb2_queue->drv_priv;
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	unsigned long size = vb2_plane_size(vb, 0);

	if (vb->vb2_queue->type == V4L2_BUF_TYPE_VIDEO_OUTPUT) {
		u64 need = (u64)ctx->width * ctx->height * 3 / 2;

		if (vb2_get_plane_payload(vb, 0) < need ||
		    vb2_get_plane_payload(vb, 0) > size)
			return -EINVAL;
		vbuf->field = V4L2_FIELD_NONE;
	} else {
		vbuf->field = V4L2_FIELD_NONE;
		vb2_set_plane_payload(vb, 0, 0);
	}
	return 0;
}

static void venc_buf_queue(struct vb2_buffer *vb)
{
	struct venc_ctx *ctx = vb->vb2_queue->drv_priv;
	struct venc_vb2_buf *b = to_venc_buf(vb);
	unsigned long flags;

	spin_lock_irqsave(&ctx->qlock, flags);
	if (!b->node.next || !b->node.prev)
		INIT_LIST_HEAD(&b->node);
	if (vb->vb2_queue->type == V4L2_BUF_TYPE_VIDEO_OUTPUT)
		list_add_tail(&b->node, &ctx->out_ready);
	else
		list_add_tail(&b->node, &ctx->cap_ready);
	spin_unlock_irqrestore(&ctx->qlock, flags);
	wake_up_all(&ctx->wq);
}

static int venc_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct venc_ctx *ctx = q->drv_priv;
	int ret;

	if (!ctx->bufs_ready) {
		ret = venc_alloc_internal(ctx);
		if (ret)
			return ret;
		ctx->frame_idx = 0;
		ctx->last_idr_idx = 0;
		ctx->seq_no = 0;
		ctx->header_sent = false;
		ctx->draining = false;
		ctx->eos_sent = false;
		ctx->halting = false;
		ctx->force_key = false;
	}
	if (q->type == V4L2_BUF_TYPE_VIDEO_OUTPUT)
		ctx->out_streaming = true;
	else
		ctx->cap_streaming = true;
	wake_up_all(&ctx->wq);
	return 0;
}

static void venc_flush_list(struct venc_ctx *ctx, struct list_head *dead)
{
	struct venc_vb2_buf *b, *tmp;

	list_for_each_entry_safe(b, tmp, dead, node) {
		list_del_init(&b->node);
		vb2_buffer_done(&b->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	}
}

static void venc_stop_streaming(struct vb2_queue *q)
{
	struct venc_ctx *ctx = q->drv_priv;
	unsigned long flags;
	LIST_HEAD(dead);

	ctx->halting = true;
	wake_up_all(&ctx->wq);
	mutex_lock(&ctx->job_lock);
	if (q->type == V4L2_BUF_TYPE_VIDEO_OUTPUT)
		ctx->out_streaming = false;
	else
		ctx->cap_streaming = false;
	spin_lock_irqsave(&ctx->qlock, flags);
	list_splice_init(&ctx->out_ready, &dead);
	list_splice_init(&ctx->cap_ready, &dead);
	spin_unlock_irqrestore(&ctx->qlock, flags);
	venc_flush_list(ctx, &dead);

	if (!ctx->out_streaming && !ctx->cap_streaming) {
		venc_free_internal(ctx);
		ctx->header_sent = false;
		ctx->draining = false;
		ctx->eos_sent = false;
	}
	ctx->halting = false;
	mutex_unlock(&ctx->job_lock);
	wake_up_all(&ctx->wq);
}

static const struct vb2_ops venc_vb2_ops = {
	.queue_setup		= venc_queue_setup,
	.buf_out_validate	= venc_buf_out_validate,
	.buf_init		= venc_buf_init,
	.buf_prepare		= venc_buf_prepare,
	.buf_cleanup		= venc_buf_cleanup,
	.buf_queue		= venc_buf_queue,
	.start_streaming	= venc_start_streaming,
	.stop_streaming		= venc_stop_streaming,
};

/* ------------------------------------------------------------------ */
/* Encoder worker                                                     */
/* ------------------------------------------------------------------ */
static bool venc_work_ready(struct venc_ctx *ctx)
{
	if (ctx->halting)
		return false;
	if (!ctx->out_streaming || !ctx->cap_streaming)
		return false;
	if (!ctx->bufs_ready)
		return false;
	if (list_empty(&ctx->cap_ready))
		return false;
	if (!ctx->header_sent) {
		if (!list_empty(&ctx->out_ready))
			return true;
		/* STOP with no output buffers still has to emit an empty
		 * LAST capture buffer.
		 */
		if (ctx->draining && !ctx->eos_sent &&
		    !list_empty(&ctx->cap_ready))
			return true;
		return false;
	}
	if (!list_empty(&ctx->out_ready))
		return true;
	if (ctx->draining && !ctx->eos_sent)
		return true;
	return false;
}

static struct venc_vb2_buf *venc_take_buf(struct venc_ctx *ctx,
					  struct list_head *list)
{
	struct venc_vb2_buf *b = NULL;
	unsigned long flags;

	spin_lock_irqsave(&ctx->qlock, flags);
	if (!list_empty(list)) {
		b = list_first_entry(list, struct venc_vb2_buf, node);
		list_del_init(&b->node);
	}
	spin_unlock_irqrestore(&ctx->qlock, flags);
	return b;
}

static void venc_cap_sync_to_device(struct venc_ctx *ctx,
				    struct venc_vb2_buf *b)
{
	struct sg_table *sgt = vb2_dma_sg_plane_desc(&b->vb.vb2_buf, 0);

	if (sgt)
		dma_sync_sgtable_for_device(ctx->dev->dma_dev, sgt,
					    DMA_FROM_DEVICE);
}

static void venc_emit_header(struct venc_ctx *ctx, u8 *hdr, u32 hdr_len)
{
	struct venc_vb2_buf *cb;
	u64 ts = 0;
	u32 xflags = 0;
	struct v4l2_timecode tc = {};
	void *va;
	unsigned long flags;

	cb = venc_take_buf(ctx, &ctx->cap_ready);
	if (!cb)
		return;

	spin_lock_irqsave(&ctx->qlock, flags);
	if (!list_empty(&ctx->out_ready)) {
		struct venc_vb2_buf *ob =
			list_first_entry(&ctx->out_ready,
					 struct venc_vb2_buf, node);
		ts = ob->vb.vb2_buf.timestamp;
		xflags = ob->vb.flags &
			 (V4L2_BUF_FLAG_TIMECODE | V4L2_BUF_FLAG_TSTAMP_SRC_MASK);
		tc = ob->vb.timecode;
	}
	spin_unlock_irqrestore(&ctx->qlock, flags);

	va = vb2_plane_vaddr(&cb->vb.vb2_buf, 0);
	if (!va) {
		vb2_buffer_done(&cb->vb.vb2_buf, VB2_BUF_STATE_ERROR);
		return;
	}
	if (hdr_len > cb->size) {
		vb2_buffer_done(&cb->vb.vb2_buf, VB2_BUF_STATE_ERROR);
		return;
	}
	memcpy(va, hdr, hdr_len);
	venc_cap_sync_to_device(ctx, cb);

	cb->vb.vb2_buf.timestamp = ts;
	cb->vb.sequence = ctx->seq_no++;
	cb->vb.flags = xflags;
	cb->vb.timecode = tc;
	cb->vb.field = V4L2_FIELD_NONE;
	vb2_set_plane_payload(&cb->vb.vb2_buf, 0, hdr_len);
	vb2_buffer_done(&cb->vb.vb2_buf, VB2_BUF_STATE_DONE);
	ctx->header_sent = true;
}

static void venc_process_job(struct venc_ctx *ctx)
{
	struct venc_vb2_buf *ob, *cb;
	u8 hdr[256];
	u32 hdr_len = 0, bs_off = 0, payload;
	struct mtk_venc_h264_frame f = {};
	struct mtk_venc_hevc_frame vf = {};
	struct device *dev = ctx->dev->dma_dev;
	u32 level_idc, fps, gop_interval;
	bool is_idr, joined_hdr = false;
	bool hevc = ctx->cap_pixfmt == V4L2_PIX_FMT_HEVC;
	int ret;

	if (!ctx->header_sent &&
	    !(ctx->draining && list_empty(&ctx->out_ready))) {
		if (hevc) {
			ret = mtk_venc_hevc_build_headers(ctx->width,
					ctx->height,
					venc_hevc_selected_level(ctx),
					hdr, sizeof(hdr), &hdr_len);
		} else {
			ret = mtk_venc_h264_build_headers(ctx->width,
					ctx->height,
					venc_level_to_idc(ctx->level_v4l2),
					hdr, sizeof(hdr), &hdr_len);
		}
		if (ret) {
			pr_err("venc_v4l2: build headers failed %d\n", ret);
			return;
		}
		if (ctx->header_mode == V4L2_MPEG_VIDEO_HEADER_MODE_SEPARATE) {
			venc_emit_header(ctx, hdr, hdr_len);
			return;
		}
		joined_hdr = true;
		bs_off = ALIGN(hdr_len, VENC_BS_ALIGN);
		if (bs_off == hdr_len)
			bs_off += 0;	/* already aligned */
	}

	ob = venc_take_buf(ctx, &ctx->out_ready);
	cb = venc_take_buf(ctx, &ctx->cap_ready);

	if (!ob && !cb) {
		if (ctx->draining && !ctx->eos_sent) {
			/* no buffers left; nothing to mark */
		}
		return;
	}
	if (!ob && cb) {
		/* no output frame: only EOS may consume a capture buffer */
		if (ctx->draining && !ctx->eos_sent) {
			struct v4l2_event ev = { .type = V4L2_EVENT_EOS };

			cb->vb.vb2_buf.timestamp = ktime_get_ns();
			cb->vb.sequence = ctx->seq_no++;
			cb->vb.flags = V4L2_BUF_FLAG_LAST;
			cb->vb.field = V4L2_FIELD_NONE;
			vb2_set_plane_payload(&cb->vb.vb2_buf, 0, 0);
			/* Queue the EOS event before waking poll with the LAST
			 * capture buffer so both are visible together.
			 */
			v4l2_event_queue_fh(&ctx->fh, &ev);
			vb2_buffer_done(&cb->vb.vb2_buf, VB2_BUF_STATE_DONE);
			ctx->eos_sent = true;
		} else {
			spin_lock_irq(&ctx->qlock);
			list_add(&cb->node, &ctx->cap_ready);
			spin_unlock_irq(&ctx->qlock);
			wake_up_all(&ctx->wq);
		}
		return;
	}
	if (ob && !cb) {
		spin_lock_irq(&ctx->qlock);
		list_add(&ob->node, &ctx->out_ready);
		spin_unlock_irq(&ctx->qlock);
		wake_up_all(&ctx->wq);
		return;
	}

	if (joined_hdr) {
		void *va = vb2_plane_vaddr(&cb->vb.vb2_buf, 0);
		u32 filler_sz = bs_off - hdr_len;

		if (!va || bs_off + 64 > cb->size) {
			vb2_buffer_done(&ob->vb.vb2_buf, VB2_BUF_STATE_ERROR);
			vb2_buffer_done(&cb->vb.vb2_buf, VB2_BUF_STATE_ERROR);
			return;
		}
		memcpy(va, hdr, hdr_len);
		if (filler_sz) {
			u8 *p = (u8 *)va + hdr_len;

			/* 4-byte start code + filler NAL. */
			p[0] = 0x00; p[1] = 0x00; p[2] = 0x00; p[3] = 0x01;
			if (hevc) {
				/* HEVC filler_data NAL type 38 */
				p[4] = 0x4c;
				if (filler_sz > 5) {
					p[5] = 0x01;
					if (filler_sz > 6)
						memset(p + 6, 0xff,
						       filler_sz - 6);
				}
			} else {
				p[4] = 0x0c;
				if (filler_sz > VENC_FILLER_MARKER)
					memset(p + VENC_FILLER_MARKER,
					       0xff,
					       filler_sz -
					       VENC_FILLER_MARKER);
			}
		}
		venc_cap_sync_to_device(ctx, cb);
	}

	level_idc = venc_level_to_idc(ctx->level_v4l2);
	fps = ctx->tp_num ? DIV_ROUND_CLOSEST(ctx->tp_den, ctx->tp_num) : 30;
	if (!fps)
		fps = 30;
	gop_interval = ctx->gop_size ? ctx->gop_size : 1;
	is_idr = (ctx->frame_idx == 0) || ctx->force_key ||
		 (ctx->frame_idx % gop_interval == 0);
	ctx->force_key = false;

	if (hevc) {
		vf.width = ctx->width;
		vf.height = ctx->height;
		vf.is_idr = is_idr;
		vf.comv_search = !is_idr &&
			(ctx->frame_idx >= ctx->last_idr_idx + 2);
		vf.slot = ctx->frame_idx & 1;
		vf.frame_idx = ctx->frame_idx;
		vf.idr_idx = is_idr ? ctx->frame_idx : ctx->last_idr_idx;
		vf.bitrate = ctx->bitrate;
		vf.gop_size = ctx->gop_size;
		vf.fps = fps;
		vf.level_idc = venc_hevc_selected_level(ctx);
		vf.y_iova = ob->iova;
		vf.uv_iova = ob->iova +
			     (dma_addr_t)ctx->width * ctx->height;
		vf.bs_iova = cb->iova + bs_off;
		vf.bs_size = cb->size - bs_off;
		vf.rec_y[0] = ctx->rec_y[0].da;
		vf.rec_y[1] = ctx->rec_y[1].da;
		vf.rec_c[0] = ctx->rec_c[0].da;
		vf.rec_c[1] = ctx->rec_c[1].da;
		vf.mv[0] = ctx->mv[0].da;
		vf.mv[1] = ctx->mv[1].da;
		vf.work1 = ctx->work1.da;
		vf.work2 = ctx->work2.da;
		vf.work3 = ctx->work3.da;

		mtk_venc_hw_lock();
		ret = mtk_venc_hevc_encode_frame(ctx->dev->base, &vf);
		mtk_venc_hw_unlock();
	} else {
		f.width = ctx->width;
		f.height = ctx->height;
		f.is_idr = is_idr;
		f.slot = ctx->frame_idx & 1;
		f.bitrate = ctx->bitrate;
		f.gop_size = ctx->gop_size;
		f.fps = fps;
		f.level_idc = level_idc;
		f.y_iova = ob->iova;
		f.uv_iova = ob->iova +
			    (dma_addr_t)ctx->width * ctx->height;
		f.bs_iova = cb->iova + bs_off;
		f.bs_size = cb->size - bs_off;
		f.rec_y[0] = ctx->rec_y[0].da;
		f.rec_y[1] = ctx->rec_y[1].da;
		f.rec_c[0] = ctx->rec_c[0].da;
		f.rec_c[1] = ctx->rec_c[1].da;
		f.mv[0] = ctx->mv[0].da;
		f.mv[1] = ctx->mv[1].da;
		f.work1 = ctx->work1.da;
		f.work2 = ctx->work2.da;

		mtk_venc_hw_lock();
		ret = mtk_venc_h264_encode_frame(ctx->dev->base, &f);
		mtk_venc_hw_unlock();
	}

	if (ret) {
		pr_err("venc_v4l2: encode frame %u failed %d\n",
		       ctx->frame_idx, ret);
		vb2_buffer_done(&ob->vb.vb2_buf, VB2_BUF_STATE_ERROR);
		vb2_set_plane_payload(&cb->vb.vb2_buf, 0, 0);
		vb2_buffer_done(&cb->vb.vb2_buf, VB2_BUF_STATE_ERROR);
		return;
	}

	payload = bs_off + (hevc ? vf.out_bytes : f.out_bytes);
	if (payload > cb->size) {
		pr_err("venc_v4l2: bitstream %u > buffer %u\n",
		       payload, cb->size);
		vb2_buffer_done(&ob->vb.vb2_buf, VB2_BUF_STATE_ERROR);
		vb2_buffer_done(&cb->vb.vb2_buf, VB2_BUF_STATE_ERROR);
		return;
	}

	cb->vb.vb2_buf.timestamp = ob->vb.vb2_buf.timestamp;
	cb->vb.sequence = ctx->seq_no++;
	cb->vb.flags = (ob->vb.flags &
			(V4L2_BUF_FLAG_TIMECODE |
			 V4L2_BUF_FLAG_TSTAMP_SRC_MASK)) |
		       (is_idr ? V4L2_BUF_FLAG_KEYFRAME :
				 V4L2_BUF_FLAG_PFRAME);
	cb->vb.timecode = ob->vb.timecode;
	cb->vb.field = V4L2_FIELD_NONE;
	ob->vb.sequence = ctx->frame_idx;
	vb2_set_plane_payload(&cb->vb.vb2_buf, 0, payload);
	vb2_buffer_done(&ob->vb.vb2_buf, VB2_BUF_STATE_DONE);
	vb2_buffer_done(&cb->vb.vb2_buf, VB2_BUF_STATE_DONE);
	if (is_idr)
		ctx->last_idr_idx = ctx->frame_idx;
	ctx->frame_idx++;
	if (joined_hdr)
		ctx->header_sent = true;
	(void)dev;
}

static int venc_worker(void *data)
{
	struct venc_ctx *ctx = data;

	while (!kthread_should_stop()) {
		wait_event_interruptible(ctx->wq,
			kthread_should_stop() || venc_work_ready(ctx));
		if (kthread_should_stop())
			break;
		if (!venc_work_ready(ctx))
			continue;
		mutex_lock(&ctx->job_lock);
		if (!ctx->halting)
			venc_process_job(ctx);
		mutex_unlock(&ctx->job_lock);
	}
	return 0;
}

/* ------------------------------------------------------------------ */
/* V4L2 format / ioctl plumbing                                       */
/* ------------------------------------------------------------------ */
static void venc_update_sizes(struct venc_ctx *ctx)
{
	u64 raw = (u64)ctx->width * ctx->height * 3 / 2;

	ctx->out_sizeimage = PAGE_ALIGN((u32)raw);
	if (ctx->cap_sizeimage < VENC_CAP_BUF_SIZE)
		ctx->cap_sizeimage = VENC_CAP_BUF_SIZE;
}

static void venc_fill_pix(struct venc_ctx *ctx, struct v4l2_format *f,
			  u32 w, u32 h, u32 cap_fmt)
{
	struct v4l2_pix_format *p = &f->fmt.pix;
	u32 saved_cap = ctx->cap_sizeimage;

	p->field = V4L2_FIELD_NONE;
	p->colorspace = ctx->colorspace;
	p->xfer_func = ctx->xfer_func;
	p->ycbcr_enc = ctx->ycbcr_enc;
	p->quantization = ctx->quantization;
	p->width = w;
	p->height = h;
	if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT) {
		p->pixelformat = V4L2_PIX_FMT_NV12;
		p->bytesperline = w;
		p->sizeimage = PAGE_ALIGN((u32)((u64)w * h * 3 / 2));
	} else {
		p->pixelformat = cap_fmt;
		p->bytesperline = 0;
		ctx->cap_sizeimage = saved_cap;
		p->sizeimage = ctx->cap_sizeimage;
	}
}

static int venc_querycap(struct file *file, void *priv,
			 struct v4l2_capability *cap)
{
	strscpy(cap->driver, "mtk_vcu_venc_v4l2", sizeof(cap->driver));
	strscpy(cap->card, "MT6789 VENC H264/HEVC", sizeof(cap->card));
	return 0;
}

static int venc_enum_fmt_out(struct file *file, void *priv,
			     struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->flags = 0;
	f->pixelformat = V4L2_PIX_FMT_NV12;
	strscpy(f->description, "NV12", sizeof(f->description));
	return 0;
}

static int venc_enum_fmt_cap(struct file *file, void *priv,
			     struct v4l2_fmtdesc *f)
{
	if (f->index == 0) {
		f->flags = V4L2_FMT_FLAG_COMPRESSED |
			   V4L2_FMT_FLAG_ENC_CAP_FRAME_INTERVAL;
		f->pixelformat = V4L2_PIX_FMT_H264;
		strscpy(f->description, "H.264", sizeof(f->description));
		return 0;
	}
	if (f->index == 1) {
		f->flags = V4L2_FMT_FLAG_COMPRESSED |
			   V4L2_FMT_FLAG_ENC_CAP_FRAME_INTERVAL;
		f->pixelformat = V4L2_PIX_FMT_HEVC;
		strscpy(f->description, "HEVC", sizeof(f->description));
		return 0;
	}
	return -EINVAL;
}

static int venc_enum_framesizes(struct file *file, void *priv,
				struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index)
		return -EINVAL;
	switch (fsize->pixel_format) {
	case V4L2_PIX_FMT_NV12:
	case V4L2_PIX_FMT_H264:
	case V4L2_PIX_FMT_HEVC:
		break;
	default:
		return -EINVAL;
	}
	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = 640;
	fsize->stepwise.max_width = 1920;
	fsize->stepwise.step_width = 16;
	fsize->stepwise.min_height = 480;
	fsize->stepwise.max_height = 1080;
	fsize->stepwise.step_height = 16;
	return 0;
}

static int venc_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct venc_ctx *ctx = venc_ctx_from_file(file);
	u32 w = f->fmt.pix.width;
	u32 h = f->fmt.pix.height;
	u32 cap_fmt = ctx->cap_pixfmt;
	u32 out_colorspace = 0, out_xfer = 0, out_ycbcr = 0, out_quant = 0;
	bool out = f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT;

	if (out) {
		if (f->fmt.pix.pixelformat != V4L2_PIX_FMT_NV12)
			return -EINVAL;
		out_colorspace = f->fmt.pix.colorspace;
		out_xfer = f->fmt.pix.xfer_func;
		out_ycbcr = f->fmt.pix.ycbcr_enc;
		out_quant = f->fmt.pix.quantization;
	} else if (f->type == V4L2_BUF_TYPE_VIDEO_CAPTURE) {
		if (f->fmt.pix.pixelformat != V4L2_PIX_FMT_H264 &&
		    f->fmt.pix.pixelformat != V4L2_PIX_FMT_HEVC)
			return -EINVAL;
		cap_fmt = f->fmt.pix.pixelformat;
	} else {
		return -EINVAL;
	}

	if (!w || !h) {
		w = ctx->width ? ctx->width : VENC_DEF_W;
		h = ctx->height ? ctx->height : VENC_DEF_H;
	}
	w = clamp_t(u32, w, 64, 4096);
	h = clamp_t(u32, h, 64, 4096);
	w &= ~1u;
	h &= ~1u;
	venc_fill_pix(ctx, f, w, h, cap_fmt);
	if (out) {
		/* Preserve explicit colorspace/encoding fields requested by
		 * userspace on OUTPUT; capture inherits them from ctx.
		 */
		if (out_colorspace)
			f->fmt.pix.colorspace = out_colorspace;
		if (out_xfer)
			f->fmt.pix.xfer_func = out_xfer;
		if (out_ycbcr)
			f->fmt.pix.ycbcr_enc = out_ycbcr;
		if (out_quant)
			f->fmt.pix.quantization = out_quant;
	}
	return 0;
}

static int venc_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct venc_ctx *ctx = venc_ctx_from_file(file);

	if (f->type != V4L2_BUF_TYPE_VIDEO_OUTPUT &&
	    f->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	venc_fill_pix(ctx, f, ctx->width, ctx->height, ctx->cap_pixfmt);
	return 0;
}

static int venc_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct venc_ctx *ctx = venc_ctx_from_file(file);
	u32 w, h, req_cap = 0, req_pixfmt = ctx->cap_pixfmt;
	int ret;

	if (vb2_is_busy(&ctx->out_q) || vb2_is_busy(&ctx->cap_q))
		return -EBUSY;
	if (f->type == V4L2_BUF_TYPE_VIDEO_CAPTURE) {
		req_cap = PAGE_ALIGN(f->fmt.pix.sizeimage);
		req_pixfmt = f->fmt.pix.pixelformat;
	}
	ret = venc_try_fmt(file, priv, f);
	if (ret)
		return ret;
	w = f->fmt.pix.width;
	h = f->fmt.pix.height;
	if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT) {
		ctx->colorspace = f->fmt.pix.colorspace;
		ctx->xfer_func = f->fmt.pix.xfer_func;
		ctx->ycbcr_enc = f->fmt.pix.ycbcr_enc;
		ctx->quantization = f->fmt.pix.quantization;
	}
	if (w != ctx->width || h != ctx->height ||
	    req_pixfmt != ctx->cap_pixfmt) {
		if (ctx->bufs_ready)
			venc_free_internal(ctx);
		ctx->width = w;
		ctx->height = h;
		ctx->cap_pixfmt = req_pixfmt;
		ctx->out_sizeimage = PAGE_ALIGN((u32)((u64)w * h * 3 / 2));
	}
	if (req_cap > ctx->cap_sizeimage)
		ctx->cap_sizeimage = req_cap;
	venc_update_sizes(ctx);
	venc_fill_pix(ctx, f, ctx->width, ctx->height, ctx->cap_pixfmt);
	return 0;
}

static int venc_qbuf(struct file *file, void *priv, struct v4l2_buffer *b)
{
	struct venc_ctx *ctx = venc_ctx_from_file(file);
	struct video_device *vdev = video_devdata(file);
	struct vb2_queue *q = venc_queue_by_type(ctx, b->type);

	if (!q)
		return -EINVAL;
	return vb2_qbuf(q, vdev->v4l2_dev->mdev, b);
}

static int venc_dqbuf(struct file *file, void *priv, struct v4l2_buffer *b)
{
	struct venc_ctx *ctx = venc_ctx_from_file(file);
	struct vb2_queue *q = venc_queue_by_type(ctx, b->type);
	int ret;

	if (!q)
		return -EINVAL;
	ret = vb2_dqbuf(q, b, file->f_flags & O_NONBLOCK);
	if (!ret && b->type == V4L2_BUF_TYPE_VIDEO_CAPTURE &&
	    b->memory == V4L2_MEMORY_MMAP)
		b->m.offset += VENC_DST_OFF_BASE;
	return ret;
}

static int venc_querybuf(struct file *file, void *priv, struct v4l2_buffer *b)
{
	struct venc_ctx *ctx = venc_ctx_from_file(file);
	struct vb2_queue *q = venc_queue_by_type(ctx, b->type);
	int ret;

	if (!q)
		return -EINVAL;
	ret = vb2_querybuf(q, b);
	if (!ret && b->type == V4L2_BUF_TYPE_VIDEO_CAPTURE &&
	    b->memory == V4L2_MEMORY_MMAP)
		b->m.offset += VENC_DST_OFF_BASE;
	return ret;
}

static int venc_reqbufs(struct file *file, void *priv,
			struct v4l2_requestbuffers *p)
{
	struct venc_ctx *ctx = venc_ctx_from_file(file);
	struct vb2_queue *q = venc_queue_by_type(ctx, p->type);

	if (!q)
		return -EINVAL;
	return vb2_reqbufs(q, p);
}

static int venc_create_bufs(struct file *file, void *priv,
			    struct v4l2_create_buffers *p)
{
	struct venc_ctx *ctx = venc_ctx_from_file(file);
	struct vb2_queue *q = venc_queue_by_type(ctx, p->format.type);
	u32 pixfmt = p->format.fmt.pix.pixelformat;
	u32 sizeimage = p->format.fmt.pix.sizeimage;
	u32 need;

	if (!q)
		return -EINVAL;
	if (p->format.type == V4L2_BUF_TYPE_VIDEO_OUTPUT) {
		if (pixfmt != V4L2_PIX_FMT_NV12)
			return -EINVAL;
		need = ctx->out_sizeimage;
	} else {
		if (pixfmt != V4L2_PIX_FMT_H264 &&
		    pixfmt != V4L2_PIX_FMT_HEVC)
			return -EINVAL;
		need = ctx->cap_sizeimage;
	}
	if (sizeimage < need)
		return -EINVAL;
	return vb2_create_bufs(q, p);
}

static int venc_prepare_buf(struct file *file, void *priv,
			    struct v4l2_buffer *b)
{
	struct venc_ctx *ctx = venc_ctx_from_file(file);
	struct video_device *vdev = video_devdata(file);
	struct vb2_queue *q = venc_queue_by_type(ctx, b->type);

	if (!q)
		return -EINVAL;
	return vb2_prepare_buf(q, vdev->v4l2_dev->mdev, b);
}

static int venc_expbuf(struct file *file, void *priv,
		       struct v4l2_exportbuffer *p)
{
	struct venc_ctx *ctx = venc_ctx_from_file(file);
	struct vb2_queue *q = venc_queue_by_type(ctx, p->type);

	if (!q)
		return -EINVAL;
	return vb2_expbuf(q, p);
}

static int venc_streamon(struct file *file, void *priv, enum v4l2_buf_type i)
{
	struct venc_ctx *ctx = venc_ctx_from_file(file);
	struct vb2_queue *q = venc_queue_by_type(ctx, i);

	if (!q)
		return -EINVAL;
	return vb2_streamon(q, i);
}

static int venc_streamoff(struct file *file, void *priv, enum v4l2_buf_type i)
{
	struct venc_ctx *ctx = venc_ctx_from_file(file);
	struct vb2_queue *q = venc_queue_by_type(ctx, i);

	if (!q)
		return -EINVAL;
	return vb2_streamoff(q, i);
}

static int venc_encoder_cmd(struct file *file, void *priv,
			    struct v4l2_encoder_cmd *cmd)
{
	struct venc_ctx *ctx = venc_ctx_from_file(file);

	switch (cmd->cmd) {
	case V4L2_ENC_CMD_STOP:
		if (cmd->flags & ~V4L2_ENC_CMD_STOP_AT_GOP_END)
			return -EINVAL;
		ctx->draining = true;
		ctx->eos_sent = false;
		wake_up_all(&ctx->wq);
		return 0;
	case V4L2_ENC_CMD_START:
		if (cmd->flags)
			return -EINVAL;
		return 0;
	case V4L2_ENC_CMD_PAUSE:
	case V4L2_ENC_CMD_RESUME:
		/* Not supported by this stateful encoder. */
		return -EINVAL;
	default:
		return -EINVAL;
	}
}

static int venc_try_encoder_cmd(struct file *file, void *priv,
				struct v4l2_encoder_cmd *cmd)
{
	switch (cmd->cmd) {
	case V4L2_ENC_CMD_STOP:
		/* STOP_AT_GOP_END is not implemented; clear it like the
		 * driver would do for any other unsupported flag.
		 */
		cmd->flags = 0;
		return 0;
	case V4L2_ENC_CMD_START:
		cmd->flags = 0;
		return 0;
	case V4L2_ENC_CMD_PAUSE:
	case V4L2_ENC_CMD_RESUME:
		return -EINVAL;
	default:
		return -EINVAL;
	}
}

static int venc_g_parm(struct file *file, void *priv,
		       struct v4l2_streamparm *a)
{
	struct venc_ctx *ctx = venc_ctx_from_file(file);

	if (a->type != V4L2_BUF_TYPE_VIDEO_OUTPUT &&
	    a->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	memset(&a->parm, 0, sizeof(a->parm));
	if (a->type == V4L2_BUF_TYPE_VIDEO_OUTPUT) {
		a->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
		a->parm.output.timeperframe.numerator = ctx->tp_num;
		a->parm.output.timeperframe.denominator = ctx->tp_den;
	} else {
		a->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
		a->parm.capture.timeperframe.numerator = ctx->tp_num;
		a->parm.capture.timeperframe.denominator = ctx->tp_den;
	}
	return 0;
}

static int venc_s_parm(struct file *file, void *priv,
		       struct v4l2_streamparm *a)
{
	struct venc_ctx *ctx = venc_ctx_from_file(file);
	struct v4l2_fract *tpf;
	u32 num, den;

	if (a->type == V4L2_BUF_TYPE_VIDEO_OUTPUT) {
		tpf = &a->parm.output.timeperframe;
		num = tpf->numerator;
		den = tpf->denominator;
		memset(&a->parm, 0, sizeof(a->parm));
		a->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
		tpf = &a->parm.output.timeperframe;
	} else if (a->type == V4L2_BUF_TYPE_VIDEO_CAPTURE) {
		tpf = &a->parm.capture.timeperframe;
		num = tpf->numerator;
		den = tpf->denominator;
		memset(&a->parm, 0, sizeof(a->parm));
		a->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
		tpf = &a->parm.capture.timeperframe;
	} else {
		return -EINVAL;
	}
	if (num && den) {
		ctx->tp_num = num;
		ctx->tp_den = den;
	}
	tpf->numerator = ctx->tp_num;
	tpf->denominator = ctx->tp_den;
	return 0;
}

static int venc_subscribe_event(struct v4l2_fh *fh,
				const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 0, NULL);
	case V4L2_EVENT_CTRL:
		return v4l2_ctrl_subscribe_event(fh, sub);
	default:
		return -EINVAL;
	}
}

static int venc_unsubscribe_event(struct v4l2_fh *fh,
				  const struct v4l2_event_subscription *sub)
{
	return v4l2_event_unsubscribe(fh, sub);
}

static const struct v4l2_ioctl_ops venc_ioctl_ops = {
	.vidioc_querycap		= venc_querycap,
	.vidioc_enum_fmt_vid_out	= venc_enum_fmt_out,
	.vidioc_enum_fmt_vid_cap	= venc_enum_fmt_cap,
	.vidioc_enum_framesizes		= venc_enum_framesizes,
	.vidioc_g_fmt_vid_out		= venc_g_fmt,
	.vidioc_g_fmt_vid_cap		= venc_g_fmt,
	.vidioc_try_fmt_vid_out		= venc_try_fmt,
	.vidioc_try_fmt_vid_cap		= venc_try_fmt,
	.vidioc_s_fmt_vid_out		= venc_s_fmt,
	.vidioc_s_fmt_vid_cap		= venc_s_fmt,
	.vidioc_reqbufs			= venc_reqbufs,
	.vidioc_create_bufs		= venc_create_bufs,
	.vidioc_querybuf		= venc_querybuf,
	.vidioc_qbuf			= venc_qbuf,
	.vidioc_expbuf			= venc_expbuf,
	.vidioc_dqbuf			= venc_dqbuf,
	.vidioc_prepare_buf		= venc_prepare_buf,
	.vidioc_streamon		= venc_streamon,
	.vidioc_streamoff		= venc_streamoff,
	.vidioc_try_encoder_cmd		= venc_try_encoder_cmd,
	.vidioc_encoder_cmd		= venc_encoder_cmd,
	.vidioc_g_parm			= venc_g_parm,
	.vidioc_s_parm			= venc_s_parm,
	.vidioc_subscribe_event		= venc_subscribe_event,
	.vidioc_unsubscribe_event	= venc_unsubscribe_event,
};

static int venc_open(struct file *file)
{
	struct video_device *vdev = video_devdata(file);
	struct venc_dev *dev = video_get_drvdata(vdev);
	struct venc_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	ctx->dev = dev;
	mutex_init(&ctx->job_lock);
	spin_lock_init(&ctx->qlock);
	init_waitqueue_head(&ctx->wq);
	INIT_LIST_HEAD(&ctx->out_ready);
	INIT_LIST_HEAD(&ctx->cap_ready);
	ctx->width = VENC_DEF_W;
	ctx->height = VENC_DEF_H;
	ctx->out_sizeimage = PAGE_ALIGN((u32)((u64)ctx->width *
					     ctx->height * 3 / 2));
	ctx->cap_sizeimage = VENC_CAP_BUF_SIZE;
	ctx->cap_pixfmt = V4L2_PIX_FMT_H264;
	ctx->colorspace = V4L2_COLORSPACE_REC709;
	ctx->xfer_func = V4L2_XFER_FUNC_DEFAULT;
	ctx->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	ctx->quantization = V4L2_QUANTIZATION_DEFAULT;
	ctx->bitrate = 4000000;
	ctx->gop_size = 10;
	ctx->tp_num = 1;
	ctx->tp_den = 30;
	ctx->level_v4l2 = V4L2_MPEG_VIDEO_H264_LEVEL_4_0;
	ctx->hevc_level_v4l2 = V4L2_MPEG_VIDEO_HEVC_LEVEL_4;
	ctx->hevc_level_auto = true;
	ctx->header_mode = V4L2_MPEG_VIDEO_HEADER_MODE_SEPARATE;
	ctx->qp_min = 0;
	ctx->qp_max = 51;
	ctx->hevc_qp_min = 0;
	ctx->hevc_qp_max = 51;

	v4l2_fh_init(&ctx->fh, vdev);
	ret = venc_ctrls_init(ctx);
	if (ret) {
		v4l2_fh_exit(&ctx->fh);
		kfree(ctx);
		return ret;
	}
	ctx->fh.ctrl_handler = &ctx->ctrl_hdl;

	ctx->out_q.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	ctx->out_q.io_modes = VB2_MMAP;
	ctx->out_q.drv_priv = ctx;
	ctx->out_q.ops = &venc_vb2_ops;
	ctx->out_q.mem_ops = &vb2_dma_sg_memops;
	ctx->out_q.buf_struct_size = sizeof(struct venc_vb2_buf);
	ctx->out_q.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	ctx->out_q.lock = &dev->lock;
	ctx->out_q.dev = dev->dma_dev;
	ctx->out_q.gfp_flags = __GFP_DMA32;
	strscpy(ctx->out_q.name, "venc-out", sizeof(ctx->out_q.name));
	ret = vb2_queue_init(&ctx->out_q);
	if (ret)
		goto err_ctrl;

	ctx->cap_q.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	ctx->cap_q.io_modes = VB2_MMAP;
	ctx->cap_q.drv_priv = ctx;
	ctx->cap_q.ops = &venc_vb2_ops;
	ctx->cap_q.mem_ops = &vb2_dma_sg_memops;
	ctx->cap_q.buf_struct_size = sizeof(struct venc_vb2_buf);
	ctx->cap_q.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	ctx->cap_q.lock = &dev->lock;
	ctx->cap_q.dev = dev->dma_dev;
	ctx->cap_q.gfp_flags = __GFP_DMA32;
	strscpy(ctx->cap_q.name, "venc-cap", sizeof(ctx->cap_q.name));
	ret = vb2_queue_init(&ctx->cap_q);
	if (ret)
		goto err_outq;

	ctx->worker = kthread_run(venc_worker, ctx, "venc-enc");
	if (IS_ERR(ctx->worker)) {
		ret = PTR_ERR(ctx->worker);
		ctx->worker = NULL;
		goto err_capq;
	}

	file->private_data = &ctx->fh;
	v4l2_fh_add(&ctx->fh, file);
	return 0;

err_capq:
	vb2_queue_release(&ctx->cap_q);
err_outq:
	vb2_queue_release(&ctx->out_q);
err_ctrl:
	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int venc_release(struct file *file)
{
	struct venc_ctx *ctx = venc_ctx_from_file(file);
	struct venc_dev *dev = ctx->dev;

	if (ctx->worker) {
		mutex_lock(&ctx->job_lock);
		ctx->halting = true;
		mutex_unlock(&ctx->job_lock);
		wake_up_all(&ctx->wq);
		kthread_stop(ctx->worker);
		ctx->worker = NULL;
	}
	mutex_lock(&dev->lock);
	vb2_queue_release(&ctx->cap_q);
	vb2_queue_release(&ctx->out_q);
	mutex_unlock(&dev->lock);
	venc_free_internal(ctx);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	ctx->fh.ctrl_handler = NULL;
	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
	kfree(ctx);
	return 0;
}

static __poll_t venc_poll(struct file *file, poll_table *wait)
{
	struct venc_ctx *ctx = venc_ctx_from_file(file);
	struct vb2_queue *src_q = &ctx->out_q;
	struct vb2_queue *dst_q = &ctx->cap_q;
	__poll_t rc = 0;
	unsigned long flags;
	__poll_t req = poll_requested_events(wait);

	poll_wait(file, &src_q->done_wq, wait);
	poll_wait(file, &dst_q->done_wq, wait);
	poll_wait(file, &ctx->fh.wait, wait);
	if (!(req & (EPOLLOUT | EPOLLWRNORM | EPOLLIN | EPOLLRDNORM |
		     EPOLLPRI)))
		return 0;
	if (v4l2_event_pending(&ctx->fh))
		rc |= EPOLLPRI;
	if (!(req & (EPOLLOUT | EPOLLWRNORM | EPOLLIN | EPOLLRDNORM)))
		return rc;
	if ((!vb2_is_streaming(src_q) || src_q->error ||
	     list_empty(&src_q->queued_list)) &&
	    (!vb2_is_streaming(dst_q) || dst_q->error ||
	     (list_empty(&dst_q->queued_list) &&
	      !dst_q->last_buffer_dequeued)))
		return EPOLLERR;
	spin_lock_irqsave(&src_q->done_lock, flags);
	if (!list_empty(&src_q->done_list))
		rc |= EPOLLOUT | EPOLLWRNORM;
	spin_unlock_irqrestore(&src_q->done_lock, flags);
	spin_lock_irqsave(&dst_q->done_lock, flags);
	if (!list_empty(&dst_q->done_list) || dst_q->last_buffer_dequeued)
		rc |= EPOLLIN | EPOLLRDNORM;
	spin_unlock_irqrestore(&dst_q->done_lock, flags);
	return rc;
}

static int venc_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct venc_ctx *ctx = venc_ctx_from_file(file);
	unsigned long off = vma->vm_pgoff << PAGE_SHIFT;

	if (off >= VENC_DST_OFF_BASE) {
		vma->vm_pgoff -= (VENC_DST_OFF_BASE >> PAGE_SHIFT);
		return vb2_mmap(&ctx->cap_q, vma);
	}
	return vb2_mmap(&ctx->out_q, vma);
}

static const struct v4l2_file_operations venc_fops = {
	.owner		= THIS_MODULE,
	.open		= venc_open,
	.release	= venc_release,
	.poll		= venc_poll,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= venc_mmap,
};

static void venc_vdev_release(struct video_device *vdev)
{
}

static int venc_v4l2_probe(struct platform_device *pdev)
{
	struct venc_dev *dev;
	int ret;

	dev = devm_kzalloc(&pdev->dev, sizeof(*dev), GFP_KERNEL);
	if (!dev)
		return -ENOMEM;
	dev->pdev = pdev;
	dev->base = mtk_venc_get_base();
	dev->dma_dev = mtk_venc_get_dma_dev();
	if (!dev->base || !dev->dma_dev)
		return -EPROBE_DEFER;
	mutex_init(&dev->lock);

	ret = v4l2_device_register(&pdev->dev, &dev->v4l2_dev);
	if (ret)
		return ret;

	dev->vdev = video_device_alloc();
	if (!dev->vdev) {
		ret = -ENOMEM;
		goto err_v4l2;
	}
	strscpy(dev->vdev->name, "mtk-venc-m2m", sizeof(dev->vdev->name));
	dev->vdev->v4l2_dev = &dev->v4l2_dev;
	dev->vdev->fops = &venc_fops;
	dev->vdev->ioctl_ops = &venc_ioctl_ops;
	dev->vdev->release = venc_vdev_release;
	dev->vdev->lock = &dev->lock;
	dev->vdev->vfl_dir = VFL_DIR_M2M;
	dev->vdev->device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	video_set_drvdata(dev->vdev, dev);
	ret = video_register_device(dev->vdev, VFL_TYPE_VIDEO, -1);
	if (ret) {
		video_device_release(dev->vdev);
		dev->vdev = NULL;
		goto err_v4l2;
	}
	platform_set_drvdata(pdev, dev);
	dev_info(&pdev->dev, "MT6789 VENC V4L2 M2M H.264/HEVC ready (/dev/video%d)\n",
		 dev->vdev->num);
	return 0;

err_v4l2:
	v4l2_device_unregister(&dev->v4l2_dev);
	return ret;
}

static void venc_v4l2_remove(struct platform_device *pdev)
{
	struct venc_dev *dev = platform_get_drvdata(pdev);

	if (dev->vdev) {
		video_unregister_device(dev->vdev);
		video_device_release(dev->vdev);
		dev->vdev = NULL;
	}
	v4l2_device_unregister(&dev->v4l2_dev);
}

static struct platform_driver venc_v4l2_driver = {
	.probe	= venc_v4l2_probe,
	.remove	= venc_v4l2_remove,
	.driver	= {
		.name = "mtk-vcu-venc-v4l2",
	},
};

static struct platform_device *venc_v4l2_pdev;

static int __init venc_v4l2_init(void)
{
	int ret;

	ret = platform_driver_register(&venc_v4l2_driver);
	if (ret)
		return ret;
	venc_v4l2_pdev = platform_device_alloc("mtk-vcu-venc-v4l2", -1);
	if (!venc_v4l2_pdev) {
		platform_driver_unregister(&venc_v4l2_driver);
		return -ENOMEM;
	}
	ret = platform_device_add(venc_v4l2_pdev);
	if (ret) {
		platform_device_put(venc_v4l2_pdev);
		platform_driver_unregister(&venc_v4l2_driver);
		return ret;
	}
	return 0;
}

static void __exit venc_v4l2_exit(void)
{
	platform_device_unregister(venc_v4l2_pdev);
	platform_driver_unregister(&venc_v4l2_driver);
}

module_init(venc_v4l2_init);
module_exit(venc_v4l2_exit);

MODULE_DESCRIPTION("MT6789 VENC V4L2 M2M H.264/HEVC encoder frontend");
MODULE_LICENSE("GPL");
