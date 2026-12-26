// SPDX-License-Identifier: GPL-2.0-only
/*
 * mtk_vcu_v4l2 - V4L2 M2M frontend for the MT6789 VCU/VDEC.
 *
 * Phase 2 of docs/vcodec/KERNELSPACE_MIGRATION.md: exposes /dev/video0
 * (OUTPUT: H.264/HEVC/VP8/VP9/MPEG-2 bitstream) and /dev/video1
 * (CAPTURE: NV12) on top of the existing mtk_vcu kernel transport.
 *
 * All codecs (MPEG-2, H.264, HEVC, VP8, VP9) are decoded directly by
 * their in-kernel backends; v3avpud and /dev/vcu are not used.  Buffers
 * come from vb2_dma_sg on the vcu-dma IOMMU device and mtk_vcu.ko is only
 * used for VDEC power, IRQ wait/clear and the register window.
 *
 * Output is NV12: M21S is untiled in the kernel and cropped to the visible
 * width/height; H.264/HEVC frames are reordered by POC (ported from
 * temp/vcu_player) before being returned on the capture queue.
 */
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/kthread.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/vmalloc.h>
#include <linux/videodev2.h>
#include <media/v4l2-dev.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-event.h>
#include <media/videobuf2-dma-sg.h>
#include <media/videobuf2-v4l2.h>

#include "mtk_vcu_kapi.h"
#include "mtk_vcu_mpeg2.h"
#include "mtk_vcu_mpeg4.h"
#include "mtk_vcu_h264.h"
#include "mtk_vcu_hevc.h"
#include "mtk_vcu_vp8.h"
#include "mtk_vcu_vp9.h"

#define VCU_DEFAULT_WIDTH	1920
#define VCU_DEFAULT_HEIGHT	1080
#define VCU_OUT_BUF_SIZE	(4U * 1024 * 1024)
#define VCU_DST_OFF_BASE	(1UL << 30)
#define VCU_REORDER_DEPTH	4
#define VCU_PIC_RING		20

struct vcu_picbuf {
	struct sg_table	sgt;
	struct page	**pages;
	int		npages;
	u64		iova;
	u8		*vaddr;
	u32		size;
	u32		page_count;
};

struct vcu_codec {
	u32 pixfmt;
	u32 codec_id;
	u32 align_w;
	u32 align_h;
	const char *name;
};

static const struct vcu_codec vcu_codecs[] = {
	{ V4L2_PIX_FMT_H264,  1, 16, 16, "H.264" },
	{ V4L2_PIX_FMT_HEVC,  2, 64, 64, "HEVC" },
	{ V4L2_PIX_FMT_VP8,   4, 16, 32, "VP8" },
	{ V4L2_PIX_FMT_VP9,   5, 64, 64, "VP9" },
	{ V4L2_PIX_FMT_MPEG2, 8, 16, 32, "MPEG-2" },
	{ V4L2_PIX_FMT_MPEG4, 6, 16, 32, "MPEG-4" },
};

struct vcu_buf {
	struct vb2_v4l2_buffer	vb;
	struct list_head	node;
	u64			iova;
	u32			size;
	int			poc;
	u32			seq;
	bool			idr;
};

struct vcu_ctx {
	struct v4l2_fh		fh;
	struct vcu_dev		*dev;
};

struct vcu_dev {
	struct platform_device	*pdev;
	struct v4l2_device	v4l2_dev;
	struct video_device	*vdev_out;
	struct video_device	*vdev_cap;
	struct mutex		lock;		/* v4l2 / vb2 ioctl lock */
	struct mutex		job_lock;	/* serializes worker job vs stop */
	struct device		*dma_dev;	/* vcu-dma (IOMMU) */
	struct mtk_vcu		*vcu;

	struct vb2_queue	out_q;
	struct vb2_queue	cap_q;
	struct list_head	out_ready;
	struct list_head	cap_ready;
	struct list_head	frames;
	spinlock_t		qlock;
	wait_queue_head_t	wq;
	struct task_struct	*worker;
	int			frame_count;
	bool			halting;
	bool			out_streaming;
	bool			cap_streaming;
	bool			draining;
	bool			eos_sent;
	bool			session_active;
	bool			opened;
	u32			seq_no;

	u32			out_pixfmt;
	u32			cap_pixfmt;
	u32			width;
	u32			height;
	u32			codec_id;
	u32			align_w;
	u32			align_h;
	u32			out_sizeimage;
	u32			cap_sizeimage;
	u32			pic_size;
	u32			bit_depth;
	struct vcu_picbuf	pics[VCU_PIC_RING];
	u32			pic_idx;

	struct m2d_ctx		*mpeg2;
	struct m4d_ctx		*mpeg4;
	struct vcu_picbuf	mpeg4_inbuf;
	struct vcu_picbuf	mpeg4_work;
	bool			mpeg4_has_tinc;
	u32			mpeg4_tinc;
	u8			mpeg4_resync_disable;
	struct mtk_vcu_h264_ctx	*h264_ctx;
	struct mtk_vcu_hevc_ctx	*hevc_ctx;
	struct mtk_vcu_vp8_ctx	*vp8_ctx;
	struct mtk_vcu_vp9_ctx	*vp9_ctx;
	struct vcu_picbuf	mpeg2_inbuf;
	int			mpeg2_prev_anchor;
	int			mpeg2_last_anchor;
	u32			mpeg2_slot_cursor;
	u32			frames_ok;
	u32			frames_err;
};

static inline struct vcu_buf *to_vcu_buf(struct vb2_buffer *vb)
{
	return container_of(to_vb2_v4l2_buffer(vb), struct vcu_buf, vb);
}

static void vcu_update_capsize(struct vcu_dev *dev);

static const struct vcu_codec *vcu_codec_by_fmt(u32 pixfmt)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(vcu_codecs); i++)
		if (vcu_codecs[i].pixfmt == pixfmt)
			return &vcu_codecs[i];
	return NULL;
}

/* ------------------------------------------------------------------ */
/* M21S -> NV12 untile + crop                                         */
/* ------------------------------------------------------------------ */
static void vcu_untile_nv12(const u8 *src, u32 bw, u32 bh, u32 cw, u32 ch,
			    u8 *dst)
{
	u32 ntw = bw / 16, nth = bh / 32;
	u8 *dy = dst;
	u8 *duv = dst + (size_t)cw * ch;
	const u8 *p = src;
	u32 ty, tx, r;

	for (ty = 0; ty < nth; ty++) {
		for (tx = 0; tx < ntw; tx++) {
			u32 x = tx * 16;
			u32 copylen = (x < cw) ? min(16U, cw - x) : 0;

			for (r = 0; r < 32; r++) {
				u32 y = ty * 32 + r;

				if (copylen && y < ch)
					memcpy(dy + (size_t)y * cw + x, p, copylen);
				p += 16;
			}
		}
	}
	p = src + (size_t)bw * bh;
	for (ty = 0; ty < nth; ty++) {
		for (tx = 0; tx < ntw; tx++) {
			u32 x = tx * 16;
			u32 copylen = (x < cw) ? min(16U, cw - x) : 0;

			for (r = 0; r < 16; r++) {
				u32 y = ty * 16 + r;

				if (copylen && y < ch / 2)
					memcpy(duv + (size_t)y * cw + x, p, copylen);
				p += 16;
			}
		}
	}
}

static inline void vcu_put_p010(u8 *p, u32 val10)
{
	u16 v = (u16)(val10 << 6);

	p[0] = v & 0xff;
	p[1] = v >> 8;
}

/* MTST (HEVC Main10 10-bit tiled) -> P010 (10-bit in MSB of 16-bit) */
static void vcu_untile_mtst10_p010(const u8 *src, u32 bw, u32 bh,
				   u32 cw, u32 ch, u8 *dst)
{
	u32 ntx = bw / 16, nty = bh / 32;
	size_t uv_off = (size_t)bw * bh * 10 / 8;
	u8 *duv = dst + (size_t)cw * ch * 2;
	u32 ty, tx, sb, r, c;

	for (ty = 0; ty < nty; ty++) {
		for (tx = 0; tx < ntx; tx++) {
			const u8 *tile = src + (size_t)(ty * ntx + tx) * 640;

			for (sb = 0; sb < 8; sb++) {
				const u8 *g = tile + (size_t)sb * 80;
				u32 y0 = ty * 32 + sb * 4;

				for (r = 0; r < 4; r++) {
					u32 y = y0 + r;

					for (c = 0; c < 16; c++) {
						u32 x = tx * 16 + c;
						u32 val;

						if (x >= cw || y >= ch)
							continue;
						val = ((u32)g[16 + r * 16 + c] << 2) |
						      ((g[c] >> (2 * r)) & 3);
						vcu_put_p010(dst + ((size_t)y * cw + x) * 2,
							     val);
					}
				}
			}
		}
	}
	for (ty = 0; ty < nty; ty++) {
		for (tx = 0; tx < ntx; tx++) {
			const u8 *tile = src + uv_off +
					 (size_t)(ty * ntx + tx) * 320;

			for (sb = 0; sb < 4; sb++) {
				const u8 *g = tile + (size_t)sb * 80;
				u32 cy0 = ty * 16 + sb * 4;

				for (r = 0; r < 4; r++) {
					u32 cy = cy0 + r;

					for (c = 0; c < 8; c++) {
						u32 cx = tx * 8 + c;
						u32 u, v;
						const u8 *hp;
						u8 *o;

						if (cx >= cw / 2 || cy >= ch / 2)
							continue;
						hp = g + 16 + (r * 8 + c) * 2;
						u = ((u32)hp[0] << 2) |
						    ((g[2 * c] >> (2 * r)) & 3);
						v = ((u32)hp[1] << 2) |
						    ((g[2 * c + 1] >> (2 * r)) & 3);
						o = duv + ((size_t)cy * (cw / 2) + cx) * 4;
						vcu_put_p010(o, u);
						vcu_put_p010(o + 2, v);
					}
				}
			}
		}
	}
}

/* MTST (HEVC Main10 10-bit tiled) -> NV12 (8-bit fallback: >> 2) */
static void vcu_untile_mtst10_nv12(const u8 *src, u32 bw, u32 bh,
				   u32 cw, u32 ch, u8 *dst)
{
	u32 ntx = bw / 16, nty = bh / 32;
	size_t uv_off = (size_t)bw * bh * 10 / 8;
	u8 *duv = dst + (size_t)cw * ch;
	u32 ty, tx, sb, r, c;

	for (ty = 0; ty < nty; ty++) {
		for (tx = 0; tx < ntx; tx++) {
			const u8 *tile = src + (size_t)(ty * ntx + tx) * 640;

			for (sb = 0; sb < 8; sb++) {
				const u8 *g = tile + (size_t)sb * 80;
				u32 y0 = ty * 32 + sb * 4;

				for (r = 0; r < 4; r++) {
					u32 y = y0 + r;

					for (c = 0; c < 16; c++) {
						u32 x = tx * 16 + c;
						u32 val;

						if (x >= cw || y >= ch)
							continue;
						val = ((u32)g[16 + r * 16 + c] << 2) |
						      ((g[c] >> (2 * r)) & 3);
						dst[(size_t)y * cw + x] = val >> 2;
					}
				}
			}
		}
	}
	for (ty = 0; ty < nty; ty++) {
		for (tx = 0; tx < ntx; tx++) {
			const u8 *tile = src + uv_off +
					 (size_t)(ty * ntx + tx) * 320;

			for (sb = 0; sb < 4; sb++) {
				const u8 *g = tile + (size_t)sb * 80;
				u32 cy0 = ty * 16 + sb * 4;

				for (r = 0; r < 4; r++) {
					u32 cy = cy0 + r;

					for (c = 0; c < 8; c++) {
						u32 cx = tx * 8 + c;
						u32 u, v;
						const u8 *hp;
						u8 *o;

						if (cx >= cw / 2 || cy >= ch / 2)
							continue;
						hp = g + 16 + (r * 8 + c) * 2;
						u = ((u32)hp[0] << 2) |
						    ((g[2 * c] >> (2 * r)) & 3);
						v = ((u32)hp[1] << 2) |
						    ((g[2 * c + 1] >> (2 * r)) & 3);
						o = duv + ((size_t)cy * (cw / 2) + cx) * 2;
						o[0] = u >> 2;
						o[1] = v >> 2;
					}
				}
			}
		}
	}
}

/* M21S (8-bit tiled) -> P010 (8-bit promoted to 10-bit in MSBs) */
static void vcu_untile_m21s_p010(const u8 *src, u32 bw, u32 bh,
				 u32 cw, u32 ch, u8 *dst)
{
	u32 ntw = bw / 16, nth = bh / 32;
	u8 *duv = dst + (size_t)cw * ch * 2;
	const u8 *p = src;
	u32 ty, tx, r, j;

	for (ty = 0; ty < nth; ty++) {
		for (tx = 0; tx < ntw; tx++) {
			u32 x = tx * 16;

			for (r = 0; r < 32; r++) {
				u32 y = ty * 32 + r;

				for (j = 0; j < 16; j++) {
					u32 px = x + j;

					if (px < cw && y < ch)
						vcu_put_p010(dst + ((size_t)y * cw + px) * 2,
							     (u32)p[j] << 2);
				}
				p += 16;
			}
		}
	}
	p = src + (size_t)bw * bh;
	for (ty = 0; ty < nth; ty++) {
		for (tx = 0; tx < ntw; tx++) {
			u32 x = tx * 16;

			for (r = 0; r < 16; r++) {
				u32 y = ty * 16 + r;

				for (j = 0; j < 16; j++) {
					u32 px = x + j;

					if (px < cw && y < ch / 2)
						vcu_put_p010(duv + ((size_t)y * cw + px) * 2,
							     (u32)p[j] << 2);
				}
				p += 16;
			}
		}
	}
}

/* ------------------------------------------------------------------ */
/* Driver-owned M21S DPB ring (decouples VDEC output from NV12 vb2)   */
/* ------------------------------------------------------------------ */
static void vcu_pic_free(struct vcu_dev *dev, struct vcu_picbuf *p)
{
	int i;

	if (p->vaddr) {
		vunmap(p->vaddr);
		p->vaddr = NULL;
	}
	if (p->sgt.sgl) {
		if (p->sgt.nents)
			dma_unmap_sgtable(dev->dma_dev, &p->sgt,
					  DMA_BIDIRECTIONAL, 0);
		sg_free_table(&p->sgt);
		memset(&p->sgt, 0, sizeof(p->sgt));
	}
	if (p->pages) {
		for (i = 0; i < p->page_count; i++)
			if (p->pages[i])
				__free_page(p->pages[i]);
		kvfree(p->pages);
		p->pages = NULL;
	}
	p->npages = 0;
	p->page_count = 0;
	p->iova = 0;
	p->size = 0;
}

static void vcu_pics_free(struct vcu_dev *dev)
{
	int i;

	for (i = 0; i < VCU_PIC_RING; i++)
		vcu_pic_free(dev, &dev->pics[i]);
	dev->pic_idx = 0;
}

static inline void m2d_dcache_clean(unsigned long start, unsigned long end)
{
	unsigned long a;

	asm volatile("dsb ishst" ::: "memory");
	for (a = start & ~63UL; a < end; a += 64)
		asm volatile("dc cvac, %0" :: "r"(a) : "memory");
	asm volatile("dsb ish" ::: "memory");
}

static inline void m2d_dcache_inval(unsigned long start, unsigned long end)
{
	unsigned long a;

	asm volatile("dsb ishst" ::: "memory");
	for (a = start & ~63UL; a < end; a += 64)
		asm volatile("dc ivac, %0" :: "r"(a) : "memory");
	asm volatile("dsb ish" ::: "memory");
}

static int vcu_pic_alloc_one(struct vcu_dev *dev, struct vcu_picbuf *p,
			     u32 size)
{
	int npages = size >> PAGE_SHIFT;
	struct scatterlist *sg;
	u64 off = 0;
	int j, ret;

	memset(p, 0, sizeof(*p));
	if (!npages)
		return -EINVAL;
	p->size = size;
	p->npages = npages;
	p->pages = kvmalloc_array(npages, sizeof(*p->pages),
				  GFP_KERNEL | __GFP_ZERO);
	if (!p->pages)
		goto err;
	for (j = 0; j < npages; j++) {
		p->pages[j] = alloc_page(GFP_KERNEL | __GFP_DMA32);
		if (!p->pages[j])
			goto err;
		p->page_count++;
	}
	ret = sg_alloc_table(&p->sgt, npages, GFP_KERNEL);
	if (ret)
		goto err;
	for_each_sg(p->sgt.sgl, sg, npages, j)
		sg_set_page(sg, p->pages[j], PAGE_SIZE, 0);
	ret = dma_map_sgtable(dev->dma_dev, &p->sgt, DMA_BIDIRECTIONAL, 0);
	if (ret) {
		sg_free_table(&p->sgt);
		memset(&p->sgt, 0, sizeof(p->sgt));
		goto err;
	}
	p->iova = sg_dma_address(p->sgt.sgl);
	for_each_sg(p->sgt.sgl, sg, p->sgt.nents, j) {
		if (sg_dma_address(sg) != p->iova + off) {
			dev_err(&dev->pdev->dev,
				"non-contiguous IOVA in pic ring\n");
			goto err_unmap;
		}
		off += sg_dma_len(sg);
	}
	if (off != size) {
		dev_err(&dev->pdev->dev,
			"pic ring size mismatch %llu/%u\n", off, size);
		goto err_unmap;
	}
	p->vaddr = vmap(p->pages, npages, VM_MAP, PAGE_KERNEL);
	if (!p->vaddr)
		goto err_unmap;
	memset(p->vaddr, 0, size);
	m2d_dcache_clean((unsigned long)p->vaddr,
			 (unsigned long)p->vaddr + size);
	return 0;
err_unmap:
	dma_unmap_sgtable(dev->dma_dev, &p->sgt, DMA_BIDIRECTIONAL, 0);
	sg_free_table(&p->sgt);
	memset(&p->sgt, 0, sizeof(p->sgt));
err:
	vcu_pic_free(dev, p);
	return -ENOMEM;
}

static int vcu_pics_alloc(struct vcu_dev *dev)
{
	int i, ret;

	if (dev->pics[0].vaddr)
		return 0;
	if (!(dev->pic_size >> PAGE_SHIFT))
		return -EINVAL;
	for (i = 0; i < VCU_PIC_RING; i++) {
		ret = vcu_pic_alloc_one(dev, &dev->pics[i], dev->pic_size);
		if (ret)
			goto err;
	}
	dev->pic_idx = 0;
	dev_info(&dev->pdev->dev,
		 "pic ring: %d x %u bytes, slot0 iova=%#llx\n",
		 VCU_PIC_RING, dev->pic_size, dev->pics[0].iova);
	return 0;
err:
	vcu_pics_free(dev);
	return ret;
}



/* ------------------------------------------------------------------ */
/* Worker: decode one AU, untile, reorder and complete buffers        */
/* ------------------------------------------------------------------ */
static struct vcu_buf *vcu_take_min_poc(struct vcu_dev *dev)
{
	struct vcu_buf *b, *best = NULL;

	list_for_each_entry(b, &dev->frames, node) {
		if (!best || b->poc < best->poc)
			best = b;
	}
	if (best) {
		list_del_init(&best->node);
		dev->frame_count--;
	}
	return best;
}

static void vcu_emit_buf(struct vcu_dev *dev, struct vcu_buf *b)
{
	u32 size = dev->width * dev->height * 3 / 2;

	if (dev->cap_pixfmt == V4L2_PIX_FMT_P010)
		size = dev->width * dev->height * 3;
	vb2_set_plane_payload(&b->vb.vb2_buf, 0, size);
	if (b->idr)
		b->vb.flags |= V4L2_BUF_FLAG_KEYFRAME;
	else
		b->vb.flags &= ~V4L2_BUF_FLAG_KEYFRAME;
	b->vb.sequence = b->seq;
	vb2_buffer_done(&b->vb.vb2_buf, VB2_BUF_STATE_DONE);
}

static void vcu_flush_frames(struct vcu_dev *dev)
{
	struct vcu_buf *b;

	while ((b = vcu_take_min_poc(dev)))
		vcu_emit_buf(dev, b);
}

static int vcu_frame_ready(struct vcu_dev *dev, bool have_out, bool have_cap)
{
	if (dev->halting)
		return 0;
	if (dev->out_streaming && dev->cap_streaming) {
		if (have_out && have_cap)
			return 1;
		if (have_out && !have_cap && dev->frame_count > 0)
			return 1;
	}
	if (dev->draining && !have_out && !dev->eos_sent && have_cap)
		return 1;
	return 0;
}

static bool vcu_work_ready(struct vcu_dev *dev)
{
	unsigned long flags;
	bool have_out, have_cap;
	int ready;

	spin_lock_irqsave(&dev->qlock, flags);
	have_out = !list_empty(&dev->out_ready);
	have_cap = !list_empty(&dev->cap_ready);
	ready = vcu_frame_ready(dev, have_out, have_cap);
	spin_unlock_irqrestore(&dev->qlock, flags);
	return ready;
}

static int vcu_mpeg2_pick_slot(struct vcu_dev *dev, bool is_b)
{
	u32 i;

	for (i = 0; i < VCU_PIC_RING; i++) {
		int slot = dev->mpeg2_slot_cursor % VCU_PIC_RING;

		dev->mpeg2_slot_cursor = (slot + 1) % VCU_PIC_RING;
		if (slot == dev->mpeg2_last_anchor)
			continue;
		if (is_b && slot == dev->mpeg2_prev_anchor)
			continue;
		return slot;
	}
	return -EBUSY;
}

static int vcu_process_mpeg2_job(struct vcu_dev *dev, struct vcu_buf *ob,
				 struct vcu_buf *cb)
{
	const u8 *in = vb2_plane_vaddr(&ob->vb.vb2_buf, 0);
	u32 in_len = vb2_get_plane_payload(&ob->vb.vb2_buf, 0);
	struct m2d_info info;
	struct m2d_ios ios;
	struct vcu_picbuf *pic;
	u8 *dst;
	u32 bw, bh, need, payload_len;
	u64 fwd = 0, bwd = 0;
	int slot, ret;
	bool is_b;

	if (!in || !in_len)
		return -EINVAL;
	dst = vb2_plane_vaddr(&cb->vb.vb2_buf, 0);
	if (!dst)
		return -EINVAL;
	if (!dev->mpeg2) {
		dev->mpeg2 = mtk_vcu_mpeg2_ctx_create(dev->vcu);
		if (!dev->mpeg2)
			return -ENOMEM;
	}
	if (!dev->mpeg2_inbuf.vaddr) {
		ret = vcu_pic_alloc_one(dev, &dev->mpeg2_inbuf,
					VCU_OUT_BUF_SIZE + PAGE_SIZE);
		if (ret)
			return ret;
	}
	if (!dev->session_active) {
		mtk_vcu_mpeg2_ctx_reset(dev->mpeg2);
		dev->mpeg2_prev_anchor = -1;
		dev->mpeg2_last_anchor = -1;
		dev->mpeg2_slot_cursor = 0;
		dev->seq_no = 0;
	}
	ret = mtk_vcu_mpeg2_ctx_parse(dev->mpeg2, in, in_len, &info);
	if (ret) {
		dev_err(&dev->pdev->dev,
			"mpeg2 parse failed len=%u ret=%d\n", in_len, ret);
		return ret;
	}
	if (info.pic_offset > in_len)
		return -EINVAL;
	payload_len = in_len - info.pic_offset;
	if (payload_len > VCU_OUT_BUF_SIZE)
		return -EINVAL;
	/* The output buffer was written through the userspace mmap alias. */
	m2d_dcache_clean((unsigned long)in + info.pic_offset,
			 (unsigned long)in + info.pic_offset + payload_len);
	m2d_dcache_inval((unsigned long)in + info.pic_offset,
			 (unsigned long)in + info.pic_offset + payload_len);
	memcpy(dev->mpeg2_inbuf.vaddr, in + info.pic_offset, payload_len);
	memset(dev->mpeg2_inbuf.vaddr + payload_len, 0, 0x400);
	m2d_dcache_clean((unsigned long)dev->mpeg2_inbuf.vaddr,
			 (unsigned long)dev->mpeg2_inbuf.vaddr +
			 min_t(size_t, payload_len + 0x400,
			       dev->mpeg2_inbuf.size));
	dma_sync_sgtable_for_device(dev->dma_dev, &dev->mpeg2_inbuf.sgt,
				    DMA_BIDIRECTIONAL);
	bw = ALIGN(info.width, 16);
	bh = ALIGN(info.height, 32);
	if (info.width < 16 || info.width > 4096 ||
	    info.height < 16 || info.height > 4096)
		return -EINVAL;
	need = PAGE_ALIGN((u32)((size_t)bw * bh * 3 / 2));
	if (need > dev->cap_sizeimage) {
		dev_err(&dev->pdev->dev,
			"mpeg2 cap buffer too small: need=%u cap=%u\n",
			need, dev->cap_sizeimage);
		return -EINVAL;
	}
	if (!dev->session_active) {
		dev->width = info.width;
		dev->height = info.height;
		dev->bit_depth = 8;
		dev->pic_size = need;
		ret = mtk_vcu_kensure_power(dev->vcu);
		if (ret)
			return ret;
		ret = vcu_pics_alloc(dev);
		if (ret)
			return ret;
		dev->session_active = true;
		dev->pic_idx = 0;
		dev->mpeg2_prev_anchor = -1;
		dev->mpeg2_last_anchor = -1;
		dev->mpeg2_slot_cursor = 0;
	} else if (info.width != dev->width || info.height != dev->height) {
		dev_err(&dev->pdev->dev,
			"mpeg2 resolution change %ux%u -> %ux%u unsupported\n",
			dev->width, dev->height, info.width, info.height);
		return -EINVAL;
	}
	is_b = info.picture_coding_type == 3;
	slot = vcu_mpeg2_pick_slot(dev, is_b);
	if (slot < 0)
		return slot;
	if (info.picture_coding_type == 2) {
		if (dev->mpeg2_last_anchor < 0)
			return -EINVAL;
		fwd = dev->pics[dev->mpeg2_last_anchor].iova;
	} else if (is_b) {
		if (dev->mpeg2_last_anchor < 0 ||
		    dev->mpeg2_prev_anchor < 0)
			return -EINVAL;
		fwd = dev->pics[dev->mpeg2_prev_anchor].iova;
		bwd = dev->pics[dev->mpeg2_last_anchor].iova;
	}
	pic = &dev->pics[slot];
	m2d_dcache_clean((unsigned long)pic->vaddr,
			 (unsigned long)pic->vaddr + pic->size);
	dma_sync_sgtable_for_device(dev->dma_dev, &pic->sgt,
				    DMA_BIDIRECTIONAL);
	if (info.picture_coding_type == 2) {
		struct vcu_picbuf *rp = &dev->pics[dev->mpeg2_last_anchor];

		m2d_dcache_clean((unsigned long)rp->vaddr,
				 (unsigned long)rp->vaddr + rp->size);
		dma_sync_sgtable_for_device(dev->dma_dev, &rp->sgt,
					    DMA_BIDIRECTIONAL);
	} else if (is_b) {
		struct vcu_picbuf *r1 = &dev->pics[dev->mpeg2_prev_anchor];
		struct vcu_picbuf *r2 = &dev->pics[dev->mpeg2_last_anchor];

		m2d_dcache_clean((unsigned long)r1->vaddr,
				 (unsigned long)r1->vaddr + r1->size);
		dma_sync_sgtable_for_device(dev->dma_dev, &r1->sgt,
					    DMA_BIDIRECTIONAL);
		m2d_dcache_clean((unsigned long)r2->vaddr,
				 (unsigned long)r2->vaddr + r2->size);
		dma_sync_sgtable_for_device(dev->dma_dev, &r2->sgt,
					    DMA_BIDIRECTIONAL);
	}
	ios.in_iova = dev->mpeg2_inbuf.iova;
	ios.in_len = payload_len;
	ios.cur_iova = pic->iova;
	ios.fwd_iova = fwd;
	ios.bwd_iova = bwd;
	ret = mtk_vcu_mpeg2_ctx_decode(dev->mpeg2, &ios);
	if (ret) {
		dev_err(&dev->pdev->dev, "mpeg2 decode failed %d\n", ret);
		return ret;
	}
	dma_sync_sgtable_for_cpu(dev->dma_dev, &pic->sgt, DMA_BIDIRECTIONAL);
	m2d_dcache_inval((unsigned long)pic->vaddr,
			 (unsigned long)pic->vaddr + pic->size);
	vcu_untile_nv12(pic->vaddr, bw, bh, info.width, info.height, dst);
	m2d_dcache_clean((unsigned long)dst,
			 (unsigned long)dst +
			 (size_t)info.width * info.height * 3 / 2);
	dev->pic_idx++;
	cb->vb.vb2_buf.timestamp = ob->vb.vb2_buf.timestamp;
	cb->poc = 0;
	cb->idr = info.picture_coding_type == 1;
	cb->seq = dev->seq_no++;
	vb2_buffer_done(&ob->vb.vb2_buf, VB2_BUF_STATE_DONE);
	dev->frames_ok++;
	if (info.picture_coding_type == 1 ||
	    info.picture_coding_type == 2) {
		vcu_flush_frames(dev);
		list_add_tail(&cb->node, &dev->frames);
		dev->frame_count++;
		dev->mpeg2_prev_anchor = dev->mpeg2_last_anchor;
		dev->mpeg2_last_anchor = slot;
	} else {
		vcu_emit_buf(dev, cb);
	}
	return 0;
}

struct m4d_br {
	const u8 *d;
	size_t len;
	size_t bit;
};

static u32 m4d_br_u(struct m4d_br *b, unsigned int n)
{
	u32 v = 0;
	unsigned int i;

	for (i = 0; i < n; i++) {
		size_t pos = b->bit;

		if (pos + 1 > b->len * 8)
			return v;
		v = (v << 1) | ((b->d[pos >> 3] >> (7 - (pos & 7))) & 1);
		b->bit++;
	}
	return v;
}

static int m4d_parse_vol(const u8 *d, size_t len, u32 *tinc_out,
			  u8 *resync_out)
{
	size_t i, off = 0;
	struct m4d_br b;
	u32 ar, isid, verid = 1, vcp, shape, tinc, fixed, bits;
	u32 not8, qt, resync_disable;
	int vbv;

	for (i = 0; i + 4 <= len; i++) {
		if (d[i] == 0 && d[i + 1] == 0 && d[i + 2] == 1 &&
		    d[i + 3] == 0x20) {
			off = i + 4;
			break;
		}
	}
	if (!off)
		return 0;
	b.d = d + off;
	b.len = len - off;
	b.bit = 0;
	m4d_br_u(&b, 1);		/* random_accessible_vol */
	m4d_br_u(&b, 8);		/* video_object_type_indication */
	isid = m4d_br_u(&b, 1);
	if (isid) {
		verid = m4d_br_u(&b, 4);
		m4d_br_u(&b, 3);	/* video_object_layer_priority */
	}
	ar = m4d_br_u(&b, 4);
	if (ar == 15) {
		m4d_br_u(&b, 8);
		m4d_br_u(&b, 8);
	}
	vcp = m4d_br_u(&b, 1);
	if (vcp) {
		m4d_br_u(&b, 2);	/* chroma_format */
		m4d_br_u(&b, 1);	/* low_delay */
		vbv = m4d_br_u(&b, 1);
		if (vbv)
			return -EOPNOTSUPP;
	}
	shape = m4d_br_u(&b, 2);
	if (shape)
		return -EOPNOTSUPP;
	m4d_br_u(&b, 1);		/* marker */
	tinc = m4d_br_u(&b, 16);
	m4d_br_u(&b, 1);		/* marker */
	fixed = m4d_br_u(&b, 1);
	if (fixed) {
		bits = (tinc > 1) ? (32 - __builtin_clz(tinc - 1)) : 1;
		m4d_br_u(&b, bits);
	}
	m4d_br_u(&b, 1);		/* marker */
	m4d_br_u(&b, 13);		/* width */
	m4d_br_u(&b, 1);		/* marker */
	m4d_br_u(&b, 13);		/* height */
	m4d_br_u(&b, 1);		/* marker */
	m4d_br_u(&b, 1);		/* interlaced */
	m4d_br_u(&b, 1);		/* obmc_disable */
	m4d_br_u(&b, verid == 1 ? 1 : 2);	/* sprite_enable */
	not8 = m4d_br_u(&b, 1);
	if (not8) {
		m4d_br_u(&b, 4);	/* quant_precision */
		m4d_br_u(&b, 4);	/* bits_per_pixel */
	}
	qt = m4d_br_u(&b, 1);
	if (qt)
		return -EOPNOTSUPP;
	if (verid != 1)
		m4d_br_u(&b, 1);	/* quarter_sample */
	m4d_br_u(&b, 1);		/* complexity_estimation_disable */
	resync_disable = m4d_br_u(&b, 1);
	if (!tinc || tinc > 65535)
		return -EOPNOTSUPP;
	*tinc_out = tinc;
	*resync_out = resync_disable;
	return 1;
}

static int m4d_parse_vop(const u8 *d, size_t len, u32 tinc,
			 struct m4d_ios *ios)
{
	size_t i, off = 0;
	struct m4d_br b;
	u32 type, coded, bits;

	for (i = 0; i + 4 <= len; i++) {
		if (d[i] == 0 && d[i + 1] == 0 && d[i + 2] == 1 &&
		    d[i + 3] == 0xb6) {
			off = i + 4;
			break;
		}
	}
	if (!off)
		return -EINVAL;
	b.d = d + off;
	b.len = len - off;
	b.bit = 0;
	type = m4d_br_u(&b, 2);
	while (m4d_br_u(&b, 1))
		;			/* modulo_time_base */
	m4d_br_u(&b, 1);		/* marker */
	bits = (tinc > 1) ? (32 - __builtin_clz(tinc - 1)) : 1;
	m4d_br_u(&b, bits);		/* vop_time_increment */
	m4d_br_u(&b, 1);		/* marker */
	coded = m4d_br_u(&b, 1);
	if (type > 1 || !coded)
		return -EOPNOTSUPP;
	ios->vop_type = type;
	ios->rounding = type ? m4d_br_u(&b, 1) : 0;
	m4d_br_u(&b, 3);		/* intra_dc_vlc_thr + reserved */
	ios->quant = m4d_br_u(&b, 5);
	ios->fcode_fwd = type ? m4d_br_u(&b, 3) : 0;
	/* eBufGetBitCnt(): bit position of the first macroblock in the AU
	 * (VOP start code offset + 4-byte start code + VOP header bits). */
	ios->hdr_bits = (off - 4 + 4) * 8 + b.bit;
	return 0;
}

static int vcu_process_mpeg4_job(struct vcu_dev *dev, struct vcu_buf *ob,
				 struct vcu_buf *cb)
{
	const u8 *in = vb2_plane_vaddr(&ob->vb.vb2_buf, 0);
	u32 in_len = vb2_get_plane_payload(&ob->vb.vb2_buf, 0);
	struct m4d_ios ios;
	struct vcu_picbuf *pic;
	u8 *dst;
	u32 bw, bh;
	int slot, ret, parsed;

	if (!in || !in_len)
		return -EINVAL;
	if (dev->width != 640 || dev->height != 480) {
		dev_err(&dev->pdev->dev,
			"mpeg4: only 640x480 is supported by the current register stream\n");
		return -EOPNOTSUPP;
	}
	dst = vb2_plane_vaddr(&cb->vb.vb2_buf, 0);
	if (!dst)
		return -EINVAL;
	parsed = m4d_parse_vol(in, in_len, &dev->mpeg4_tinc,
			       &dev->mpeg4_resync_disable);
	if (parsed == 1)
		dev->mpeg4_has_tinc = true;
	else if (parsed < 0)
		return parsed;
	if (!dev->mpeg4_has_tinc)
		return -EINVAL;
	memset(&ios, 0, sizeof(ios));
	ret = m4d_parse_vop(in, in_len, dev->mpeg4_tinc, &ios);
	if (ret)
		return ret;
	ios.tinc = dev->mpeg4_tinc;
	ios.resync_disable = dev->mpeg4_resync_disable;
	if (!dev->mpeg4) {
		dev->mpeg4 = mtk_vcu_mpeg4_ctx_create(dev->vcu);
		if (!dev->mpeg4)
			return -ENOMEM;
	}
	if (!dev->mpeg4_inbuf.vaddr) {
		ret = vcu_pic_alloc_one(dev, &dev->mpeg4_inbuf,
					VCU_OUT_BUF_SIZE);
		if (ret)
			return ret;
	}
	if (!dev->mpeg4_work.vaddr) {
		ret = vcu_pic_alloc_one(dev, &dev->mpeg4_work,
					VCU_OUT_BUF_SIZE);
		if (ret)
			return ret;
		memset(dev->mpeg4_work.vaddr, 0, dev->mpeg4_work.size);
		m2d_dcache_clean((unsigned long)dev->mpeg4_work.vaddr,
				 (unsigned long)dev->mpeg4_work.vaddr +
				 dev->mpeg4_work.size);
		dma_sync_sgtable_for_device(dev->dma_dev,
					    &dev->mpeg4_work.sgt,
					    DMA_BIDIRECTIONAL);
	}
	if (!dev->session_active) {
		mtk_vcu_mpeg4_ctx_reset(dev->mpeg4);
		memset(dev->mpeg4_work.vaddr, 0, dev->mpeg4_work.size);
		m2d_dcache_clean((unsigned long)dev->mpeg4_work.vaddr,
				 (unsigned long)dev->mpeg4_work.vaddr +
				 dev->mpeg4_work.size);
		dma_sync_sgtable_for_device(dev->dma_dev,
					    &dev->mpeg4_work.sgt,
					    DMA_BIDIRECTIONAL);
		ret = mtk_vcu_kreset(dev->vcu);
		if (ret)
			return ret;
		ret = vcu_pics_alloc(dev);
		if (ret)
			return ret;
		dev->session_active = true;
		dev->pic_idx = 0;
		dev->seq_no = 0;
	}

	slot = dev->pic_idx % VCU_PIC_RING;
	pic = &dev->pics[slot];
	if (in_len + M4D_PAD_BYTES > VCU_OUT_BUF_SIZE)
		return -EINVAL;
	memcpy(dev->mpeg4_inbuf.vaddr, in, in_len);
	memset(dev->mpeg4_inbuf.vaddr + in_len, 0, M4D_PAD_BYTES);
	m2d_dcache_clean((unsigned long)dev->mpeg4_inbuf.vaddr,
			 (unsigned long)dev->mpeg4_inbuf.vaddr +
			 in_len + M4D_PAD_BYTES);
	dma_sync_sgtable_for_device(dev->dma_dev, &dev->mpeg4_inbuf.sgt,
				    DMA_BIDIRECTIONAL);
	m2d_dcache_clean((unsigned long)pic->vaddr,
			 (unsigned long)pic->vaddr + pic->size);
	dma_sync_sgtable_for_device(dev->dma_dev, &pic->sgt,
				    DMA_BIDIRECTIONAL);
	ios.in_iova = dev->mpeg4_inbuf.iova;
	ios.in_len = in_len;
	ios.out_iova = pic->iova;
	ios.work_iova = dev->mpeg4_work.iova;
	ret = mtk_vcu_mpeg4_ctx_decode(dev->mpeg4, &ios, ios.vop_type == 1);
	if (ret) {
		dev_err(&dev->pdev->dev, "mpeg4 decode failed %d\n", ret);
		return ret;
	}
	dma_sync_sgtable_for_cpu(dev->dma_dev, &pic->sgt,
				 DMA_BIDIRECTIONAL);
	m2d_dcache_inval((unsigned long)pic->vaddr,
			 (unsigned long)pic->vaddr + pic->size);
	bw = ALIGN(dev->width, dev->align_w);
	bh = ALIGN(dev->height, dev->align_h);
	vcu_untile_nv12(pic->vaddr, bw, bh, dev->width, dev->height, dst);
	m2d_dcache_clean((unsigned long)dst,
			 (unsigned long)dst +
			 (size_t)dev->width * dev->height * 3 / 2);
	dev->pic_idx++;
	cb->vb.vb2_buf.timestamp = ob->vb.vb2_buf.timestamp;
	cb->poc = 0;
	cb->idr = ios.vop_type == 0;
	cb->seq = dev->seq_no++;
	vb2_buffer_done(&ob->vb.vb2_buf, VB2_BUF_STATE_DONE);
	dev->frames_ok++;
	vcu_emit_buf(dev, cb);
	return 0;
}

static int vcu_process_h264_job(struct vcu_dev *dev, struct vcu_buf *ob,
				struct vcu_buf *cb)
{
	const u8 *in = vb2_plane_vaddr(&ob->vb.vb2_buf, 0);
	u32 in_len = vb2_get_plane_payload(&ob->vb.vb2_buf, 0);
	struct h264_pic_info info;
	struct h264_frame_result res;
	struct vcu_picbuf *pic;
	struct vcu_buf *b;
	u8 *dst;
	u32 bw, bh, need;
	int slot, ret;

	if (!in || !in_len)
		return -EINVAL;
	dst = vb2_plane_vaddr(&cb->vb.vb2_buf, 0);
	if (!dst)
		return -EINVAL;
	if (!dev->h264_ctx) {
		dev->h264_ctx = mtk_vcu_h264_ctx_create(dev->vcu, dev->dma_dev);
		if (!dev->h264_ctx)
			return -ENOMEM;
	}
	ret = mtk_vcu_h264_ctx_parse(dev->h264_ctx, in, in_len, &info);
	if (ret) {
		dev_err(&dev->pdev->dev, "h264 parse failed len=%u ret=%d\n",
			in_len, ret);
		return ret;
	}
	if (info.no_slice)
		return -EINVAL;
	if (info.bit_depth != 8)
		return -EOPNOTSUPP;
	if (!dev->session_active) {
		bw = ALIGN(info.width, dev->align_w);
		bh = ALIGN(info.height, dev->align_h);
		need = PAGE_ALIGN((u32)((size_t)bw * bh * 3 / 2));
		dev->width = info.width;
		dev->height = info.height;
		dev->bit_depth = 8;
		dev->pic_size = need;
		ret = mtk_vcu_kensure_power(dev->vcu);
		if (ret)
			return ret;
		ret = vcu_pics_alloc(dev);
		if (ret)
			return ret;
		dev->session_active = true;
		dev->pic_idx = 0;
		dev->seq_no = 0;
	} else if (info.width != dev->width || info.height != dev->height) {
		dev_err(&dev->pdev->dev,
			"h264 resolution change %ux%u -> %ux%u unsupported\n",
			dev->width, dev->height, info.width, info.height);
		return -EINVAL;
	}
	slot = dev->pic_idx % VCU_PIC_RING;
	pic = &dev->pics[slot];
	m2d_dcache_clean((unsigned long)pic->vaddr,
			 (unsigned long)pic->vaddr + pic->size);
	dma_sync_sgtable_for_device(dev->dma_dev, &pic->sgt,
				    DMA_BIDIRECTIONAL);
	ret = mtk_vcu_h264_ctx_decode(dev->h264_ctx, pic->iova, slot, &res);
	if (ret) {
		dev_err(&dev->pdev->dev, "h264 decode failed %d\n", ret);
		return ret;
	}
	dma_sync_sgtable_for_cpu(dev->dma_dev, &pic->sgt,
				 DMA_BIDIRECTIONAL);
	m2d_dcache_inval((unsigned long)pic->vaddr,
			 (unsigned long)pic->vaddr + pic->size);
	bw = ALIGN(dev->width, dev->align_w);
	bh = ALIGN(dev->height, dev->align_h);
	vcu_untile_nv12(pic->vaddr, bw, bh, dev->width, dev->height, dst);
	m2d_dcache_clean((unsigned long)dst,
			 (unsigned long)dst +
			 (size_t)dev->width * dev->height * 3 / 2);
	dev->pic_idx++;
	cb->vb.vb2_buf.timestamp = ob->vb.vb2_buf.timestamp;
	cb->poc = res.poc;
	cb->idr = res.idr;
	cb->seq = dev->seq_no++;
	vb2_buffer_done(&ob->vb.vb2_buf, VB2_BUF_STATE_DONE);
	dev->frames_ok++;
	if (res.idr)
		vcu_flush_frames(dev);
	list_add_tail(&cb->node, &dev->frames);
	dev->frame_count++;
	while (dev->frame_count > VCU_REORDER_DEPTH) {
		b = vcu_take_min_poc(dev);
		if (!b)
			break;
		vcu_emit_buf(dev, b);
	}
	return 0;
}

static int vcu_process_hevc_job(struct vcu_dev *dev, struct vcu_buf *ob,
				struct vcu_buf *cb)
{
	const u8 *in = vb2_plane_vaddr(&ob->vb.vb2_buf, 0);
	u32 in_len = vb2_get_plane_payload(&ob->vb.vb2_buf, 0);
	struct hevc_pic_info info;
	struct hevc_frame_result res;
	struct vcu_picbuf *pic;
	struct vcu_buf *b;
	u8 *dst;
	u32 bw, bh, need;
	int slot, ret;

	if (!in || !in_len)
		return -EINVAL;
	dst = vb2_plane_vaddr(&cb->vb.vb2_buf, 0);
	if (!dst)
		return -EINVAL;
	if (!dev->hevc_ctx) {
		dev->hevc_ctx = mtk_vcu_hevc_ctx_create(dev->vcu, dev->dma_dev);
		if (!dev->hevc_ctx)
			return -ENOMEM;
	}
	ret = mtk_vcu_hevc_ctx_parse(dev->hevc_ctx, in, in_len, &info);
	if (ret) {
		dev_err(&dev->pdev->dev, "hevc parse failed len=%u ret=%d\n",
			in_len, ret);
		return ret;
	}
	if (info.no_slice)
		return -EINVAL;
	if (info.bit_depth != 8 && info.bit_depth != 10)
		return -EOPNOTSUPP;
	if (!dev->session_active) {
		bw = ALIGN(info.width, dev->align_w);
		bh = ALIGN(info.height, dev->align_h);
		need = info.bit_depth > 8 ?
			PAGE_ALIGN((u32)((size_t)bw * bh * 15 / 8)) :
			PAGE_ALIGN((u32)((size_t)bw * bh * 3 / 2));
		dev->width = info.width;
		dev->height = info.height;
		dev->bit_depth = info.bit_depth;
		dev->pic_size = need;
		ret = mtk_vcu_kreset(dev->vcu);
		if (ret)
			return ret;
		ret = vcu_pics_alloc(dev);
		if (ret)
			return ret;
		dev->session_active = true;
		dev->pic_idx = 0;
		dev->seq_no = 0;
	} else if (info.width != dev->width ||
		   info.height != dev->height ||
		   info.bit_depth != dev->bit_depth) {
		dev_err(&dev->pdev->dev,
			"hevc resolution/bitdepth change %ux%u/%u -> %ux%u/%u unsupported\n",
			dev->width, dev->height, dev->bit_depth,
			info.width, info.height, info.bit_depth);
		return -EINVAL;
	}
	slot = dev->pic_idx % VCU_PIC_RING;
	pic = &dev->pics[slot];
	m2d_dcache_clean((unsigned long)pic->vaddr,
			 (unsigned long)pic->vaddr + pic->size);
	dma_sync_sgtable_for_device(dev->dma_dev, &pic->sgt,
				    DMA_BIDIRECTIONAL);
	ret = mtk_vcu_hevc_ctx_decode(dev->hevc_ctx, pic->iova, slot, &res);
	if (ret) {
		dev_err(&dev->pdev->dev, "hevc decode failed %d\n", ret);
		return ret;
	}
	dma_sync_sgtable_for_cpu(dev->dma_dev, &pic->sgt, DMA_BIDIRECTIONAL);
	m2d_dcache_inval((unsigned long)pic->vaddr,
			 (unsigned long)pic->vaddr + pic->size);
	bw = ALIGN(dev->width, dev->align_w);
	bh = ALIGN(dev->height, dev->align_h);
	if (dev->bit_depth > 8) {
		if (dev->cap_pixfmt == V4L2_PIX_FMT_P010)
			vcu_untile_mtst10_p010(pic->vaddr, bw, bh, dev->width,
					       dev->height, dst);
		else
			vcu_untile_mtst10_nv12(pic->vaddr, bw, bh, dev->width,
					       dev->height, dst);
	} else if (dev->cap_pixfmt == V4L2_PIX_FMT_P010) {
		vcu_untile_m21s_p010(pic->vaddr, bw, bh, dev->width,
				     dev->height, dst);
	} else {
		vcu_untile_nv12(pic->vaddr, bw, bh, dev->width, dev->height,
				dst);
	}
	if (dev->bit_depth > 8) {
		size_t vsz = (size_t)dev->width * dev->height * 3;

		if (dev->cap_pixfmt == V4L2_PIX_FMT_P010)
			m2d_dcache_clean((unsigned long)dst,
					 (unsigned long)dst + vsz);
		else
			m2d_dcache_clean((unsigned long)dst,
					 (unsigned long)dst +
					 (size_t)dev->width * dev->height * 3 / 2);
	} else {
		m2d_dcache_clean((unsigned long)dst,
				 (unsigned long)dst +
				 (size_t)dev->width * dev->height * 3 / 2);
	}
	dev->pic_idx++;
	cb->vb.vb2_buf.timestamp = ob->vb.vb2_buf.timestamp;
	cb->poc = res.poc;
	cb->idr = res.idr;
	cb->seq = dev->seq_no++;
	vb2_buffer_done(&ob->vb.vb2_buf, VB2_BUF_STATE_DONE);
	dev->frames_ok++;
	if (res.idr)
		vcu_flush_frames(dev);
	list_add_tail(&cb->node, &dev->frames);
	dev->frame_count++;
	while (dev->frame_count > VCU_REORDER_DEPTH) {
		b = vcu_take_min_poc(dev);
		if (!b)
			break;
		vcu_emit_buf(dev, b);
	}
	return 0;
}

static int vcu_process_vp8_job(struct vcu_dev *dev, struct vcu_buf *ob,
				struct vcu_buf *cb)
{
	const u8 *in = vb2_plane_vaddr(&ob->vb.vb2_buf, 0);
	u32 in_len = vb2_get_plane_payload(&ob->vb.vb2_buf, 0);
	struct vp8_pic_info info;
	struct vp8_frame_result res;
	struct vcu_picbuf *pic;
	u8 *dst;
	u32 bw, bh, need;
	int slot, ret;

	if (!in || !in_len)
		return -EINVAL;
	dst = vb2_plane_vaddr(&cb->vb.vb2_buf, 0);
	if (!dst)
		return -EINVAL;
	if (!dev->vp8_ctx) {
		dev->vp8_ctx = mtk_vcu_vp8_ctx_create(dev->vcu, dev->dma_dev);
		if (!dev->vp8_ctx)
			return -ENOMEM;
	}
	ret = mtk_vcu_vp8_ctx_parse(dev->vp8_ctx, in, in_len, ob->iova,
				    &info);
	if (ret) {
		dev_err(&dev->pdev->dev, "vp8 parse failed len=%u ret=%d\n",
			in_len, ret);
		return ret;
	}
	if (!dev->session_active) {
		bw = ALIGN(info.width, dev->align_w);
		bh = ALIGN(info.height, dev->align_h);
		need = PAGE_ALIGN((u32)((size_t)bw * bh * 3 / 2));
		dev->width = info.width;
		dev->height = info.height;
		dev->bit_depth = 8;
		dev->pic_size = need;
		ret = mtk_vcu_kensure_power(dev->vcu);
		if (ret)
			return ret;
		ret = vcu_pics_alloc(dev);
		if (ret)
			return ret;
		dev->session_active = true;
		dev->pic_idx = 0;
		dev->seq_no = 0;
	} else if (info.width != dev->width || info.height != dev->height) {
		dev_err(&dev->pdev->dev,
			"vp8 resolution change %ux%u -> %ux%u unsupported\n",
			dev->width, dev->height, info.width, info.height);
		return -EINVAL;
	}
	slot = dev->pic_idx % VCU_PIC_RING;
	pic = &dev->pics[slot];
	m2d_dcache_clean((unsigned long)pic->vaddr,
			 (unsigned long)pic->vaddr + pic->size);
	dma_sync_sgtable_for_device(dev->dma_dev, &pic->sgt,
				    DMA_BIDIRECTIONAL);
	ret = mtk_vcu_vp8_ctx_decode(dev->vp8_ctx, pic->iova, slot, &res);
	if (ret) {
		dev_err(&dev->pdev->dev, "vp8 decode failed %d\n", ret);
		return ret;
	}
	dma_sync_sgtable_for_cpu(dev->dma_dev, &pic->sgt, DMA_BIDIRECTIONAL);
	m2d_dcache_inval((unsigned long)pic->vaddr,
			 (unsigned long)pic->vaddr + pic->size);
	bw = ALIGN(dev->width, dev->align_w);
	bh = ALIGN(dev->height, dev->align_h);
	vcu_untile_nv12(pic->vaddr, bw, bh, dev->width, dev->height, dst);
	m2d_dcache_clean((unsigned long)dst,
			 (unsigned long)dst +
			 (size_t)dev->width * dev->height * 3 / 2);
	dev->pic_idx++;
	cb->vb.vb2_buf.timestamp = ob->vb.vb2_buf.timestamp;
	cb->poc = 0;
	cb->idr = res.key;
	cb->seq = dev->seq_no++;
	vb2_buffer_done(&ob->vb.vb2_buf, VB2_BUF_STATE_DONE);
	dev->frames_ok++;
	vcu_emit_buf(dev, cb);
	return 0;
}

static int vcu_process_vp9_job(struct vcu_dev *dev, struct vcu_buf *ob,
				struct vcu_buf *cb)
{
	const u8 *in = vb2_plane_vaddr(&ob->vb.vb2_buf, 0);
	u32 in_len = vb2_get_plane_payload(&ob->vb.vb2_buf, 0);
	struct vp9_pic_info info;
	struct vp9_frame_result res;
	struct vcu_picbuf *pic;
	u8 *dst;
	u32 bw, bh, need;
	int slot, ret;

	if (!in || !in_len)
		return -EINVAL;
	dst = vb2_plane_vaddr(&cb->vb.vb2_buf, 0);
	if (!dst)
		return -EINVAL;
	if (!dev->vp9_ctx) {
		dev->vp9_ctx = mtk_vcu_vp9_ctx_create(dev->vcu, dev->dma_dev);
		if (!dev->vp9_ctx)
			return -ENOMEM;
	}
	ret = mtk_vcu_vp9_ctx_parse(dev->vp9_ctx, in, in_len, &info);
	if (ret) {
		dev_err(&dev->pdev->dev, "vp9 parse failed len=%u ret=%d\n",
			in_len, ret);
		return ret;
	}
	if (!dev->session_active) {
		bw = ALIGN(info.width, dev->align_w);
		bh = ALIGN(info.height, dev->align_h);
		need = PAGE_ALIGN((u32)((size_t)bw * bh * 3 / 2));
		dev->width = info.width;
		dev->height = info.height;
		dev->bit_depth = 8;
		dev->pic_size = need;
		ret = mtk_vcu_kensure_power(dev->vcu);
		if (ret)
			return ret;
		ret = vcu_pics_alloc(dev);
		if (ret)
			return ret;
		dev->session_active = true;
		dev->pic_idx = 0;
		dev->seq_no = 0;
	} else if (info.width != dev->width || info.height != dev->height) {
		dev_err(&dev->pdev->dev,
			"vp9 resolution change %ux%u -> %ux%u unsupported\n",
			dev->width, dev->height, info.width, info.height);
		return -EINVAL;
	}
	slot = dev->pic_idx % VCU_PIC_RING;
	pic = &dev->pics[slot];
	m2d_dcache_clean((unsigned long)pic->vaddr,
			 (unsigned long)pic->vaddr + pic->size);
	dma_sync_sgtable_for_device(dev->dma_dev, &pic->sgt,
				    DMA_BIDIRECTIONAL);
	ret = mtk_vcu_vp9_ctx_decode(dev->vp9_ctx, pic->iova, slot, &res);
	if (ret) {
		dev_err(&dev->pdev->dev, "vp9 decode failed %d\n", ret);
		return ret;
	}
	dma_sync_sgtable_for_cpu(dev->dma_dev, &pic->sgt, DMA_BIDIRECTIONAL);
	m2d_dcache_inval((unsigned long)pic->vaddr,
			 (unsigned long)pic->vaddr + pic->size);
	bw = ALIGN(dev->width, dev->align_w);
	bh = ALIGN(dev->height, dev->align_h);
	vcu_untile_nv12(pic->vaddr, bw, bh, dev->width, dev->height, dst);
	m2d_dcache_clean((unsigned long)dst,
			 (unsigned long)dst +
			 (size_t)dev->width * dev->height * 3 / 2);
	dev->pic_idx++;
	cb->vb.vb2_buf.timestamp = ob->vb.vb2_buf.timestamp;
	cb->poc = 0;
	cb->idr = res.key;
	cb->seq = dev->seq_no++;
	vb2_buffer_done(&ob->vb.vb2_buf, VB2_BUF_STATE_DONE);
	dev->frames_ok++;
	vcu_emit_buf(dev, cb);
	return 0;
}

static void vcu_process_job(struct vcu_dev *dev)
{
	struct vcu_buf *ob = NULL, *cb = NULL, *b;
	unsigned long flags;
	bool have_out, have_cap;
	int ret;

	if (dev->halting)
		return;
	spin_lock_irqsave(&dev->qlock, flags);
	have_out = !list_empty(&dev->out_ready);
	have_cap = !list_empty(&dev->cap_ready);
	if (have_out && dev->out_streaming && dev->cap_streaming && !have_cap &&
	    dev->frame_count > 0 && dev->codec_id != 8) {
		spin_unlock_irqrestore(&dev->qlock, flags);
		b = vcu_take_min_poc(dev);
		if (b)
			vcu_emit_buf(dev, b);
		return;
	}
	if (have_out && have_cap) {
		ob = list_first_entry(&dev->out_ready, struct vcu_buf, node);
		cb = list_first_entry(&dev->cap_ready, struct vcu_buf, node);
		list_del_init(&ob->node);
		list_del_init(&cb->node);
	}
	spin_unlock_irqrestore(&dev->qlock, flags);

	if (ob && cb && dev->out_streaming && dev->cap_streaming) {
		if (dev->codec_id == 8) {
			ret = vcu_process_mpeg2_job(dev, ob, cb);
			if (ret) {
				dev_err(&dev->pdev->dev,
					"mpeg2 job failed %d\n", ret);
				dev->frames_err++;
				vb2_buffer_done(&ob->vb.vb2_buf,
						VB2_BUF_STATE_ERROR);
				vb2_buffer_done(&cb->vb.vb2_buf,
						VB2_BUF_STATE_ERROR);
			}
			return;
		}
		if (dev->codec_id == 6) {
			ret = vcu_process_mpeg4_job(dev, ob, cb);
			if (ret) {
				dev_err(&dev->pdev->dev,
					"mpeg4 job failed %d\n", ret);
				dev->frames_err++;
				vb2_buffer_done(&ob->vb.vb2_buf,
						VB2_BUF_STATE_ERROR);
				vb2_buffer_done(&cb->vb.vb2_buf,
						VB2_BUF_STATE_ERROR);
			}
			return;
		}
		if (dev->codec_id == 1) {
			ret = vcu_process_h264_job(dev, ob, cb);
			if (ret) {
				dev_err(&dev->pdev->dev,
					"h264 job failed %d\n", ret);
				dev->frames_err++;
				vb2_buffer_done(&ob->vb.vb2_buf,
						VB2_BUF_STATE_ERROR);
				vb2_buffer_done(&cb->vb.vb2_buf,
						VB2_BUF_STATE_ERROR);
			}
			return;
		}
		if (dev->codec_id == 2) {
			ret = vcu_process_hevc_job(dev, ob, cb);
			if (ret) {
				dev_err(&dev->pdev->dev,
					"hevc job failed %d\n", ret);
				dev->frames_err++;
				vb2_buffer_done(&ob->vb.vb2_buf,
						VB2_BUF_STATE_ERROR);
				vb2_buffer_done(&cb->vb.vb2_buf,
						VB2_BUF_STATE_ERROR);
			}
			return;
		}
		if (dev->codec_id == 4) {
			ret = vcu_process_vp8_job(dev, ob, cb);
			if (ret) {
				dev_err(&dev->pdev->dev,
					"vp8 job failed %d\n", ret);
				dev->frames_err++;
				vb2_buffer_done(&ob->vb.vb2_buf,
						VB2_BUF_STATE_ERROR);
				vb2_buffer_done(&cb->vb.vb2_buf,
						VB2_BUF_STATE_ERROR);
			}
			return;
		}
		if (dev->codec_id == 5) {
			ret = vcu_process_vp9_job(dev, ob, cb);
			if (ret) {
				dev_err(&dev->pdev->dev,
					"vp9 job failed %d\n", ret);
				dev->frames_err++;
				vb2_buffer_done(&ob->vb.vb2_buf,
						VB2_BUF_STATE_ERROR);
				vb2_buffer_done(&cb->vb.vb2_buf,
						VB2_BUF_STATE_ERROR);
			}
			return;
		}
	}

	/* Drain / EOS */
	if (dev->draining && !have_out && !dev->eos_sent) {
		vcu_flush_frames(dev);
		spin_lock_irqsave(&dev->qlock, flags);
		if (!list_empty(&dev->cap_ready)) {
			cb = list_first_entry(&dev->cap_ready,
					      struct vcu_buf, node);
			list_del_init(&cb->node);
		}
		spin_unlock_irqrestore(&dev->qlock, flags);
		if (cb) {
			cb->vb.flags |= V4L2_BUF_FLAG_LAST;
			cb->vb.sequence = dev->seq_no;
			vb2_set_plane_payload(&cb->vb.vb2_buf, 0, 0);
			vb2_buffer_done(&cb->vb.vb2_buf, VB2_BUF_STATE_DONE);
			dev->eos_sent = true;
		}
	}
}

static int vcu_worker(void *data)
{
	struct vcu_dev *dev = data;

	while (!kthread_should_stop()) {
		wait_event_interruptible(dev->wq,
			kthread_should_stop() || vcu_work_ready(dev));
		if (kthread_should_stop())
			break;
		if (!vcu_work_ready(dev))
			continue;
		mutex_lock(&dev->job_lock);
		if (!dev->halting)
			vcu_process_job(dev);
		mutex_unlock(&dev->job_lock);
	}
	return 0;
}

/* ------------------------------------------------------------------ */
/* vb2 queue ops                                                      */
/* ------------------------------------------------------------------ */
static int vcu_queue_setup(struct vb2_queue *q, unsigned int *num_buffers,
			   unsigned int *num_planes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct vcu_dev *dev = q->drv_priv;

	*num_planes = 1;
	if (q->type == V4L2_BUF_TYPE_VIDEO_OUTPUT) {
		if (!sizes[0])
			sizes[0] = dev->out_sizeimage;
		if (!*num_buffers)
			*num_buffers = 2;
	} else {
		if (!sizes[0])
			sizes[0] = dev->cap_sizeimage;
		if (!*num_buffers)
			*num_buffers = 2;
	}
	if (alloc_devs)
		alloc_devs[0] = dev->dma_dev;
	return 0;
}

static int vcu_buf_out_validate(struct vb2_buffer *vb)
{
	return 0;
}

static int vcu_buf_init(struct vb2_buffer *vb)
{
	struct vcu_dev *dev = vb->vb2_queue->drv_priv;
	struct vcu_buf *b = to_vcu_buf(vb);
	struct sg_table *sgt;
	u64 iova;

	sgt = vb2_dma_sg_plane_desc(vb, 0);
	if (!sgt)
		return -EINVAL;
	iova = sg_dma_address(sgt->sgl);
	b->iova = iova;
	b->size = vb2_plane_size(vb, 0);
	INIT_LIST_HEAD(&b->node);
	if (vb->index == 0)
		dev_info(&dev->pdev->dev, "vb2 %s buf0 iova=%#llx size=%u\n",
			 vb->vb2_queue->type == V4L2_BUF_TYPE_VIDEO_OUTPUT ? "out" : "cap",
			 iova, b->size);
	return 0;
}

static void vcu_buf_cleanup(struct vb2_buffer *vb)
{
	struct vcu_buf *b = to_vcu_buf(vb);

	b->iova = 0;
}

static int vcu_buf_prepare(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	unsigned long size = vb2_plane_size(vb, 0);

	if (vb->vb2_queue->type == V4L2_BUF_TYPE_VIDEO_OUTPUT) {
		if (vb2_get_plane_payload(vb, 0) > size)
			return -EINVAL;
		vbuf->field = V4L2_FIELD_NONE;
	} else {
		vb2_set_plane_payload(vb, 0, 0);
	}
	return 0;
}

static void vcu_buf_queue(struct vb2_buffer *vb)
{
	struct vcu_dev *dev = vb->vb2_queue->drv_priv;
	struct vcu_buf *b = to_vcu_buf(vb);
	unsigned long flags;

	spin_lock_irqsave(&dev->qlock, flags);
	if (!b->node.next || !b->node.prev)
		INIT_LIST_HEAD(&b->node);
	if (vb->vb2_queue->type == V4L2_BUF_TYPE_VIDEO_OUTPUT)
		list_add_tail(&b->node, &dev->out_ready);
	else
		list_add_tail(&b->node, &dev->cap_ready);
	spin_unlock_irqrestore(&dev->qlock, flags);
	wake_up_all(&dev->wq);
}

static int vcu_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct vcu_dev *dev = q->drv_priv;

	if (q->type == V4L2_BUF_TYPE_VIDEO_OUTPUT)
		dev->out_streaming = true;
	else
		dev->cap_streaming = true;
	wake_up_all(&dev->wq);
	return 0;
}

static void vcu_stop_streaming(struct vb2_queue *q)
{
	struct vcu_dev *dev = q->drv_priv;
	struct vcu_buf *b, *tmp;
	unsigned long flags;
	LIST_HEAD(dead);

	dev->halting = true;
	wake_up_all(&dev->wq);
	mutex_lock(&dev->job_lock);
	if (q->type == V4L2_BUF_TYPE_VIDEO_OUTPUT)
		dev->out_streaming = false;
	else
		dev->cap_streaming = false;
	spin_lock_irqsave(&dev->qlock, flags);
	list_splice_init(&dev->out_ready, &dead);
	list_splice_init(&dev->cap_ready, &dead);
	list_splice_init(&dev->frames, &dead);
	dev->frame_count = 0;
	spin_unlock_irqrestore(&dev->qlock, flags);
	list_for_each_entry_safe(b, tmp, &dead, node) {
		list_del_init(&b->node);
		vb2_buffer_done(&b->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	}
	if (dev->codec_id != 6)
		vcu_pics_free(dev);
	if (dev->mpeg2)
		mtk_vcu_mpeg2_ctx_reset(dev->mpeg2);
	if (dev->mpeg4) {
		mtk_vcu_mpeg4_ctx_reset(dev->mpeg4);
		if (dev->codec_id != 6)
			vcu_pic_free(dev, &dev->mpeg4_work);
		dev->mpeg4_has_tinc = false;
		dev->mpeg4_tinc = 0;
		dev->mpeg4_resync_disable = 0;
	}
	if (dev->h264_ctx)
		mtk_vcu_h264_ctx_reset(dev->h264_ctx);
	if (dev->hevc_ctx)
		mtk_vcu_hevc_ctx_reset(dev->hevc_ctx);
	if (dev->vp8_ctx)
		mtk_vcu_vp8_ctx_reset(dev->vp8_ctx);
	if (dev->vp9_ctx)
		mtk_vcu_vp9_ctx_reset(dev->vp9_ctx);
	dev->session_active = false;
	dev->mpeg2_prev_anchor = -1;
	dev->mpeg2_last_anchor = -1;
	dev->mpeg2_slot_cursor = 0;
	dev->bit_depth = 8;
	vcu_update_capsize(dev);
	dev->draining = false;
	dev->eos_sent = false;
	dev->halting = false;
	mutex_unlock(&dev->job_lock);
	wake_up_all(&dev->wq);
}

static const struct vb2_ops vcu_vb2_ops = {
	.queue_setup		= vcu_queue_setup,
	.buf_out_validate	= vcu_buf_out_validate,
	.buf_init		= vcu_buf_init,
	.buf_prepare		= vcu_buf_prepare,
	.buf_cleanup		= vcu_buf_cleanup,
	.buf_queue		= vcu_buf_queue,
	.start_streaming	= vcu_start_streaming,
	.stop_streaming		= vcu_stop_streaming,
};

/* ------------------------------------------------------------------ */
/* V4L2 format / ioctl plumbing                                       */
/* ------------------------------------------------------------------ */
static void vcu_update_capsize(struct vcu_dev *dev)
{
	u32 bw = ALIGN(dev->width, dev->align_w);
	u32 bh = ALIGN(dev->height, dev->align_h);
	size_t sz;

	if (dev->cap_pixfmt == V4L2_PIX_FMT_P010)
		sz = (size_t)dev->width * dev->height * 3;
	else
		sz = (size_t)bw * bh * 3 / 2;
	dev->cap_sizeimage = PAGE_ALIGN((u32)sz);
	sz = dev->bit_depth > 8 ?
		(size_t)bw * bh * 3 * 10 / 16 :
		(size_t)bw * bh * 3 / 2;
	dev->pic_size = PAGE_ALIGN((u32)sz);
	dev->out_sizeimage = VCU_OUT_BUF_SIZE;
}

static struct vcu_dev *vcu_from_file(struct file *file)
{
	struct vcu_ctx *ctx = container_of(file->private_data,
					   struct vcu_ctx, fh);

	return ctx->dev;
}

static struct vb2_queue *vcu_queue_by_type(struct vcu_dev *dev, u32 type)
{
	if (type == V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return &dev->out_q;
	if (type == V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return &dev->cap_q;
	return NULL;
}

static int vcu_open(struct file *file)
{
	struct video_device *vdev = video_devdata(file);
	struct vcu_dev *dev = video_get_drvdata(vdev);
	struct vcu_ctx *ctx;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	mutex_lock(&dev->lock);
	if (dev->opened) {
		mutex_unlock(&dev->lock);
		kfree(ctx);
		return -EBUSY;
	}
	dev->opened = true;
	dev->halting = false;
	/* This driver keeps vb2 queues allocated across open/close.  If a
	 * client dies without STREAMOFF, vb2_queue_release() cancels the
	 * queues but does not clear last_buffer_dequeued.  A stale capture
	 * last_buffer_dequeued makes poll() return POLLIN forever and DQBUF
	 * fail with -EPIPE in the next session.
	 */
	dev->draining = false;
	dev->eos_sent = false;
	dev->out_q.last_buffer_dequeued = false;
	dev->cap_q.last_buffer_dequeued = false;
	mutex_unlock(&dev->lock);
	ctx->dev = dev;
	v4l2_fh_init(&ctx->fh, vdev);
	file->private_data = &ctx->fh;
	v4l2_fh_add(&ctx->fh, file);
	return 0;
}

static int vcu_release(struct file *file)
{
	struct v4l2_fh *fh = file->private_data;
	struct vcu_ctx *ctx = container_of(fh, struct vcu_ctx, fh);
	struct vcu_dev *dev = ctx->dev;

	mutex_lock(&dev->lock);
	vb2_queue_release(&dev->out_q);
	vb2_queue_release(&dev->cap_q);
	mutex_unlock(&dev->lock);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	mutex_lock(&dev->lock);
	dev->opened = false;
	mutex_unlock(&dev->lock);
	kfree(ctx);
	return 0;
}

static __poll_t vcu_poll(struct file *file, poll_table *wait)
{
	struct v4l2_fh *fh = file->private_data;
	struct vcu_dev *dev = container_of(fh, struct vcu_ctx, fh)->dev;
	struct vb2_queue *src_q = &dev->out_q;
	struct vb2_queue *dst_q = &dev->cap_q;
	__poll_t rc = 0;
	unsigned long flags;
	__poll_t req = poll_requested_events(wait);

	poll_wait(file, &src_q->done_wq, wait);
	poll_wait(file, &dst_q->done_wq, wait);
	poll_wait(file, &fh->wait, wait);
	if (!(req & (EPOLLOUT | EPOLLWRNORM | EPOLLIN | EPOLLRDNORM)))
		return 0;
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
	if (v4l2_event_pending(fh))
		rc |= EPOLLPRI;
	return rc;
}

static int vcu_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct v4l2_fh *fh = file->private_data;
	struct vcu_dev *dev = container_of(fh, struct vcu_ctx, fh)->dev;
	unsigned long off = vma->vm_pgoff << PAGE_SHIFT;

	if (off >= VCU_DST_OFF_BASE) {
		vma->vm_pgoff -= (VCU_DST_OFF_BASE >> PAGE_SHIFT);
		return vb2_mmap(&dev->cap_q, vma);
	}
	return vb2_mmap(&dev->out_q, vma);
}

static const struct v4l2_file_operations vcu_fops = {
	.owner		= THIS_MODULE,
	.open		= vcu_open,
	.release	= vcu_release,
	.poll		= vcu_poll,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= vcu_mmap,
};

static int vcu_querycap(struct file *file, void *priv,
			struct v4l2_capability *cap)
{
	strscpy(cap->driver, "mtk_vcu_v4l2", sizeof(cap->driver));
	strscpy(cap->card, "MT6789 VCU VDEC", sizeof(cap->card));
	return 0;
}

static int vcu_enum_fmt_out(struct file *file, void *priv,
			    struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(vcu_codecs))
		return -EINVAL;
	f->pixelformat = vcu_codecs[f->index].pixfmt;
	strscpy(f->description, vcu_codecs[f->index].name,
		sizeof(f->description));
	return 0;
}

static int vcu_enum_fmt_cap(struct file *file, void *priv,
			    struct v4l2_fmtdesc *f)
{
	if (f->index == 0) {
		f->pixelformat = V4L2_PIX_FMT_NV12;
		strscpy(f->description, "NV12", sizeof(f->description));
		return 0;
	}
	if (f->index == 1) {
		f->pixelformat = V4L2_PIX_FMT_P010;
		strscpy(f->description, "P010", sizeof(f->description));
		return 0;
	}
	return -EINVAL;
}

static int vcu_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vcu_dev *dev = vcu_from_file(file);

	f->fmt.pix.field = V4L2_FIELD_NONE;
	if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT) {
		const struct vcu_codec *c = vcu_codec_by_fmt(f->fmt.pix.pixelformat);

		if (!c) {
			c = vcu_codec_by_fmt(dev->out_pixfmt);
			f->fmt.pix.pixelformat = c->pixfmt;
		}
		f->fmt.pix.width = clamp_t(u32, f->fmt.pix.width, 64, 4096);
		f->fmt.pix.height = clamp_t(u32, f->fmt.pix.height, 64, 4096);
		f->fmt.pix.width = ALIGN(f->fmt.pix.width, 2);
		f->fmt.pix.height = ALIGN(f->fmt.pix.height, 2);
		f->fmt.pix.bytesperline = 0;
		f->fmt.pix.sizeimage = VCU_OUT_BUF_SIZE;
		f->fmt.pix.colorspace = V4L2_COLORSPACE_REC709;
	} else {
		u32 w, h, bw, bh;
		u32 pixfmt = f->fmt.pix.pixelformat == V4L2_PIX_FMT_P010 ?
			     V4L2_PIX_FMT_P010 : V4L2_PIX_FMT_NV12;

		f->fmt.pix.pixelformat = pixfmt;
		if (dev->width && dev->height) {
			w = dev->width;
			h = dev->height;
		} else {
			w = clamp_t(u32, f->fmt.pix.width, 64, 4096);
			h = clamp_t(u32, f->fmt.pix.height, 64, 4096);
		}
		bw = ALIGN(w, dev->align_w);
		bh = ALIGN(h, dev->align_h);
		f->fmt.pix.width = w;
		f->fmt.pix.height = h;
		f->fmt.pix.colorspace = V4L2_COLORSPACE_REC709;
		if (pixfmt == V4L2_PIX_FMT_P010) {
			f->fmt.pix.bytesperline = w * 2;
			f->fmt.pix.sizeimage =
				PAGE_ALIGN((u32)((size_t)w * h * 3));
		} else {
			f->fmt.pix.bytesperline = w;
			f->fmt.pix.sizeimage =
				PAGE_ALIGN((u32)((size_t)bw * bh * 3 / 2));
		}
	}
	return 0;
}

static int vcu_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vcu_dev *dev = vcu_from_file(file);
	struct v4l2_pix_format *p = &f->fmt.pix;

	p->field = V4L2_FIELD_NONE;
	p->colorspace = V4L2_COLORSPACE_REC709;
	if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT) {
		p->width = dev->width;
		p->height = dev->height;
		p->pixelformat = dev->out_pixfmt;
		p->bytesperline = 0;
		p->sizeimage = dev->out_sizeimage;
	} else {
		p->width = dev->width;
		p->height = dev->height;
		p->pixelformat = dev->cap_pixfmt;
		p->bytesperline = dev->cap_pixfmt == V4L2_PIX_FMT_P010 ?
				  dev->width * 2 : dev->width;
		p->sizeimage = dev->cap_sizeimage;
	}
	return 0;
}

static int vcu_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vcu_ctx *ctx = container_of(file->private_data,
					   struct vcu_ctx, fh);
	struct vcu_dev *dev = ctx->dev;
	struct v4l2_pix_format *p = &f->fmt.pix;
	int ret;

	if (vb2_is_busy(&dev->out_q) || vb2_is_busy(&dev->cap_q))
		return -EBUSY;
	ret = vcu_try_fmt(file, priv, f);
	if (ret)
		return ret;
	if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT) {
		const struct vcu_codec *c = vcu_codec_by_fmt(p->pixelformat);

		if (dev->out_pixfmt != p->pixelformat ||
		    dev->width != p->width || dev->height != p->height) {
			vcu_pics_free(dev);
			if (dev->mpeg4_work.vaddr)
				vcu_pic_free(dev, &dev->mpeg4_work);
			if (dev->mpeg4_inbuf.vaddr)
				vcu_pic_free(dev, &dev->mpeg4_inbuf);
			if (dev->mpeg4)
				mtk_vcu_mpeg4_ctx_reset(dev->mpeg4);
		}
		dev->out_pixfmt = p->pixelformat;
		dev->codec_id = c->codec_id;
		dev->align_w = c->align_w;
		dev->align_h = c->align_h;
		dev->width = p->width;
		dev->height = p->height;
		dev->bit_depth = 8;
					vcu_update_capsize(dev);
		p->sizeimage = dev->out_sizeimage;
	} else {
		u32 pixfmt = p->pixelformat == V4L2_PIX_FMT_P010 ?
			     V4L2_PIX_FMT_P010 : V4L2_PIX_FMT_NV12;

		dev->cap_pixfmt = pixfmt;
		p->pixelformat = pixfmt;
		p->width = dev->width;
		p->height = dev->height;
		vcu_update_capsize(dev);
		p->bytesperline = pixfmt == V4L2_PIX_FMT_P010 ?
				  dev->width * 2 : dev->width;
		p->sizeimage = dev->cap_sizeimage;
	}
	return 0;
}

static int vcu_qbuf(struct file *file, void *priv, struct v4l2_buffer *b)
{
	struct vcu_dev *dev = vcu_from_file(file);
	struct video_device *vdev = video_devdata(file);
	struct vb2_queue *q = vcu_queue_by_type(dev, b->type);

	if (!q)
		return -EINVAL;
	return vb2_qbuf(q, vdev->v4l2_dev->mdev, b);
}

static int vcu_dqbuf(struct file *file, void *priv, struct v4l2_buffer *b)
{
	struct vcu_dev *dev = vcu_from_file(file);
	struct vb2_queue *q = vcu_queue_by_type(dev, b->type);
	int ret;

	if (!q)
		return -EINVAL;
	ret = vb2_dqbuf(q, b, file->f_flags & O_NONBLOCK);
	if (!ret && b->type == V4L2_BUF_TYPE_VIDEO_CAPTURE &&
	    b->memory == V4L2_MEMORY_MMAP)
		b->m.offset += VCU_DST_OFF_BASE;
	return ret;
}

static int vcu_querybuf(struct file *file, void *priv, struct v4l2_buffer *b)
{
	struct vcu_dev *dev = vcu_from_file(file);
	struct vb2_queue *q = vcu_queue_by_type(dev, b->type);
	int ret;

	if (!q)
		return -EINVAL;
	ret = vb2_querybuf(q, b);
	if (!ret && b->type == V4L2_BUF_TYPE_VIDEO_CAPTURE &&
	    b->memory == V4L2_MEMORY_MMAP)
		b->m.offset += VCU_DST_OFF_BASE;
	return ret;
}

static int vcu_reqbufs(struct file *file, void *priv,
		       struct v4l2_requestbuffers *p)
{
	struct vcu_dev *dev = vcu_from_file(file);
	struct vb2_queue *q = vcu_queue_by_type(dev, p->type);
	int ret;

	if (!q)
		return -EINVAL;
	ret = vb2_reqbufs(q, p);
	if (!ret)
		q->owner = p->count ? file->private_data : NULL;
	return ret;
}

static int vcu_create_bufs(struct file *file, void *priv,
			   struct v4l2_create_buffers *p)
{
	struct vcu_dev *dev = vcu_from_file(file);
	struct vb2_queue *q = vcu_queue_by_type(dev, p->format.type);
	int ret;

	if (!q)
		return -EINVAL;
	ret = vb2_create_bufs(q, p);
	if (!ret)
		q->owner = file->private_data;
	return ret;
}

static int vcu_prepare_buf(struct file *file, void *priv,
			   struct v4l2_buffer *b)
{
	struct vcu_dev *dev = vcu_from_file(file);
	struct video_device *vdev = video_devdata(file);
	struct vb2_queue *q = vcu_queue_by_type(dev, b->type);

	if (!q)
		return -EINVAL;
	return vb2_prepare_buf(q, vdev->v4l2_dev->mdev, b);
}

static int vcu_expbuf(struct file *file, void *priv,
		      struct v4l2_exportbuffer *p)
{
	struct vcu_dev *dev = vcu_from_file(file);
	struct vb2_queue *q = vcu_queue_by_type(dev, p->type);

	if (!q)
		return -EINVAL;
	return vb2_expbuf(q, p);
}

static int vcu_streamon(struct file *file, void *priv, enum v4l2_buf_type i)
{
	struct vcu_dev *dev = vcu_from_file(file);
	struct vb2_queue *q = vcu_queue_by_type(dev, i);

	if (!q)
		return -EINVAL;
	return vb2_streamon(q, i);
}

static int vcu_streamoff(struct file *file, void *priv, enum v4l2_buf_type i)
{
	struct vcu_dev *dev = vcu_from_file(file);
	struct vb2_queue *q = vcu_queue_by_type(dev, i);

	if (!q)
		return -EINVAL;
	return vb2_streamoff(q, i);
}

static int vcu_decoder_cmd(struct file *file, void *priv,
			   struct v4l2_decoder_cmd *cmd)
{
	struct vcu_dev *dev = vcu_from_file(file);

	switch (cmd->cmd) {
	case V4L2_DEC_CMD_STOP:
		mutex_lock(&dev->job_lock);
		dev->draining = true;
		dev->eos_sent = false;
		mutex_unlock(&dev->job_lock);
		wake_up_all(&dev->wq);
		return 0;
	case V4L2_DEC_CMD_START:
	case V4L2_DEC_CMD_PAUSE:
	case V4L2_DEC_CMD_RESUME:
		return 0;
	default:
		return -EINVAL;
	}
}

static int vcu_try_decoder_cmd(struct file *file, void *priv,
			       struct v4l2_decoder_cmd *cmd)
{
	switch (cmd->cmd) {
	case V4L2_DEC_CMD_STOP:
	case V4L2_DEC_CMD_START:
	case V4L2_DEC_CMD_PAUSE:
	case V4L2_DEC_CMD_RESUME:
		return 0;
	default:
		return -EINVAL;
	}
}

static int vcu_g_selection(struct file *file, void *priv,
			   struct v4l2_selection *s)
{
	struct vcu_dev *dev = vcu_from_file(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE &&
	    s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;
	s->r.left = 0;
	s->r.top = 0;
	s->r.width = dev->width;
	s->r.height = dev->height;
	return 0;
}

static int vcu_s_selection(struct file *file, void *priv,
			   struct v4l2_selection *s)
{
	struct vcu_dev *dev = vcu_from_file(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE &&
	    s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;
	s->r.left = 0;
	s->r.top = 0;
	s->r.width = dev->width;
	s->r.height = dev->height;
	return 0;
}

static int vcu_subscribe_event(struct v4l2_fh *fh,
			       const struct v4l2_event_subscription *sub)
{
	return v4l2_event_subscribe(fh, sub, 2, NULL);
}

static int vcu_unsubscribe_event(struct v4l2_fh *fh,
				 const struct v4l2_event_subscription *sub)
{
	return v4l2_event_unsubscribe(fh, sub);
}

static const struct v4l2_ioctl_ops vcu_ioctl_ops = {
	.vidioc_querycap		= vcu_querycap,
	.vidioc_enum_fmt_vid_out	= vcu_enum_fmt_out,
	.vidioc_enum_fmt_vid_cap	= vcu_enum_fmt_cap,
	.vidioc_g_fmt_vid_out		= vcu_g_fmt,
	.vidioc_g_fmt_vid_cap		= vcu_g_fmt,
	.vidioc_try_fmt_vid_out		= vcu_try_fmt,
	.vidioc_try_fmt_vid_cap		= vcu_try_fmt,
	.vidioc_s_fmt_vid_out		= vcu_s_fmt,
	.vidioc_s_fmt_vid_cap		= vcu_s_fmt,
	.vidioc_reqbufs			= vcu_reqbufs,
	.vidioc_create_bufs		= vcu_create_bufs,
	.vidioc_querybuf		= vcu_querybuf,
	.vidioc_qbuf			= vcu_qbuf,
	.vidioc_expbuf			= vcu_expbuf,
	.vidioc_dqbuf			= vcu_dqbuf,
	.vidioc_prepare_buf		= vcu_prepare_buf,
	.vidioc_streamon		= vcu_streamon,
	.vidioc_streamoff		= vcu_streamoff,
	.vidioc_try_decoder_cmd		= vcu_try_decoder_cmd,
	.vidioc_decoder_cmd		= vcu_decoder_cmd,
	.vidioc_g_selection		= vcu_g_selection,
	.vidioc_s_selection		= vcu_s_selection,
	.vidioc_subscribe_event		= vcu_subscribe_event,
	.vidioc_unsubscribe_event	= vcu_unsubscribe_event,
};

static void vcu_vdev_release(struct video_device *vdev)
{
}

static int vcu_register_vdev(struct vcu_dev *dev, bool capture)
{
	struct video_device *vdev;
	int ret;

	vdev = video_device_alloc();
	if (!vdev)
		return -ENOMEM;
	strscpy(vdev->name, capture ? "vcu-v4l2-cap" : "vcu-v4l2-out",
		sizeof(vdev->name));
	vdev->v4l2_dev = &dev->v4l2_dev;
	vdev->fops = &vcu_fops;
	vdev->ioctl_ops = &vcu_ioctl_ops;
	vdev->release = vcu_vdev_release;
	vdev->lock = &dev->lock;
	vdev->vfl_dir = VFL_DIR_M2M;
	vdev->device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING |
		(capture ? V4L2_CAP_VIDEO_CAPTURE : V4L2_CAP_VIDEO_OUTPUT);
	video_set_drvdata(vdev, dev);
	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret) {
		video_device_release(vdev);
		return ret;
	}
	if (capture)
		dev->vdev_cap = vdev;
	else
		dev->vdev_out = vdev;
	return 0;
}

static int vcu_init_queue(struct vcu_dev *dev, struct vb2_queue *q,
			  enum v4l2_buf_type type, const char *name)
{
	memset(q, 0, sizeof(*q));
	q->type = type;
	q->io_modes = VB2_MMAP;
	q->drv_priv = dev;
	q->ops = &vcu_vb2_ops;
	q->mem_ops = &vb2_dma_sg_memops;
	q->buf_struct_size = sizeof(struct vcu_buf);
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	q->lock = &dev->lock;
	q->dev = dev->dma_dev;
	q->gfp_flags = __GFP_DMA32;
	strscpy(q->name, name, sizeof(q->name));
	return vb2_queue_init(q);
}

static int vcu_v4l2_probe(struct platform_device *pdev)
{
	struct vcu_dev *dev;
	struct device_node *np;
	struct platform_device *vdma;
	const struct vcu_codec *c0 = &vcu_codecs[0];
	int ret;

	dev = devm_kzalloc(&pdev->dev, sizeof(*dev), GFP_KERNEL);
	if (!dev)
		return -ENOMEM;
	dev->pdev = pdev;
	dev->vcu = mtk_vcu_kget();
	if (!dev->vcu) {
		dev_err(&pdev->dev, "mtk_vcu not loaded\n");
		return -EPROBE_DEFER;
	}
	mutex_init(&dev->lock);
	mutex_init(&dev->job_lock);
	spin_lock_init(&dev->qlock);
	init_waitqueue_head(&dev->wq);
	INIT_LIST_HEAD(&dev->out_ready);
	INIT_LIST_HEAD(&dev->cap_ready);
	INIT_LIST_HEAD(&dev->frames);
	dev->out_pixfmt = c0->pixfmt;
	dev->cap_pixfmt = V4L2_PIX_FMT_NV12;
	dev->width = VCU_DEFAULT_WIDTH;
	dev->height = VCU_DEFAULT_HEIGHT;
	dev->codec_id = c0->codec_id;
	dev->align_w = c0->align_w;
	dev->align_h = c0->align_h;
	dev->out_sizeimage = VCU_OUT_BUF_SIZE;
	dev->bit_depth = 8;
	dev->mpeg2_prev_anchor = -1;
	dev->mpeg2_last_anchor = -1;
	vcu_update_capsize(dev);
	platform_set_drvdata(pdev, dev);

	dev->dma_dev = &pdev->dev;
	np = of_find_compatible_node(NULL, NULL, "x676b,vcu-dma");
	if (np) {
		vdma = of_find_device_by_node(np);
		of_node_put(np);
		if (vdma)
			dev->dma_dev = &vdma->dev;
	}

	ret = v4l2_device_register(&pdev->dev, &dev->v4l2_dev);
	if (ret)
		return ret;
	ret = vcu_init_queue(dev, &dev->out_q, V4L2_BUF_TYPE_VIDEO_OUTPUT,
			     "vcu-v4l2-out");
	if (ret)
		goto err_v4l2;
	ret = vcu_init_queue(dev, &dev->cap_q, V4L2_BUF_TYPE_VIDEO_CAPTURE,
			     "vcu-v4l2-cap");
	if (ret)
		goto err_outq;
	ret = vcu_register_vdev(dev, false);
	if (ret)
		goto err_capq;
	ret = vcu_register_vdev(dev, true);
	if (ret)
		goto err_out;
	dev->worker = kthread_run(vcu_worker, dev, "mtk_vcu_v4l2");
	if (IS_ERR(dev->worker)) {
		ret = PTR_ERR(dev->worker);
		dev->worker = NULL;
		goto err_cap;
	}
	dev_info(&pdev->dev,
		 "mtk_vcu_v4l2 ready: %s / %s, codec_id=%u, dma_dev=%s\n",
		 dev->vdev_out->name, dev->vdev_cap->name, dev->codec_id,
		 dev_name(dev->dma_dev));
	return 0;

err_cap:
	video_unregister_device(dev->vdev_cap);
	video_device_release(dev->vdev_cap);
err_out:
	video_unregister_device(dev->vdev_out);
	video_device_release(dev->vdev_out);
err_capq:
	vb2_queue_release(&dev->cap_q);
err_outq:
	vb2_queue_release(&dev->out_q);
err_v4l2:
	v4l2_device_unregister(&dev->v4l2_dev);
	return ret;
}

static void vcu_v4l2_remove(struct platform_device *pdev)
{
	struct vcu_dev *dev = platform_get_drvdata(pdev);

	if (dev->worker)
		kthread_stop(dev->worker);
	video_unregister_device(dev->vdev_cap);
	video_device_release(dev->vdev_cap);
	video_unregister_device(dev->vdev_out);
	video_device_release(dev->vdev_out);
	vb2_queue_release(&dev->out_q);
	vb2_queue_release(&dev->cap_q);
	vcu_pics_free(dev);
	if (dev->mpeg2_inbuf.vaddr)
		vcu_pic_free(dev, &dev->mpeg2_inbuf);
	mtk_vcu_mpeg2_ctx_destroy(dev->mpeg2);
	dev->mpeg2 = NULL;
	if (dev->mpeg4_work.vaddr)
		vcu_pic_free(dev, &dev->mpeg4_work);
	if (dev->mpeg4_inbuf.vaddr)
		vcu_pic_free(dev, &dev->mpeg4_inbuf);
	mtk_vcu_mpeg4_ctx_destroy(dev->mpeg4);
	dev->mpeg4 = NULL;
	mtk_vcu_h264_ctx_destroy(dev->h264_ctx);
	dev->h264_ctx = NULL;
	mtk_vcu_hevc_ctx_destroy(dev->hevc_ctx);
	dev->hevc_ctx = NULL;
	mtk_vcu_vp8_ctx_destroy(dev->vp8_ctx);
	dev->vp8_ctx = NULL;
	mtk_vcu_vp9_ctx_destroy(dev->vp9_ctx);
	dev->vp9_ctx = NULL;
	v4l2_device_unregister(&dev->v4l2_dev);
}

static const struct of_device_id vcu_v4l2_of_match[] = {
	{ .compatible = "mediatek,mt6789-vcu-v4l2" },
	{ }
};
MODULE_DEVICE_TABLE(of, vcu_v4l2_of_match);

static struct platform_driver vcu_v4l2_driver = {
	.probe	= vcu_v4l2_probe,
	.remove	= vcu_v4l2_remove,
	.driver	= {
		.name		= "mtk-vcu-v4l2",
		.of_match_table	= vcu_v4l2_of_match,
	},
};

static struct platform_device *vcu_v4l2_pdev;

static int __init vcu_v4l2_init(void)
{
	int ret = platform_driver_register(&vcu_v4l2_driver);

	if (ret)
		return ret;
	vcu_v4l2_pdev = platform_device_alloc("mtk-vcu-v4l2", -1);
	if (!vcu_v4l2_pdev) {
		platform_driver_unregister(&vcu_v4l2_driver);
		return -ENOMEM;
	}
	ret = platform_device_add(vcu_v4l2_pdev);
	if (ret) {
		platform_device_put(vcu_v4l2_pdev);
		platform_driver_unregister(&vcu_v4l2_driver);
		return ret;
	}
	return 0;
}

static void __exit vcu_v4l2_exit(void)
{
	platform_device_unregister(vcu_v4l2_pdev);
	platform_driver_unregister(&vcu_v4l2_driver);
}

module_init(vcu_v4l2_init);
module_exit(vcu_v4l2_exit);

MODULE_DESCRIPTION("MT6789 VCU/VDEC V4L2 M2M frontend");
MODULE_LICENSE("GPL");
