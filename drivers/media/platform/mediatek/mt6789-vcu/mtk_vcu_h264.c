// SPDX-License-Identifier: GPL-2.0-only
/*
 * mtk_vcu_h264 - direct in-kernel H.264 decoder for the MT6789 VDEC.
 *
 * The register sequence was reconstructed from the vendor
 * libvcodecdrv_v3a H.264 HAL and verified against MMIO traces captured
 * with the original v3avpud stack (docs/vcodec/H264_DIRECT_REGS.md).
 * SPS/PPS are parsed in software; the slice header and ref-list
 * modification / prediction-weight tables are parsed by the hardware
 * VLD bitstream parser, exactly as the vendor HAL does.  The decoder
 * keeps its own DPB, programs the P/B reference tables and drives
 * DecStart directly through the VDEC register window.
 */
#include <linux/dma-mapping.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>
#include <linux/string.h>
#include <asm/barrier.h>

#include "mtk_vcu_kapi.h"
#include "mtk_vcu_h264.h"

#define H264_VDEC_BASE		0x16020000UL
#define H264_VDEC_SIZE		0x10000UL

/* register window offsets relative to 0x16020000 */
#define H264_BLK_VLD		0x0000
#define H264_BLK_VLDTOP		0x0800
#define H264_BLK_MC		0x1000
#define H264_BLK_AVCVLD		0x2000
#define H264_BLK_AVCMV		0x3000
#define H264_BLK_PP		0x4000
#define H264_BLK_MISC		0x5000	/* MISC and CRC wrapper share this */
#define H264_BLK_SYS		0xf000
#define H264_BLK_UFO		0xf800

#define H264_BS_SIZE		0x501000UL
#define H264_WORK_COUNT		20
#define H264_DPB_MAX		32
#define H264_LIST_MAX		16

struct h264_buf {
	struct sg_table sgt;
	struct page **pages;
	int npages;
	dma_addr_t iova;
	void *vaddr;
	u32 size;
};

struct h264_sps {
	bool valid;
	u32 profile_idc;
	u32 level_idc;
	u32 sps_id;
	u32 chroma_format_idc;
	u32 separate_colour_plane_flag;
	u32 bit_depth_luma_minus8;
	u32 bit_depth_chroma_minus8;
	u32 log2_max_frame_num_minus4;
	u32 max_frame_num;
	u32 pic_order_cnt_type;
	u32 log2_max_pic_order_cnt_lsb_minus4;
	u32 max_poc_lsb;
	u32 delta_pic_order_always_zero_flag;
	s32 offset_for_non_ref_pic;
	s32 offset_for_top_to_bottom_field;
	u32 num_ref_frames_in_pic_order_cnt_cycle;
	s32 offset_for_ref_frame[256];
	u32 max_num_ref_frames;
	u32 gaps_in_frame_num_value_allowed_flag;
	u32 pic_width_in_mbs_minus1;
	u32 pic_height_in_map_units_minus1;
	u32 frame_mbs_only_flag;
	u32 mb_adaptive_frame_field_flag;
	u32 direct_8x8_inference_flag;
	u32 frame_cropping_flag;
	u32 crop_left, crop_right, crop_top, crop_bottom;
	u32 width_mbs, height_map_units;
	u32 coded_width, coded_height;
	u32 display_width, display_height;
};

struct h264_pps {
	bool valid;
	u32 pps_id;
	u32 sps_id;
	u32 entropy_coding_mode_flag;
	u32 bottom_field_pic_order_in_frame_present_flag;
	u32 num_slice_groups_minus1;
	u32 num_ref_idx_l0_default_active_minus1;
	u32 num_ref_idx_l1_default_active_minus1;
	u32 weighted_pred_flag;
	u32 weighted_bipred_idc;
	s32 pic_init_qp_minus26;
	s32 pic_init_qs_minus26;
	s32 chroma_qp_index_offset;
	u32 deblocking_filter_control_present_flag;
	u32 constrained_intra_pred_flag;
	u32 redundant_pic_cnt_present_flag;
	u32 transform_8x8_mode_flag;
	u32 pic_scaling_matrix_present_flag;
	s32 second_chroma_qp_index_offset;
};

struct h264_dpb_entry {
	bool used;
	bool long_term;
	u32 frame_num;
	int poc;
	u64 y_iova;
	u64 uv_iova;
	u64 work_iova;
};

struct h264_mmco {
	u32 op;
	u32 a;
	u32 b;
};

struct h264_slice_hdr {
	u32 first_mb_in_slice;
	u32 slice_type;		/* raw value 0..9 */
	u32 pps_id;
	u32 frame_num;
	u32 field_pic_flag;
	u32 bottom_field_flag;
	u32 idr_pic_id;
	u32 poc_lsb;
	s32 delta_poc_bottom;
	s32 delta_poc[2];
	u32 redundant_pic_cnt;
	u32 direct_spatial_mv_pred_flag;
	u32 num_ref_idx_active_override_flag;
	u32 num_ref_idx_l0_active_minus1;
	u32 num_ref_idx_l1_active_minus1;
	u32 cabac_init_idc;
	s32 slice_qp_delta;
	u32 disable_deblocking_filter_idc;
	s32 slice_alpha_c0_offset_div2;
	s32 slice_beta_offset_div2;
	u32 nal_ref_idc;
	u32 no_output_of_prior_pics_flag;
	u32 long_term_reference_flag;
	u32 adaptive_ref_pic_marking_mode_flag;
	struct h264_mmco mmco[32];
	int nmmco;
	u32 sp_for_switch_flag;
	s32 slice_qs_delta;
	u32 slice_group_change_cycle;
	int poc;
	int poc_msb;
	bool is_idr;
	bool nal_ref;
};

struct mtk_vcu_h264_ctx {
	struct mtk_vcu *vcu;
	struct device *dma_dev;
	void __iomem *regs;
	struct mutex lock;

	struct h264_sps sps[32];
	struct h264_pps pps[256];

	struct h264_dpb_entry dpb[H264_DPB_MAX];
	int prev_poc_msb;
	int prev_poc_lsb;
	bool have_prev;

	u32 cfg_bw;
	u32 cfg_bh;
	u32 cfg_luma;
	u32 cfg_work_off;
	bool configured;

	struct h264_buf bs;
	struct h264_buf vldtop;
	struct h264_buf scratch20;
	struct h264_buf scratch24;
	struct h264_buf work[H264_WORK_COUNT];

	bool pending_valid;
	u8 pending_nal_header;
	u32 pending_span;
};

/* ------------------------------------------------------------------ */
/* Buffer allocation through the vcu-dma IOMMU device                  */
/* ------------------------------------------------------------------ */
static inline void h264_dcache_clean(unsigned long start, unsigned long end)
{
	unsigned long a;

	asm volatile("dsb ishst" ::: "memory");
	for (a = start & ~63UL; a < end; a += 64)
		asm volatile("dc cvac, %0" :: "r"(a) : "memory");
	asm volatile("dsb ish" ::: "memory");
}

static inline void h264_dcache_inval(unsigned long start, unsigned long end)
{
	unsigned long a;

	asm volatile("dsb ishst" ::: "memory");
	for (a = start & ~63UL; a < end; a += 64)
		asm volatile("dc ivac, %0" :: "r"(a) : "memory");
	asm volatile("dsb ish" ::: "memory");
}

static void h264_buf_free(struct device *dma_dev, struct h264_buf *b)
{
	int i;

	if (b->vaddr) {
		vunmap(b->vaddr);
		b->vaddr = NULL;
	}
	if (b->sgt.sgl) {
		if (b->sgt.nents)
			dma_unmap_sgtable(dma_dev, &b->sgt,
					  DMA_BIDIRECTIONAL, 0);
		sg_free_table(&b->sgt);
		memset(&b->sgt, 0, sizeof(b->sgt));
	}
	if (b->pages) {
		for (i = 0; i < b->npages; i++)
			if (b->pages[i])
				__free_page(b->pages[i]);
		kvfree(b->pages);
		b->pages = NULL;
	}
	b->npages = 0;
	b->iova = 0;
	b->size = 0;
}

static int h264_buf_alloc(struct device *dma_dev, struct h264_buf *b, u32 size)
{
	int npages, j, ret;
	struct scatterlist *sg;
	u64 off = 0;

	memset(b, 0, sizeof(*b));
	size = PAGE_ALIGN(size);
	npages = size >> PAGE_SHIFT;
	if (!npages)
		return -EINVAL;
	b->size = size;
	b->npages = npages;
	b->pages = kvmalloc_array(npages, sizeof(*b->pages),
				  GFP_KERNEL | __GFP_ZERO);
	if (!b->pages)
		return -ENOMEM;
	for (j = 0; j < npages; j++) {
		b->pages[j] = alloc_page(GFP_KERNEL | __GFP_DMA32);
		if (!b->pages[j]) {
			while (--j >= 0)
				__free_page(b->pages[j]);
			kvfree(b->pages);
			b->pages = NULL;
			return -ENOMEM;
		}
	}
	ret = sg_alloc_table(&b->sgt, npages, GFP_KERNEL);
	if (ret)
		goto err_pages;
	for_each_sg(b->sgt.sgl, sg, npages, j)
		sg_set_page(sg, b->pages[j], PAGE_SIZE, 0);
	ret = dma_map_sgtable(dma_dev, &b->sgt, DMA_BIDIRECTIONAL, 0);
	if (ret) {
		sg_free_table(&b->sgt);
		memset(&b->sgt, 0, sizeof(b->sgt));
		goto err_pages;
	}
	b->iova = sg_dma_address(b->sgt.sgl);
	for_each_sg(b->sgt.sgl, sg, b->sgt.nents, j) {
		if (sg_dma_address(sg) != b->iova + off) {
			dev_err(dma_dev, "h264: non-contiguous IOVA\n");
			ret = -ENOMEM;
			goto err_unmap;
		}
		off += sg_dma_len(sg);
	}
	if (off != size) {
		ret = -ENOMEM;
		goto err_unmap;
	}
	b->vaddr = vmap(b->pages, npages, VM_MAP, PAGE_KERNEL);
	if (!b->vaddr) {
		ret = -ENOMEM;
		goto err_unmap;
	}
	memset(b->vaddr, 0, size);
	h264_dcache_clean((unsigned long)b->vaddr,
			  (unsigned long)b->vaddr + size);
	dma_sync_sgtable_for_device(dma_dev, &b->sgt, DMA_BIDIRECTIONAL);
	return 0;

err_unmap:
	dma_unmap_sgtable(dma_dev, &b->sgt, DMA_BIDIRECTIONAL, 0);
	sg_free_table(&b->sgt);
	memset(&b->sgt, 0, sizeof(b->sgt));
err_pages:
	for (j = 0; j < npages; j++)
		if (b->pages[j])
			__free_page(b->pages[j]);
	kvfree(b->pages);
	b->pages = NULL;
	return ret;
}

static inline u32 h264_rd(struct mtk_vcu_h264_ctx *ctx, u32 blk, u32 off)
{
	return readl(ctx->regs + blk + off);
}

static inline void h264_wr(struct mtk_vcu_h264_ctx *ctx, u32 blk, u32 off,
			   u32 val)
{
	writel(val, ctx->regs + blk + off);
}

/* ------------------------------------------------------------------ */
/* RBSP bitstream reader (software, for SPS/PPS only)                  */
/* ------------------------------------------------------------------ */
struct h264_rb {
	const u8 *d;
	int nbytes;
	int nbits;
	int pos;
};

static u32 rb_bits(struct h264_rb *b, int n)
{
	u32 v = 0;
	int i;

	for (i = 0; i < n; i++) {
		int p = b->pos++;

		if (p >= b->nbits)
			return 0;
		v = (v << 1) | ((b->d[p >> 3] >> (7 - (p & 7))) & 1);
	}
	return v;
}

static u32 rb_ue(struct h264_rb *b)
{
	int z = 0;
	u32 v;

	while (b->pos < b->nbits && rb_bits(b, 1) == 0)
		z++;
	if (z == 0)
		return 0;
	if (z > 31)
		return 0xffffffffU;
	v = rb_bits(b, z);
	return ((1U << z) - 1U) + v;
}

static s32 rb_se(struct h264_rb *b)
{
	u32 v = rb_ue(b);

	if (v & 1)
		return (s32)((v + 1) >> 1);
	return -(s32)(v >> 1);
}

static bool rb_more_rbsp_data(struct h264_rb *b)
{
	int i, last = -1;

	for (i = b->nbits - 1; i >= 0; i--) {
		if ((b->d[i >> 3] >> (7 - (i & 7))) & 1) {
			last = i;
			break;
		}
	}
	return last >= 0 && b->pos < last;
}

static int rbsp_unescape(const u8 *src, int len, u8 *dst)
{
	int i, o = 0, z = 0;

	for (i = 0; i < len; i++) {
		u8 c = src[i];

		if (z >= 2 && c == 3) {
			z = 0;
			continue;
		}
		dst[o++] = c;
		if (c == 0)
			z++;
		else
			z = 0;
	}
	return o;
}

static void skip_scaling_list(struct h264_rb *b, int size)
{
	int last = 8, next = 8, j;

	for (j = 0; j < size; j++) {
		if (next != 0) {
			s32 delta = rb_se(b);

			next = (last + delta + 256) % 256;
		}
		if (next != 0)
			last = next;
	}
}

static bool is_high_profile(u32 p)
{
	return p == 100 || p == 110 || p == 122 || p == 244 || p == 44 ||
	       p == 83 || p == 86 || p == 118 || p == 128 || p == 138 ||
	       p == 139 || p == 134 || p == 135;
}

static int parse_sps(const u8 *payload, int len, struct h264_sps *s)
{
	u8 *tmp;
	int ulen, ret = 0;
	struct h264_rb b;
	u32 i, n;

	memset(s, 0, sizeof(*s));
	tmp = kmalloc(len + 1, GFP_KERNEL);
	if (!tmp)
		return -ENOMEM;
	ulen = rbsp_unescape(payload, len, tmp);
	b.d = tmp;
	b.nbytes = ulen;
	b.nbits = ulen * 8;
	b.pos = 0;

	s->profile_idc = rb_bits(&b, 8);
	(void)rb_bits(&b, 8);	/* constraint flags */
	s->level_idc = rb_bits(&b, 8);
	s->sps_id = rb_ue(&b);
	if (s->sps_id > 31) {
		ret = -EINVAL;
		goto out;
	}
	s->chroma_format_idc = 1;
	s->bit_depth_luma_minus8 = 0;
	s->bit_depth_chroma_minus8 = 0;
	s->separate_colour_plane_flag = 0;
	if (is_high_profile(s->profile_idc)) {
		s->chroma_format_idc = rb_ue(&b);
		if (s->chroma_format_idc == 3)
			s->separate_colour_plane_flag = rb_bits(&b, 1);
		s->bit_depth_luma_minus8 = rb_ue(&b);
		s->bit_depth_chroma_minus8 = rb_ue(&b);
		(void)rb_bits(&b, 1);	/* qpprime_y_zero_transform_bypass */
		if (rb_bits(&b, 1)) {	/* seq_scaling_matrix_present */
			n = s->chroma_format_idc != 3 ? 8 : 12;
			for (i = 0; i < n; i++) {
				if (rb_bits(&b, 1))
					skip_scaling_list(&b, i < 6 ? 16 : 64);
			}
		}
	}
	s->log2_max_frame_num_minus4 = rb_ue(&b);
	s->max_frame_num = 1U << (s->log2_max_frame_num_minus4 + 4);
	s->pic_order_cnt_type = rb_ue(&b);
	if (s->pic_order_cnt_type == 0) {
		s->log2_max_pic_order_cnt_lsb_minus4 = rb_ue(&b);
		s->max_poc_lsb = 1U <<
			(s->log2_max_pic_order_cnt_lsb_minus4 + 4);
	} else if (s->pic_order_cnt_type == 1) {
		s->delta_pic_order_always_zero_flag = rb_bits(&b, 1);
		s->offset_for_non_ref_pic = rb_se(&b);
		s->offset_for_top_to_bottom_field = rb_se(&b);
		s->num_ref_frames_in_pic_order_cnt_cycle = rb_ue(&b);
		if (s->num_ref_frames_in_pic_order_cnt_cycle > 255) {
			ret = -EINVAL;
			goto out;
		}
		for (i = 0; i < s->num_ref_frames_in_pic_order_cnt_cycle; i++)
			s->offset_for_ref_frame[i] = rb_se(&b);
	}
	s->max_num_ref_frames = rb_ue(&b);
	s->gaps_in_frame_num_value_allowed_flag = rb_bits(&b, 1);
	s->pic_width_in_mbs_minus1 = rb_ue(&b);
	s->pic_height_in_map_units_minus1 = rb_ue(&b);
	s->frame_mbs_only_flag = rb_bits(&b, 1);
	if (!s->frame_mbs_only_flag)
		s->mb_adaptive_frame_field_flag = rb_bits(&b, 1);
	s->direct_8x8_inference_flag = rb_bits(&b, 1);
	s->frame_cropping_flag = rb_bits(&b, 1);
	if (s->frame_cropping_flag) {
		s->crop_left = rb_ue(&b);
		s->crop_right = rb_ue(&b);
		s->crop_top = rb_ue(&b);
		s->crop_bottom = rb_ue(&b);
	}
	(void)rb_bits(&b, 1);	/* vui_parameters_present_flag */

	s->width_mbs = s->pic_width_in_mbs_minus1 + 1;
	s->height_map_units = s->pic_height_in_map_units_minus1 + 1;
	s->coded_width = s->width_mbs * 16;
	s->coded_height = s->height_map_units * 16 *
			  (2 - s->frame_mbs_only_flag);
	{
		u32 sub_w = 1, sub_h = 1, cu_x, cu_y;

		switch (s->chroma_format_idc) {
		case 1: sub_w = 2; sub_h = 2; break;
		case 2: sub_w = 2; sub_h = 1; break;
		default: break;
		}
		cu_x = sub_w;
		cu_y = sub_h * (2 - s->frame_mbs_only_flag);
		s->display_width = s->coded_width -
			(s->crop_left + s->crop_right) * cu_x;
		s->display_height = s->coded_height -
			(s->crop_top + s->crop_bottom) * cu_y;
	}
	if (!s->display_width || !s->display_height ||
	    s->display_width > s->coded_width ||
	    s->display_height > s->coded_height ||
	    s->coded_width > 4096 || s->coded_height > 4096) {
		ret = -EINVAL;
		goto out;
	}
	s->valid = true;
out:
	kfree(tmp);
	return ret;
}

static int parse_pps(const u8 *payload, int len, struct h264_pps *p)
{
	u8 *tmp;
	int ulen, ret = 0;
	struct h264_rb b;
	u32 i, n;

	memset(p, 0, sizeof(*p));
	tmp = kmalloc(len + 1, GFP_KERNEL);
	if (!tmp)
		return -ENOMEM;
	ulen = rbsp_unescape(payload, len, tmp);
	b.d = tmp;
	b.nbytes = ulen;
	b.nbits = ulen * 8;
	b.pos = 0;

	p->pps_id = rb_ue(&b);
	p->sps_id = rb_ue(&b);
	if (p->pps_id > 255 || p->sps_id > 31) {
		ret = -EINVAL;
		goto out;
	}
	p->entropy_coding_mode_flag = rb_bits(&b, 1);
	p->bottom_field_pic_order_in_frame_present_flag = rb_bits(&b, 1);
	p->num_slice_groups_minus1 = rb_ue(&b);
	if (p->num_slice_groups_minus1 != 0) {
		ret = -EOPNOTSUPP;
		goto out;
	}
	p->num_ref_idx_l0_default_active_minus1 = rb_ue(&b);
	p->num_ref_idx_l1_default_active_minus1 = rb_ue(&b);
	p->weighted_pred_flag = rb_bits(&b, 1);
	p->weighted_bipred_idc = rb_bits(&b, 2);
	p->pic_init_qp_minus26 = rb_se(&b);
	p->pic_init_qs_minus26 = rb_se(&b);
	p->chroma_qp_index_offset = rb_se(&b);
	p->deblocking_filter_control_present_flag = rb_bits(&b, 1);
	p->constrained_intra_pred_flag = rb_bits(&b, 1);
	p->redundant_pic_cnt_present_flag = rb_bits(&b, 1);
	/* H.264 7.3.2.2: when the PPS extension is absent, the second
	 * chroma qp offset defaults to the first one. */
	p->second_chroma_qp_index_offset = p->chroma_qp_index_offset;
	if (rb_more_rbsp_data(&b)) {
		p->transform_8x8_mode_flag = rb_bits(&b, 1);
		p->pic_scaling_matrix_present_flag = rb_bits(&b, 1);
		if (p->pic_scaling_matrix_present_flag) {
			n = 6 + 2 * p->transform_8x8_mode_flag;
			for (i = 0; i < n; i++) {
				if (rb_bits(&b, 1))
					skip_scaling_list(&b, i < 6 ? 16 : 64);
			}
		}
		p->second_chroma_qp_index_offset = rb_se(&b);
	}
	p->valid = true;
out:
	kfree(tmp);
	return ret;
}

/* ------------------------------------------------------------------ */
/* Hardware VLD bitstream parser helpers (same calls as vendor HAL)    */
/* ------------------------------------------------------------------ */
static u32 hw_ue(struct mtk_vcu_h264_ctx *ctx)
{
	return h264_rd(ctx, H264_BLK_AVCVLD, 0x23c);
}

static u32 hw_se_raw(struct mtk_vcu_h264_ctx *ctx)
{
	return h264_rd(ctx, H264_BLK_AVCVLD, 0x240);
}

static s32 hw_se(struct mtk_vcu_h264_ctx *ctx)
{
	return (s32)hw_se_raw(ctx);
}

static u32 hw_get_bits(struct mtk_vcu_h264_ctx *ctx, int n)
{
	u32 w, nw;

	if (n <= 0)
		return 0;
	if (n > 32)
		n = 32;
	w = h264_rd(ctx, H264_BLK_AVCVLD, 0x00);
	(void)h264_rd(ctx, H264_BLK_AVCVLD, 4 * n);
	nw = w >> (32 - n);
	return nw;
}

static u32 hw_get_flag(struct mtk_vcu_h264_ctx *ctx)
{
	return hw_get_bits(ctx, 1);
}

/* ------------------------------------------------------------------ */
/* Register setup helpers                                               */
/* ------------------------------------------------------------------ */
static int h264_setup_buffers(struct mtk_vcu_h264_ctx *ctx, u32 bw, u32 bh)
{
	u32 mb_count, work_off, work_size;
	int i, ret;

	if (ctx->configured && ctx->cfg_bw == bw && ctx->cfg_bh == bh)
		return 0;
	for (i = 0; i < H264_WORK_COUNT; i++)
		h264_buf_free(ctx->dma_dev, &ctx->work[i]);
	h264_buf_free(ctx->dma_dev, &ctx->vldtop);
	h264_buf_free(ctx->dma_dev, &ctx->scratch20);
	h264_buf_free(ctx->dma_dev, &ctx->scratch24);
	ctx->configured = false;

	mb_count = (bw / 16) * (bh / 16);
	work_off = mb_count * 64 + 0x200;
	work_size = PAGE_ALIGN(work_off + 0x1000);
	for (i = 0; i < H264_WORK_COUNT; i++) {
		ret = h264_buf_alloc(ctx->dma_dev, &ctx->work[i], work_size);
		if (ret)
			goto err;
	}
	ret = h264_buf_alloc(ctx->dma_dev, &ctx->vldtop, 0x9000);
	if (ret)
		goto err;
	ret = h264_buf_alloc(ctx->dma_dev, &ctx->scratch20, 0x10000);
	if (ret)
		goto err;
	ret = h264_buf_alloc(ctx->dma_dev, &ctx->scratch24, 0x1f000);
	if (ret)
		goto err;
	ctx->cfg_bw = bw;
	ctx->cfg_bh = bh;
	ctx->cfg_luma = bw * bh;
	ctx->cfg_work_off = work_off;
	ctx->configured = true;
	return 0;
err:
	for (i = 0; i < H264_WORK_COUNT; i++)
		h264_buf_free(ctx->dma_dev, &ctx->work[i]);
	h264_buf_free(ctx->dma_dev, &ctx->vldtop);
	h264_buf_free(ctx->dma_dev, &ctx->scratch20);
	h264_buf_free(ctx->dma_dev, &ctx->scratch24);
	return ret;
}

static void h264_get_work_range(struct mtk_vcu_h264_ctx *ctx,
				u64 *min_iova, u64 *max_iova, u32 *max_end)
{
	u64 mn = ~0ULL, mx = 0;
	int i;

	for (i = 0; i < H264_WORK_COUNT; i++) {
		if (ctx->work[i].iova < mn)
			mn = ctx->work[i].iova;
		if (ctx->work[i].iova > mx)
			mx = ctx->work[i].iova;
	}
	*min_iova = mn;
	*max_iova = mx;
	*max_end = (u32)(mx + ctx->cfg_work_off);
}

/* Fixed InitVDecHW / ResetHW write sequence (8-bit path). */
static void h264_hw_init(struct mtk_vcu_h264_ctx *ctx)
{
	u32 v;

	h264_wr(ctx, H264_BLK_SYS, 0x0, 1);
	(void)h264_rd(ctx, H264_BLK_SYS, 0x0);
	h264_wr(ctx, H264_BLK_MISC, 0xf4, 0);
	v = h264_rd(ctx, H264_BLK_VLD, 0xf4);
	if (v & 0x8000) {
		int i;

		for (i = 0; i < 50000; i++) {
			v = h264_rd(ctx, H264_BLK_VLD, 0xf4);
			if (v & 1)
				break;
		}
	}
	h264_wr(ctx, H264_BLK_VLD, 0x108, 0x101);
	h264_wr(ctx, H264_BLK_MISC, 0x84, 2);
	v = h264_rd(ctx, H264_BLK_MISC, 0x0);
	h264_wr(ctx, H264_BLK_MISC, 0x0, (v & 0xff400000U) | 0x801ff0U);
	(void)h264_rd(ctx, H264_BLK_MISC, 0x0);
	h264_wr(ctx, H264_BLK_MISC, 0xc8, 0xfff7);
	h264_wr(ctx, H264_BLK_MISC, 0xcc, 0x51e30182);
	h264_wr(ctx, H264_BLK_MISC, 0x178, 0xfffffe60);
	h264_wr(ctx, H264_BLK_MISC, 0x84, 2);
	h264_wr(ctx, H264_BLK_VLD, 0x108, 0);
	h264_wr(ctx, H264_BLK_SYS, 0x18, 1);
	h264_wr(ctx, H264_BLK_MISC, 0xec, 1);
	h264_wr(ctx, H264_BLK_MISC, 0x4, 0x10);
	h264_wr(ctx, H264_BLK_MISC, 0x160, 0x65ff10);
}

/* InitH264BarrelShift + Align + GetStartCode (consumes 3B start code+hdr) */
static int h264_hw_init_bs(struct mtk_vcu_h264_ctx *ctx)
{
	u32 v, ptr_end, b0;
	int i;

	b0 = (u32)ctx->bs.iova;
	ptr_end = b0 + ctx->pending_span + 0x180;

	h264_wr(ctx, H264_BLK_VLD, 0xc0, 0x40000);
	h264_wr(ctx, H264_BLK_AVCVLD, 0x84, 0x6600e007);
	v = h264_rd(ctx, H264_BLK_VLDTOP, 0x54);
	h264_wr(ctx, H264_BLK_VLDTOP, 0x54, v | 1);
	h264_wr(ctx, H264_BLK_MC, 0x24, 6);
	h264_wr(ctx, H264_BLK_VLD, 0xb4, b0 >> 6);
	h264_wr(ctx, H264_BLK_VLD, 0xb8, ptr_end >> 6);
	v = h264_rd(ctx, H264_BLK_VLD, 0xec);
	h264_wr(ctx, H264_BLK_VLD, 0xec, v | 0x10000000);
	h264_wr(ctx, H264_BLK_VLDTOP, 0x28, (u32)ctx->vldtop.iova);
	h264_wr(ctx, H264_BLK_AVCVLD, 0x28c, 1);
	h264_wr(ctx, H264_BLK_AVCVLD, 0x28c, 0);

	/* InitH264BarrelShifterAlign */
	v = h264_rd(ctx, H264_BLK_VLD, 0xf4);
	if (v & 0x8000) {
		for (i = 0; i < 50000; i++) {
			v = h264_rd(ctx, H264_BLK_VLD, 0xf4);
			if (v & 1)
				break;
		}
	}
	v = h264_rd(ctx, H264_BLK_VLD, 0x110);
	h264_wr(ctx, H264_BLK_VLD, 0x110, v | 1);
	h264_wr(ctx, H264_BLK_VLD, 0xb0, b0);
	h264_wr(ctx, H264_BLK_VLD, 0xb0, b0);
	h264_wr(ctx, H264_BLK_VLD, 0x110, ptr_end);
	h264_wr(ctx, H264_BLK_AVCVLD, 0x28c, 1);
	h264_wr(ctx, H264_BLK_VLD, 0x108, 0x100);
	h264_wr(ctx, H264_BLK_VLD, 0x108, 0);
	h264_wr(ctx, H264_BLK_VLD, 0xcc, 0);
	h264_wr(ctx, H264_BLK_VLD, 0x8c, 0x100000);
	/* bVDecWaitVldFetchOk: wait VLD 0xe8 bit0 */
	for (i = 0; i < 0x1000; i++) {
		v = h264_rd(ctx, H264_BLK_VLD, 0xe8);
		if (v & 1)
			break;
	}
	if (!(v & 1))
		return -ETIMEDOUT;
	h264_wr(ctx, H264_BLK_VLD, 0x8c, 0x800000);
	h264_wr(ctx, H264_BLK_AVCVLD, 0x28c, 0);
	(void)h264_rd(ctx, H264_BLK_AVCVLD, 0x00);

	/* GetStartCode_8530 */
	v = h264_rd(ctx, H264_BLK_AVCVLD, 0x00);
	if ((v & 0xffffff00U) != 0x100U) {
		/* fall back to the hardware start-code search path */
		h264_wr(ctx, H264_BLK_AVCVLD, 0x2d8, 1);
		for (i = 0; i < 0x100000; i++) {
			v = h264_rd(ctx, H264_BLK_AVCVLD, 0x2d8);
			if (!(v & 1))
				break;
		}
		v = h264_rd(ctx, H264_BLK_AVCVLD, 0x2c8);
		if (i == 0x100000 && !(v & 0x800))
			return -EINVAL;
	}
	v = h264_rd(ctx, H264_BLK_AVCVLD, 0x00);
	v = h264_rd(ctx, H264_BLK_AVCVLD, 0x84);
	if (v > 0x7fffffffU)
		pr_debug("h264: AVCVLD84=%#x\n", v);
	/* GetBitStreamShift(0x20): consume start code + NAL header */
	(void)h264_rd(ctx, H264_BLK_AVCVLD, 0x00);
	(void)h264_rd(ctx, H264_BLK_AVCVLD, 0x80);
	return 0;
}

/* ------------------------------------------------------------------ */
/* DPB reference list ordering                                          */
/* ------------------------------------------------------------------ */
static int ref_adj_fn(const struct h264_dpb_entry *e, u32 cur_fn,
		      u32 max_fn)
{
	if (!e->long_term && e->frame_num > cur_fn)
		return (int)e->frame_num - (int)max_fn;
	return (int)e->frame_num;
}

static int b0_ref_cmp(const struct h264_dpb_entry *a,
		      const struct h264_dpb_entry *b,
		      int cur_poc)
{
	if (a->long_term != b->long_term)
		return a->long_term ? 1 : -1;
	if (a->long_term)
		return a->frame_num < b->frame_num ? -1 : 1;
	if ((a->poc < cur_poc) != (b->poc < cur_poc))
		return a->poc < b->poc ? -1 : 1;
	if (a->poc < cur_poc)
		return b->poc < a->poc ? -1 : 1;
	return a->poc < b->poc ? -1 : 1;
}

static int b1_ref_cmp(const struct h264_dpb_entry *a,
		      const struct h264_dpb_entry *b,
		      int cur_poc)
{
	if (a->long_term != b->long_term)
		return a->long_term ? 1 : -1;
	if (a->long_term)
		return a->frame_num < b->frame_num ? -1 : 1;
	if ((a->poc < cur_poc) != (b->poc < cur_poc))
		return b->poc < a->poc ? -1 : 1;
	if (a->poc < cur_poc)
		return b->poc < a->poc ? -1 : 1;
	return a->poc < b->poc ? -1 : 1;
}

static void insert_sorted(struct h264_dpb_entry *arr[], int *num,
			  struct h264_dpb_entry *e, int kind,
			  u32 cur_fn, u32 max_fn, int cur_poc)
{
	int pos = *num;

	while (pos > 0) {
		struct h264_dpb_entry *prev = arr[pos - 1];
		int cmp;

		if (kind == 0) {
			/* P list: short-term descending PicNum, long-term asc */
			if (prev->long_term != e->long_term)
				cmp = prev->long_term ? 1 : -1;
			else if (e->long_term)
				cmp = prev->frame_num < e->frame_num ? -1 : 1;
			else {
				int fa = ref_adj_fn(prev, cur_fn, max_fn);
				int fb = ref_adj_fn(e, cur_fn, max_fn);

				cmp = fb < fa ? -1 : 1;
			}
		} else if (kind == 1) {
			cmp = b0_ref_cmp(prev, e, cur_poc);
		} else {
			cmp = b1_ref_cmp(prev, e, cur_poc);
		}
		if (cmp <= 0)
			break;
		arr[pos] = prev;
		pos--;
	}
	arr[pos] = e;
	(*num)++;
}

/* ------------------------------------------------------------------ */
/* H.264 HAL register groups                                           */
/* ------------------------------------------------------------------ */
static void h264_set_sps_avld(struct mtk_vcu_h264_ctx *ctx,
			      const struct h264_sps *s)
{
	u32 v;

	v = (s->chroma_format_idc & 3) |
	    ((s->log2_max_frame_num_minus4 & 0xf) << 2) |
	    ((s->pic_order_cnt_type & 3) << 6) |
	    ((s->log2_max_pic_order_cnt_lsb_minus4 & 0xf) << 8) |
	    ((s->delta_pic_order_always_zero_flag & 1) << 12) |
	    ((s->max_num_ref_frames & 0x1f) << 13) |
	    ((s->frame_mbs_only_flag & 1) << 18) |
	    ((s->mb_adaptive_frame_field_flag & 1) << 19) |
	    ((s->direct_8x8_inference_flag & 1) << 20) |
	    0x200000;
	h264_wr(ctx, H264_BLK_AVCVLD, 0x88, v);
	v = s->pic_width_in_mbs_minus1 |
	    (s->pic_height_in_map_units_minus1 << 16);
	h264_wr(ctx, H264_BLK_VLDTOP, 0x68, v);
	v = (s->bit_depth_luma_minus8 & 0xf) |
	    ((s->bit_depth_chroma_minus8 & 0xf) << 4);
	h264_wr(ctx, H264_BLK_VLDTOP, 0x100, v);
}

static void h264_set_pps_avld(struct mtk_vcu_h264_ctx *ctx,
			      const struct h264_pps *p)
{
	u32 v;

	v = (p->entropy_coding_mode_flag & 1) |
	    ((p->bottom_field_pic_order_in_frame_present_flag & 1) << 1) |
	    ((p->weighted_pred_flag & 1) << 2) |
	    ((p->weighted_bipred_idc & 3) << 3) |
	    ((u32)(p->pic_init_qp_minus26 & 0x3f) << 5) |
	    ((u32)(p->chroma_qp_index_offset & 0x1f) << 11) |
	    ((p->deblocking_filter_control_present_flag & 1) << 16) |
	    ((p->constrained_intra_pred_flag & 1) << 17) |
	    ((p->transform_8x8_mode_flag & 1) << 18) |
	    ((u32)(p->second_chroma_qp_index_offset & 0x1f) << 19);
	h264_wr(ctx, H264_BLK_AVCVLD, 0x90, v);
	/* no scaling lists in the supported streams */
	v = (p->num_ref_idx_l0_default_active_minus1 & 0x1f) |
	    ((p->num_ref_idx_l1_default_active_minus1 & 0x1f) << 5);
	h264_wr(ctx, H264_BLK_AVCVLD, 0x94, v);
}

static void h264_set_shdr_avld1(struct mtk_vcu_h264_ctx *ctx,
				struct h264_slice_hdr *h)
{
	u32 v;

	v = h264_rd(ctx, H264_BLK_AVCVLD, 0x8c);
	h264_wr(ctx, H264_BLK_AVCVLD, 0x8c,
		(v & 0xfffe0000U) | (h->first_mb_in_slice & 0x1fff));
	v = h264_rd(ctx, H264_BLK_AVCVLD, 0x98);
	v &= 0x1fff;
	v |= (h->slice_type & 0xf) << 13;
	v |= (h->field_pic_flag & 1) << 17;
	v |= (h->bottom_field_flag & 1) << 18;
	v |= (h->direct_spatial_mv_pred_flag & 1) << 19;
	v |= (h->num_ref_idx_l0_active_minus1 & 0x1f) << 20;
	v |= (h->num_ref_idx_l1_active_minus1 & 0x1f) << 25;
	h264_wr(ctx, H264_BLK_AVCVLD, 0x98, v);
}

static void h264_set_poc(struct mtk_vcu_h264_ctx *ctx, int poc)
{
	u32 v = (u32)poc & 0x3ffff;

	h264_wr(ctx, H264_BLK_AVCMV, 0x204, v);
	h264_wr(ctx, H264_BLK_AVCMV, 0x208, v);
	h264_wr(ctx, H264_BLK_AVCMV, 0x200, v);
}

static int h264_init_pref_list(struct mtk_vcu_h264_ctx *ctx,
			       const struct h264_sps *sps,
			       struct h264_slice_hdr *h)
{
	u32 i, v;
	int n;

	h264_wr(ctx, H264_BLK_MC, 0x564, 0);
	h264_wr(ctx, H264_BLK_AVCVLD, 0x228, 1);
	for (n = 0; n < 50000; n++) {
		v = h264_rd(ctx, H264_BLK_AVCVLD, 0x228);
		if (!(v & 1))
			break;
	}
	if (n == 50000)
		return -ETIMEDOUT;
	v = sps->max_frame_num;
	if (h->field_pic_flag)
		v <<= 1;
	h264_wr(ctx, H264_BLK_AVCVLD, 0xa0, v);
	v = h->frame_num;
	if (h->field_pic_flag)
		v = (v << 1) | 1;
	h264_wr(ctx, H264_BLK_AVCVLD, 0xa4, v);
	for (i = 0; i < 32; i++) {
		h264_wr(ctx, H264_BLK_MC, 0x3dc + i * 4, 0);
		h264_wr(ctx, H264_BLK_MC, 0xb60 + i * 4, 0);
		h264_wr(ctx, H264_BLK_AVCMV, i * 4, 0);
	}
	return 0;
}

static int h264_init_bref_list(struct mtk_vcu_h264_ctx *ctx)
{
	u32 i;

	h264_wr(ctx, H264_BLK_MC, 0x568, 0);
	h264_wr(ctx, H264_BLK_MC, 0x56c, 0);
	for (i = 0; i < 32; i++) {
		/* vendor loop starts at -0x80 with step 4 */
		h264_wr(ctx, H264_BLK_MC, 0x45c + i * 4, 0);
		h264_wr(ctx, H264_BLK_MC, 0x4dc + i * 4, 0);
		h264_wr(ctx, H264_BLK_MC, 0xbe0 + i * 4, 0);
		h264_wr(ctx, H264_BLK_MC, 0xc60 + i * 4, 0);
		h264_wr(ctx, H264_BLK_AVCMV, 0x80 + i * 4, 0);
		h264_wr(ctx, H264_BLK_AVCMV, 0x100 + i * 4, 0);
	}
	return 0;
}

/* SetPRefPicListReg_Extra: fill all 32 entries with a valid default. */
static void h264_pref_extra(struct mtk_vcu_h264_ctx *ctx,
			    u64 def_y, u64 def_uv, u64 def_work)
{
	u32 i;

	for (i = 0; i < 32; i++) {
		h264_wr(ctx, H264_BLK_MC, 0x3dc + i * 4, (u32)def_y);
		h264_wr(ctx, H264_BLK_MC, 0xb60 + i * 4, (u32)def_uv);
	}
	for (i = 0; i < 32; i++)
		h264_wr(ctx, H264_BLK_AVCMV, 0x180 + i * 4,
			(u32)(def_work >> 4));
}

static void h264_bref_extra(struct mtk_vcu_h264_ctx *ctx,
			    u64 def_y, u64 def_uv)
{
	u32 i;

	for (i = 0; i < 32; i++) {
		h264_wr(ctx, H264_BLK_MC, 0x45c + i * 4, (u32)def_y);
		h264_wr(ctx, H264_BLK_MC, 0xbe0 + i * 4, (u32)def_uv);
	}
	for (i = 0; i < 32; i++) {
		h264_wr(ctx, H264_BLK_MC, 0x4dc + i * 4, (u32)def_y);
		h264_wr(ctx, H264_BLK_MC, 0xc60 + i * 4, (u32)def_uv);
	}
}

static void h264_set_pref_entry(struct mtk_vcu_h264_ctx *ctx, int idx,
				struct h264_dpb_entry *e,
				u32 cur_fn, u32 max_fn)
{
	u32 word = (e->frame_num << 23) | 0x200000;
	/* Frame pictures use the signed 19-bit FrameNumWrap in AVCVLD. */
	int fnwrap = ref_adj_fn(e, cur_fn, max_fn);

	h264_wr(ctx, H264_BLK_MC, 0x3dc + idx * 4, (u32)e->y_iova);
	h264_wr(ctx, H264_BLK_MC, 0xb60 + idx * 4, (u32)e->uv_iova);
	h264_wr(ctx, H264_BLK_AVCVLD, 0xa8 + idx * 4,
		(u32)fnwrap & 0x7ffff);
	h264_wr(ctx, H264_BLK_AVCMV, idx * 8, word);
	h264_wr(ctx, H264_BLK_AVCMV, idx * 8 + 4, word | 0x400000);
}

static void h264_set_bref_entry(struct mtk_vcu_h264_ctx *ctx, int idx,
				struct h264_dpb_entry *l0,
				struct h264_dpb_entry *l1, bool *l0_l1_diff,
				u32 cur_fn, u32 max_fn)
{
	u32 v, wl0, wl1;
	/* B lists also carry FrameNumWrap, masked to 19 bits. */
	u32 fnw0 = (u32)ref_adj_fn(l0, cur_fn, max_fn) & 0x7ffff;
	u32 fnw1 = (u32)ref_adj_fn(l1, cur_fn, max_fn) & 0x7ffff;

	/* AVCMV 0x220 |= 0x20 once per call */
	v = h264_rd(ctx, H264_BLK_AVCMV, 0x220);
	h264_wr(ctx, H264_BLK_AVCMV, 0x220, v | 0x20);

	h264_wr(ctx, H264_BLK_MC, 0x45c + idx * 4, (u32)l0->y_iova);
	h264_wr(ctx, H264_BLK_MC, 0xbe0 + idx * 4, (u32)l0->uv_iova);
	h264_wr(ctx, H264_BLK_AVCVLD, 0x128 + idx * 4, fnw0);
	wl0 = (l0->frame_num << 23) | ((u32)l0->poc & 0x3ffff) | 0x200000;
	h264_wr(ctx, H264_BLK_AVCMV, 0x80 + idx * 8, wl0);
	h264_wr(ctx, H264_BLK_AVCMV, 0x84 + idx * 8, wl0 | 0x400000);

	h264_wr(ctx, H264_BLK_MC, 0x4dc + idx * 4, (u32)l1->y_iova);
	h264_wr(ctx, H264_BLK_MC, 0xc60 + idx * 4, (u32)l1->uv_iova);
	h264_wr(ctx, H264_BLK_AVCVLD, 0x1a8 + idx * 4, fnw1);
	wl1 = (l1->frame_num << 23) | ((u32)l1->poc & 0x3ffff) | 0x200000;
	h264_wr(ctx, H264_BLK_AVCMV, 0x100 + idx * 8, wl1);
	h264_wr(ctx, H264_BLK_AVCMV, 0x104 + idx * 8, wl1 | 0x400000);

	v = (u32)(l1->work_iova >> 4);
	h264_wr(ctx, H264_BLK_AVCMV, 0x180 + idx * 8, v);
	h264_wr(ctx, H264_BLK_AVCMV, 0x184 + idx * 8, v + 2);
	*l0_l1_diff = (wl0 != wl1);
}

/* H264_HAL_B1ListSwap (frame branch, param_2 != 0): swap entries 0 and 1
 * of list1 (MC/VLD/AVCMV/work).
 */
static void h264_b1_list_swap(struct mtk_vcu_h264_ctx *ctx)
{
	u32 a, b;

	a = h264_rd(ctx, H264_BLK_MC, 0x4dc);
	b = h264_rd(ctx, H264_BLK_MC, 0x4e0);
	h264_wr(ctx, H264_BLK_MC, 0x4dc, b);
	h264_wr(ctx, H264_BLK_MC, 0x4e0, a);
	a = h264_rd(ctx, H264_BLK_MC, 0xc60);
	b = h264_rd(ctx, H264_BLK_MC, 0xc64);
	h264_wr(ctx, H264_BLK_MC, 0xc60, b);
	h264_wr(ctx, H264_BLK_MC, 0xc64, a);
	a = h264_rd(ctx, H264_BLK_AVCVLD, 0x1a8);
	b = h264_rd(ctx, H264_BLK_AVCVLD, 0x1ac);
	h264_wr(ctx, H264_BLK_AVCVLD, 0x1a8, b);
	h264_wr(ctx, H264_BLK_AVCVLD, 0x1ac, a);

	a = h264_rd(ctx, H264_BLK_AVCMV, 0x100);
	b = h264_rd(ctx, H264_BLK_AVCMV, 0x108);
	h264_wr(ctx, H264_BLK_AVCMV, 0x100, b);
	h264_wr(ctx, H264_BLK_AVCMV, 0x108, a);
	a = h264_rd(ctx, H264_BLK_AVCMV, 0x104);
	b = h264_rd(ctx, H264_BLK_AVCMV, 0x10c);
	h264_wr(ctx, H264_BLK_AVCMV, 0x104, b);
	h264_wr(ctx, H264_BLK_AVCMV, 0x10c, a);

	a = h264_rd(ctx, H264_BLK_AVCMV, 0x180);
	b = h264_rd(ctx, H264_BLK_AVCMV, 0x188);
	h264_wr(ctx, H264_BLK_AVCMV, 0x180, b);
	h264_wr(ctx, H264_BLK_AVCMV, 0x188, a);
	a = h264_rd(ctx, H264_BLK_AVCMV, 0x184);
	b = h264_rd(ctx, H264_BLK_AVCMV, 0x18c);
	h264_wr(ctx, H264_BLK_AVCMV, 0x184, b);
	h264_wr(ctx, H264_BLK_AVCMV, 0x18c, a);
}

static void h264_reording(struct mtk_vcu_h264_ctx *ctx)
{
	u32 v;
	int n;

	h264_wr(ctx, H264_BLK_AVCVLD, 0x22c, 1);
	for (n = 0; n < 1000; n++) {
		v = h264_rd(ctx, H264_BLK_AVCVLD, 0x22c);
		if (v)
			break;
	}
}

static void h264_pred_weight_table(struct mtk_vcu_h264_ctx *ctx)
{
	u32 misc_f0, v;
	int n;

	misc_f0 = h264_rd(ctx, H264_BLK_MISC, 0xf0);
	h264_wr(ctx, H264_BLK_AVCVLD, 0x230, 1);
	for (n = 0; n < 1000; n++) {
		v = h264_rd(ctx, H264_BLK_AVCVLD, 0x230);
		if (v)
			break;
	}
	h264_wr(ctx, H264_BLK_AVCVLD, 0xf0, misc_f0 & ~1U);
}

/* DecStart register sequence for 8-bit progressive frames. */
static int h264_dec_start(struct mtk_vcu_h264_ctx *ctx,
			  const struct h264_sps *sps,
			  const struct h264_pps *pps,
			  struct h264_slice_hdr *h,
			  u64 cur_y, u64 cur_uv, u64 work_iova)
{
	u32 v, luma = ctx->cfg_luma, frame_size = luma * 3 / 2;
	u32 width_al = (sps->pic_width_in_mbs_minus1 + 1) * 16;
	u32 height_al = (sps->pic_height_in_map_units_minus1 + 1) * 16 *
			(2 - sps->frame_mbs_only_flag);
	u32 width_mbs = width_al / 16;
	u32 height_mbs = height_al / 16;
	u64 mn, mx;
	u32 mx_end;
	int n;

	h264_wr(ctx, H264_BLK_AVCMV, 0x220,
		h264_rd(ctx, H264_BLK_AVCMV, 0x220) | 0x20);
	/* CRC4=3 goes through the same block pointer as MISC */
	h264_wr(ctx, H264_BLK_MISC, 0x4, 3);
	h264_wr(ctx, H264_BLK_MC, 0x90, 4);
	h264_wr(ctx, H264_BLK_VLDTOP, 0x58, 0xffffffff);
	h264_wr(ctx, H264_BLK_MC, 0x208, width_al);
	h264_wr(ctx, H264_BLK_MC, 0x20c, height_al);
	h264_wr(ctx, H264_BLK_MISC, 0x4, 0x10);
	v = width_al | (height_al << 16);
	h264_wr(ctx, H264_BLK_VLDTOP, 0x70, v);
	h264_wr(ctx, H264_BLK_AVCVLD, 0x280, 0x7fffbcb7);
	h264_wr(ctx, H264_BLK_AVCVLD, 0x26c, 0x7fffbcb7);
	h264_wr(ctx, H264_BLK_MC, 0x220, 1);
	h264_wr(ctx, H264_BLK_MC, 0x224, (u32)(cur_y >> 9));
	h264_wr(ctx, H264_BLK_MC, 0x228, (u32)(cur_uv >> 8));
	h264_wr(ctx, H264_BLK_MC, 0x250, 1);
	h264_wr(ctx, H264_BLK_MC, 0x238, 3);
	h264_wr(ctx, H264_BLK_MC, 0x260, width_mbs - 1);
	h264_wr(ctx, H264_BLK_MC, 0x264, height_mbs - 1);
	h264_wr(ctx, H264_BLK_MC, 0x22c, width_mbs);
	h264_wr(ctx, H264_BLK_MC, 0x850, (u32)((cur_y + frame_size) >> 4));
	h264_wr(ctx, H264_BLK_MC, 0x854, (u32)(cur_y >> 4));
	h264_wr(ctx, H264_BLK_MC, 0x858, 1);
	h264_wr(ctx, H264_BLK_MC, 0x5e4, 0x20000);
	h264_wr(ctx, H264_BLK_MC, 0x560, (u32)cur_y);
	h264_wr(ctx, H264_BLK_MC, 0x55c, luma);
	h264_wr(ctx, H264_BLK_MC, 0x980, width_mbs);
	h264_wr(ctx, H264_BLK_AVCVLD, 0x2c8, 0xf900a03b);
	h264_wr(ctx, H264_BLK_AVCVLD, 0x2d0, 0x8009101);
	h264_wr(ctx, H264_BLK_AVCVLD, 0x2b4, 0xffffffff);
	h264_wr(ctx, H264_BLK_AVCVLD, 0x2b8, 0xffffffff);
	h264_wr(ctx, H264_BLK_AVCMV, 0x20c, (u32)(work_iova >> 4));

	v = (h->slice_qp_delta & 0x7f) |
	    ((h->disable_deblocking_filter_idc & 3) << 7) |
	    ((h->slice_alpha_c0_offset_div2 & 0xf) << 9) |
	    ((h->slice_beta_offset_div2 & 0xf) << 13) |
	    ((h->nal_ref_idc & 3) << 17) |
	    ((u32)(h->is_idr ? 1 : 0) << 19) |
	    ((h->cabac_init_idc & 3) << 20);
	h264_wr(ctx, H264_BLK_AVCVLD, 0x9c, v);
	if (pps->entropy_coding_mode_flag)
		h264_wr(ctx, H264_BLK_AVCVLD, 0x234, 1);
	for (n = 0; n < 200000; n++) {
		v = h264_rd(ctx, H264_BLK_AVCVLD, 0x25c);
		if (!(v & (1U << 25)))
			break;
	}
	if (n == 200000)
		return -ETIMEDOUT;
	h264_wr(ctx, H264_BLK_MC, 0x5e4,
		h264_rd(ctx, H264_BLK_MC, 0x5e4) | 0x1000);
	h264_wr(ctx, H264_BLK_MC, 0x920,
		h264_rd(ctx, H264_BLK_MC, 0x920) | 0x1000000);
	h264_wr(ctx, H264_BLK_MC, 0x768,
		(h264_rd(ctx, H264_BLK_MC, 0x768) & ~7U) | 4);
	v = (sps->frame_mbs_only_flag == 0 && h->field_pic_flag == 0) ?
	    (width_mbs * (sps->pic_height_in_map_units_minus1 * 2 + 2)) :
	    (width_mbs * (sps->pic_height_in_map_units_minus1 + 1));
	h264_wr(ctx, H264_BLK_VLDTOP, 0x6c, v);
	h264_wr(ctx, H264_BLK_VLDTOP, 0x50, 0xffffffff);
	h264_wr(ctx, H264_BLK_MC, 0xa20, (u32)ctx->scratch20.iova);
	h264_wr(ctx, H264_BLK_MC, 0xa24, (u32)ctx->scratch24.iova);
	h264_wr(ctx, H264_BLK_AVCVLD, 0x2d0, 0x8001201);
	h264_wr(ctx, H264_BLK_AVCVLD, 0x2d4, 0x204008);
	(void)h264_rd(ctx, H264_BLK_AVCVLD, 0x0);
	v = h264_rd(ctx, H264_BLK_VLDTOP, 0x9c);
	h264_wr(ctx, H264_BLK_VLDTOP, 0x9c, (v & 0xffffe000U) | 0x800);
	(void)h264_rd(ctx, H264_BLK_MISC, 0x28);
	h264_wr(ctx, H264_BLK_MISC, 0x28, 1);
	h264_wr(ctx, H264_BLK_MISC, 0x3c, (u32)cur_y);
	h264_wr(ctx, H264_BLK_MISC, 0x40, (u32)(cur_y + (luma * 3 / 4)));
	h264_get_work_range(ctx, &mn, &mx, &mx_end);
	h264_wr(ctx, H264_BLK_MISC, 0x54, (u32)mn);
	h264_wr(ctx, H264_BLK_MISC, 0x58, mx_end);
	h264_wr(ctx, H264_BLK_AVCVLD, 0x84, 0x6680e007);
	h264_wr(ctx, H264_BLK_AVCVLD, 0x238, 1);
	return 0;
}

/* ------------------------------------------------------------------ */
/* Slice header parsing (hardware bitstream reader)                    */
/* ------------------------------------------------------------------ */
static int compute_poc(struct mtk_vcu_h264_ctx *ctx,
		       struct h264_sps *sps, struct h264_slice_hdr *h,
		       int *out_msb)
{
	if (sps->pic_order_cnt_type == 0) {
		int max_poc = 1 << (sps->log2_max_pic_order_cnt_lsb_minus4 + 4);
		int msb = 0;

		if (h->is_idr) {
			msb = 0;
			h->poc = 0;
			*out_msb = 0;
			return 0;
		}
		if (ctx->have_prev) {
			int prev_lsb = ctx->prev_poc_lsb;
			int prev_msb = ctx->prev_poc_msb;
			int lsb = h->poc_lsb;

			if (lsb < prev_lsb && prev_lsb - lsb >= max_poc / 2)
				msb = prev_msb + max_poc;
			else if (lsb > prev_lsb &&
				 lsb - prev_lsb > max_poc / 2)
				msb = prev_msb - max_poc;
			else
				msb = prev_msb;
		} else {
			msb = 0;
		}
		h->poc = msb + (int)h->poc_lsb;
		*out_msb = msb;
		return 0;
	}
	if (sps->pic_order_cnt_type == 2) {
		h->poc = h->is_idr ? 0 : 2 * (int)h->frame_num;
		*out_msb = 0;
		return 0;
	}
	/* POC type 1 is not used by the supported streams. */
	return -EOPNOTSUPP;
}

static int parse_slice_header_hw(struct mtk_vcu_h264_ctx *ctx,
				 struct h264_slice_hdr *h,
				 struct h264_sps **out_sps,
				 struct h264_pps **out_pps,
				 int *out_poc_msb)
{
	struct h264_pps *pps;
	struct h264_sps *sps;

	memset(h, 0, sizeof(*h));
	h->first_mb_in_slice = hw_ue(ctx);
	h->slice_type = hw_ue(ctx);
	h->pps_id = hw_ue(ctx);
	if (h->slice_type > 9 || h->pps_id > 255)
		return -EINVAL;
	pps = &ctx->pps[h->pps_id];
	if (!pps->valid)
		return -EINVAL;
	sps = &ctx->sps[pps->sps_id];
	if (!sps->valid)
		return -EINVAL;
	*out_pps = pps;
	*out_sps = sps;

	if (sps->separate_colour_plane_flag)
		(void)hw_get_bits(ctx, 2);	/* colour_plane_id */
	h->frame_num = hw_get_bits(ctx, sps->log2_max_frame_num_minus4 + 4);
	if (!sps->frame_mbs_only_flag) {
		h->field_pic_flag = hw_get_flag(ctx);
		if (h->field_pic_flag)
			h->bottom_field_flag = hw_get_flag(ctx);
	}
	h->is_idr = (ctx->pending_nal_header & 0x1f) == 5;
	h->nal_ref_idc = ctx->pending_nal_header >> 5;
	h->nal_ref = h->nal_ref_idc != 0;
	if (h->is_idr)
		h->idr_pic_id = hw_ue(ctx);
	if (sps->pic_order_cnt_type == 0) {
		h->poc_lsb = hw_get_bits(ctx,
			sps->log2_max_pic_order_cnt_lsb_minus4 + 4);
		if (pps->bottom_field_pic_order_in_frame_present_flag &&
		    !h->field_pic_flag)
			h->delta_poc_bottom = hw_se(ctx);
	} else if (sps->pic_order_cnt_type == 1) {
		if (!sps->delta_pic_order_always_zero_flag)
			h->delta_poc[0] = hw_se(ctx);
		if (pps->bottom_field_pic_order_in_frame_present_flag &&
		    !h->field_pic_flag)
			h->delta_poc[1] = hw_se(ctx);
	}
	if (pps->redundant_pic_cnt_present_flag)
		h->redundant_pic_cnt = hw_ue(ctx);
	{
		u32 st = h->slice_type % 5;

		if (st == 1)
			h->direct_spatial_mv_pred_flag = hw_get_flag(ctx);
		h->num_ref_idx_l0_active_minus1 =
			pps->num_ref_idx_l0_default_active_minus1;
		h->num_ref_idx_l1_active_minus1 =
			pps->num_ref_idx_l1_default_active_minus1;
		if (h->slice_type < 7 &&
		    ((1U << h->slice_type) & 0x6bU)) {
			h->num_ref_idx_active_override_flag = hw_get_flag(ctx);
			if (h->num_ref_idx_active_override_flag) {
				h->num_ref_idx_l0_active_minus1 = hw_ue(ctx);
				if (st == 1)
					h->num_ref_idx_l1_active_minus1 =
						hw_ue(ctx);
			}
			if (h->num_ref_idx_l0_active_minus1 > 31)
				h->num_ref_idx_l0_active_minus1 = 31;
			if (h->num_ref_idx_l1_active_minus1 > 31)
				h->num_ref_idx_l1_active_minus1 = 31;
		}
		if (st != 1)
			h->num_ref_idx_l1_active_minus1 = 0;
	}
	h->is_idr = (ctx->pending_nal_header & 0x1f) == 5;
	h->nal_ref_idc = ctx->pending_nal_header >> 5;
	h->nal_ref = h->nal_ref_idc != 0;
	if (compute_poc(ctx, sps, h, out_poc_msb))
		return -EOPNOTSUPP;
	return 0;
}

static int parse_slice_header_rest(struct mtk_vcu_h264_ctx *ctx,
				   struct h264_sps *sps,
				   struct h264_pps *pps,
				   struct h264_slice_hdr *h)
{
	u32 st = h->slice_type % 5;

	if (h->nal_ref) {
		if (h->is_idr) {
			h->no_output_of_prior_pics_flag = hw_get_flag(ctx);
			h->long_term_reference_flag = hw_get_flag(ctx);
		} else {
			h->adaptive_ref_pic_marking_mode_flag = hw_get_flag(ctx);
			if (h->adaptive_ref_pic_marking_mode_flag) {
				int n = 0;

				while (n < 32) {
					u32 op = hw_ue(ctx);

					if (op == 0)
						break;
					h->mmco[n].op = op;
					switch (op) {
					case 1:
					case 2:
					case 4:
					case 6:
						h->mmco[n].a = hw_ue(ctx);
						break;
					case 3:
						h->mmco[n].a = hw_ue(ctx);
						h->mmco[n].b = hw_ue(ctx);
						break;
					case 5:
						break;
					default:
						return -EINVAL;
					}
					n++;
				}
				h->nmmco = n;
			}
		}
	}
	if (pps->entropy_coding_mode_flag &&
	    !(h->slice_type < 8 && ((1U << h->slice_type) & 0x94U)))
		h->cabac_init_idc = hw_ue(ctx);
	h->slice_qp_delta = hw_se(ctx);
	if (h->slice_type == 3 || h->slice_type == 4) {
		if (h->slice_type == 3)
			h->sp_for_switch_flag = hw_get_flag(ctx);
		h->slice_qs_delta = hw_se(ctx);
	}
	if (pps->deblocking_filter_control_present_flag) {
		h->disable_deblocking_filter_idc = hw_ue(ctx);
		if (h->disable_deblocking_filter_idc != 1) {
			h->slice_alpha_c0_offset_div2 = hw_se(ctx);
			h->slice_beta_offset_div2 = hw_se(ctx);
		}
	}
	if (pps->num_slice_groups_minus1 != 0)
		return -EOPNOTSUPP;
	(void)st;
	return 0;
}

/* ------------------------------------------------------------------ */
/* DPB update after successful decode                                   */
/* ------------------------------------------------------------------ */
static void dpb_remove(struct h264_dpb_entry *e)
{
	e->used = false;
}

static int apply_mmco(struct mtk_vcu_h264_ctx *ctx,
		      struct h264_slice_hdr *h,
		      const struct h264_sps *sps)
{
	u32 max_fn = sps->max_frame_num;
	int i, j;

	for (i = 0; i < h->nmmco; i++) {
		u32 op = h->mmco[i].op;

		if (op == 1) {
			int target = (int)h->frame_num -
				     (int)(h->mmco[i].a + 1);

			for (j = 0; j < H264_DPB_MAX; j++) {
				struct h264_dpb_entry *e = &ctx->dpb[j];
				int fn;

				if (!e->used || e->long_term)
					continue;
				fn = ref_adj_fn(e, h->frame_num, max_fn);
				if (fn == target) {
					dpb_remove(e);
					break;
				}
			}
		} else if (op == 2) {
			/* long_term_pic_num: no long-term streams supported */
			return -EOPNOTSUPP;
		} else if (op == 3 || op == 4 || op == 5 || op == 6) {
			return -EOPNOTSUPP;
		}
	}
	return 0;
}

static int dpb_add_current(struct mtk_vcu_h264_ctx *ctx,
			   struct h264_slice_hdr *h,
			   const struct h264_sps *sps,
			   u64 cur_y, u64 cur_uv, u64 work_iova)
{
	int i, slot = -1;
	int active = 0;

	if (!h->nal_ref)
		return 0;
	if (h->is_idr) {
		for (i = 0; i < H264_DPB_MAX; i++)
			dpb_remove(&ctx->dpb[i]);
	} else {
		if (apply_mmco(ctx, h, sps))
			return -EOPNOTSUPP;
	}
	for (i = 0; i < H264_DPB_MAX; i++) {
		if (ctx->dpb[i].used)
			active++;
		else if (slot < 0)
			slot = i;
	}
	if (slot < 0)
		return -ENOSPC;
	ctx->dpb[slot].used = true;
	ctx->dpb[slot].long_term = h->is_idr && h->long_term_reference_flag;
	ctx->dpb[slot].frame_num = h->frame_num;
	ctx->dpb[slot].poc = h->poc;
	ctx->dpb[slot].y_iova = cur_y;
	ctx->dpb[slot].uv_iova = cur_uv;
	ctx->dpb[slot].work_iova = work_iova;
	active++;

	/* sliding window when exceeding max_num_ref_frames */
	while (active > sps->max_num_ref_frames) {
		int oldest = -1;
		int oldest_fn = 0x7fffffff;

		for (i = 0; i < H264_DPB_MAX; i++) {
			struct h264_dpb_entry *e = &ctx->dpb[i];
			int fn;

			if (!e->used || e->long_term)
				continue;
			fn = ref_adj_fn(e, h->frame_num, sps->max_frame_num);
			if (fn < oldest_fn) {
				oldest_fn = fn;
				oldest = i;
			}
		}
		if (oldest < 0)
			break;
		dpb_remove(&ctx->dpb[oldest]);
		active--;
	}
	return 0;
}

/* ------------------------------------------------------------------ */
/* NAL scanning / parse stage                                           */
/* ------------------------------------------------------------------ */
static int find_next_start(const u8 *d, size_t len, size_t from,
			   size_t *sc_pos, int *sc_len)
{
	size_t i;

	for (i = from; i + 3 <= len; i++) {
		if (i + 4 <= len && d[i] == 0 && d[i + 1] == 0 &&
		    d[i + 2] == 0 && d[i + 3] == 1) {
			*sc_pos = i;
			*sc_len = 4;
			return 0;
		}
		if (d[i] == 0 && d[i + 1] == 0 && d[i + 2] == 1) {
			*sc_pos = i;
			*sc_len = 3;
			return 0;
		}
	}
	return -ENOENT;
}

static int sw_peek_pps_id(const u8 *payload, int len, u32 *pps_id)
{
	u8 *tmp;
	int ulen;
	struct h264_rb b;
	u32 first_mb, slice_type;

	tmp = kmalloc(len + 1, GFP_KERNEL);
	if (!tmp)
		return -ENOMEM;
	ulen = rbsp_unescape(payload, len, tmp);
	b.d = tmp;
	b.nbytes = ulen;
	b.nbits = ulen * 8;
	b.pos = 0;
	first_mb = rb_ue(&b);
	slice_type = rb_ue(&b);
	*pps_id = rb_ue(&b);
	kfree(tmp);
	(void)first_mb;
	(void)slice_type;
	return 0;
}

int mtk_vcu_h264_ctx_parse(struct mtk_vcu_h264_ctx *ctx,
			   const u8 *data, size_t len,
			   struct h264_pic_info *info)
{
	size_t pos = 0;
	bool found_slice = false;
	u32 pps_id_used = 0;
	bool have_pps_id = false;

	memset(&ctx->pending_valid, 0, sizeof(ctx->pending_valid));
	memset(info, 0, sizeof(*info));
	while (pos + 3 <= len) {
		size_t sc;
		int sclen;
		size_t nstart, nend;
		u8 hdr;
		u32 nt;

		if (find_next_start(data, len, pos, &sc, &sclen))
			break;
		nstart = sc + sclen;
		if (nstart >= len)
			break;
		hdr = data[nstart];
		nt = hdr & 0x1f;
		/* find the next start code (NAL end) */
		{
			size_t j;

			nend = len;
			for (j = nstart + 1; j + 3 <= len; j++) {
				if (j + 4 <= len && data[j] == 0 &&
				    data[j + 1] == 0 && data[j + 2] == 0 &&
				    data[j + 3] == 1) {
					nend = j;
					break;
				}
				if (data[j] == 0 && data[j + 1] == 0 &&
				    data[j + 2] == 1) {
					nend = j;
					break;
				}
			}
		}
		if (nt == 7) {
			struct h264_sps s;

			if (!parse_sps(data + nstart + 1,
				       (int)(nend - nstart - 1), &s))
				ctx->sps[s.sps_id] = s;
		} else if (nt == 8) {
			struct h264_pps p;

			if (!parse_pps(data + nstart + 1,
				       (int)(nend - nstart - 1), &p))
				ctx->pps[p.pps_id] = p;
		} else if ((nt == 1 || nt == 5) && !found_slice) {
			size_t payload_len = nend - nstart - 1;
			size_t span = nend - sc;
			u8 *dst = ctx->bs.vaddr;
			u32 pps_id = 0;

			if (!dst || span + 0x180 + 4 > ctx->bs.size)
				return -EINVAL;
			if (sw_peek_pps_id(data + nstart + 1,
					   (int)payload_len, &pps_id) == 0) {
				pps_id_used = pps_id;
				have_pps_id = true;
			}
			/* normalize to 3-byte start code */
			dst[0] = 0; dst[1] = 0; dst[2] = 1;
			dst[3] = hdr;
			memcpy(dst + 4, data + nstart + 1, payload_len);
			ctx->pending_nal_header = hdr;
			ctx->pending_span = (u32)span;
			ctx->pending_valid = true;
			memset(dst + 4 + payload_len, 0,
			       span + 0x180 + 1 - (4 + payload_len));
			h264_dcache_clean((unsigned long)dst,
					  (unsigned long)dst +
					  span + 0x180 + 1);
			dma_sync_sgtable_for_device(ctx->dma_dev,
						    &ctx->bs.sgt,
						    DMA_BIDIRECTIONAL);
			found_slice = true;
		}
		pos = nend;
	}
	if (!found_slice) {
		info->no_slice = true;
		return 0;
	}
	{
		struct h264_pps *pps = NULL;
		struct h264_sps *sps = NULL;

		if (have_pps_id && ctx->pps[pps_id_used].valid)
			pps = &ctx->pps[pps_id_used];
		else {
			int i;

			for (i = 0; i < 256; i++)
				if (ctx->pps[i].valid) {
					pps = &ctx->pps[i];
					break;
				}
		}
		if (!pps || !ctx->sps[pps->sps_id].valid)
			return -EINVAL;
		sps = &ctx->sps[pps->sps_id];
		info->width = sps->display_width;
		info->height = sps->display_height;
		info->bw = sps->coded_width;
		info->bh = sps->coded_height;
		info->bit_depth = 8 + sps->bit_depth_luma_minus8;
		{
			int ret = h264_setup_buffers(ctx, sps->coded_width,
						     sps->coded_height);
			if (ret)
				return ret;
		}
	}
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_vcu_h264_ctx_parse);

/* ------------------------------------------------------------------ */
/* Decode execution                                                     */
/* ------------------------------------------------------------------ */
static int h264_set_reg_and_poc(struct mtk_vcu_h264_ctx *ctx,
				struct h264_slice_hdr *h,
				struct h264_sps *sps,
				struct h264_pps *pps,
				u64 cur_y, u64 cur_uv, u64 work_iova)
{
	struct h264_dpb_entry *pl[H264_LIST_MAX];
	struct h264_dpb_entry *b0[H264_LIST_MAX];
	struct h264_dpb_entry *b1[H264_LIST_MAX];
	int np = 0, n0 = 0, n1 = 0, i;
	bool last_diff = false;
	bool do_swap = false;
	u32 max_fn = sps->max_frame_num;

	h264_init_pref_list(ctx, sps, h);
	h264_pref_extra(ctx, cur_y, cur_uv, work_iova);

	for (i = 0; i < H264_DPB_MAX; i++)
		if (ctx->dpb[i].used)
			insert_sorted(pl, &np, &ctx->dpb[i], 0,
				      h->frame_num, max_fn, h->poc);
	for (i = 0; i < np; i++)
		h264_set_pref_entry(ctx, i, pl[i], h->frame_num, max_fn);

	h264_set_poc(ctx, h->poc);

	h264_init_bref_list(ctx);
	h264_bref_extra(ctx, cur_y, cur_uv);
	for (i = 0; i < H264_DPB_MAX; i++)
		if (ctx->dpb[i].used) {
			insert_sorted(b0, &n0, &ctx->dpb[i], 1,
				      h->frame_num, max_fn, h->poc);
			insert_sorted(b1, &n1, &ctx->dpb[i], 2,
				      h->frame_num, max_fn, h->poc);
		}
	for (i = 0; i < n0; i++) {
		struct h264_dpb_entry *l0 = b0[i];
		struct h264_dpb_entry *l1 = (i < n1) ? b1[i] : b0[i];
		bool diff;

		h264_set_bref_entry(ctx, i, l0, l1, &diff,
				     h->frame_num, max_fn);
		last_diff = diff;
	}
	if (n0 > 1 && !last_diff)
		do_swap = true;
	if (do_swap)
		h264_b1_list_swap(ctx);

	h264_set_sps_avld(ctx, sps);
	h264_set_pps_avld(ctx, pps);
	h264_set_shdr_avld1(ctx, h);
	return 0;
}

int mtk_vcu_h264_ctx_decode(struct mtk_vcu_h264_ctx *ctx,
			    u64 cur_y_iova, u32 slot,
			    struct h264_frame_result *res)
{
	struct h264_slice_hdr h;
	struct h264_sps *sps = NULL;
	struct h264_pps *pps = NULL;
	struct h264_dpb_entry *entries;
	int poc_msb = 0, ret;
	u64 work_iova, cur_uv;

	if (!ctx->pending_valid || slot >= H264_WORK_COUNT)
		return -EINVAL;
	if (!ctx->configured)
		return -EINVAL;
	entries = ctx->dpb;
	(void)entries;
	work_iova = ctx->work[slot].iova;
	cur_uv = cur_y_iova + ctx->cfg_luma;
	/* make the current picture slot visible to the device */
	dma_sync_sgtable_for_device(ctx->dma_dev, &ctx->bs.sgt,
				    DMA_BIDIRECTIONAL);

	ret = mtk_vcu_kensure_power(ctx->vcu);
	if (ret)
		return ret;
	mtk_vcu_kclear_irq(ctx->vcu);

	h264_hw_init(ctx);
	ret = h264_hw_init_bs(ctx);
	if (ret)
		return ret;
	ret = parse_slice_header_hw(ctx, &h, &sps, &pps, &poc_msb);
	if (ret)
		return ret;
	/* ensure SPS/PPS dimensions match configured buffers */
	if (h264_setup_buffers(ctx, sps->coded_width, sps->coded_height)) {
		/* dimensions changed inside stream: setup may fail */
		return -ENOMEM;
	}
	if (slot >= H264_WORK_COUNT)
		return -EINVAL;
	work_iova = ctx->work[slot].iova;
	cur_uv = cur_y_iova + ctx->cfg_luma;
	/* setDecPicInfo / SetReg */
	h264_set_reg_and_poc(ctx, &h, sps, pps, cur_y_iova, cur_uv,
			     work_iova);
	/* ref_pic_list_reordering / prediction weight hardware triggers */
	{
		u32 st = h.slice_type;
		if (!(st < 8 && ((1U << st) & 0x94U)))
			h264_reording(ctx);
		if (((pps->weighted_pred_flag && st < 6 &&
		      ((1U << st) & 0x29U)) ||
		     (pps->weighted_bipred_idc == 1 &&
		      (st == 6 || st == 1))))
			h264_pred_weight_table(ctx);
	}
	ret = parse_slice_header_rest(ctx, sps, pps, &h);
	if (ret)
		return ret;
	/* DecStart */
	{
		/* nal_ref_idc bits in 0x9c fixed inside dec_start below */
		ret = h264_dec_start(ctx, sps, pps, &h, cur_y_iova, cur_uv,
				     work_iova);
		if (ret)
			return ret;
	}
	ret = mtk_vcu_kwait_irq(ctx->vcu);
	if (ret)
		return ret;

	if (dpb_add_current(ctx, &h, sps, cur_y_iova, cur_uv, work_iova))
		return -EIO;
	if (h.nal_ref) {
		if (h.is_idr) {
			ctx->prev_poc_msb = 0;
			ctx->prev_poc_lsb = 0;
		} else {
			ctx->prev_poc_msb = poc_msb;
			ctx->prev_poc_lsb = h.poc_lsb;
		}
		ctx->have_prev = true;
	}
	res->poc = h.poc;
	res->idr = h.is_idr;
	res->nal_ref = h.nal_ref;
	ctx->pending_valid = false;
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_vcu_h264_ctx_decode);

/* ------------------------------------------------------------------ */
/* Context create / reset / destroy                                     */
/* ------------------------------------------------------------------ */
struct mtk_vcu_h264_ctx *mtk_vcu_h264_ctx_create(struct mtk_vcu *vcu,
						 struct device *dma_dev)
{
	struct mtk_vcu_h264_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return NULL;
	ctx->vcu = vcu;
	ctx->dma_dev = dma_dev;
	mutex_init(&ctx->lock);
	ctx->regs = ioremap(H264_VDEC_BASE, H264_VDEC_SIZE);
	if (!ctx->regs) {
		kfree(ctx);
		return NULL;
	}
	ret = h264_buf_alloc(dma_dev, &ctx->bs, H264_BS_SIZE);
	if (ret) {
		iounmap(ctx->regs);
		kfree(ctx);
		return NULL;
	}
	return ctx;
}
EXPORT_SYMBOL_GPL(mtk_vcu_h264_ctx_create);

void mtk_vcu_h264_ctx_reset(struct mtk_vcu_h264_ctx *ctx)
{
	int i;

	if (!ctx)
		return;
	mutex_lock(&ctx->lock);
	for (i = 0; i < H264_DPB_MAX; i++)
		memset(&ctx->dpb[i], 0, sizeof(ctx->dpb[i]));
	ctx->prev_poc_msb = 0;
	ctx->prev_poc_lsb = 0;
	ctx->have_prev = false;
	ctx->pending_valid = false;
	mutex_unlock(&ctx->lock);
}
EXPORT_SYMBOL_GPL(mtk_vcu_h264_ctx_reset);

void mtk_vcu_h264_ctx_destroy(struct mtk_vcu_h264_ctx *ctx)
{
	int i;

	if (!ctx)
		return;
	for (i = 0; i < H264_WORK_COUNT; i++)
		h264_buf_free(ctx->dma_dev, &ctx->work[i]);
	h264_buf_free(ctx->dma_dev, &ctx->vldtop);
	h264_buf_free(ctx->dma_dev, &ctx->scratch20);
	h264_buf_free(ctx->dma_dev, &ctx->scratch24);
	h264_buf_free(ctx->dma_dev, &ctx->bs);
	if (ctx->regs)
		iounmap(ctx->regs);
	mutex_destroy(&ctx->lock);
	kfree(ctx);
}
EXPORT_SYMBOL_GPL(mtk_vcu_h264_ctx_destroy);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek MT6789 direct in-kernel H.264 decoder");
