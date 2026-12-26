// SPDX-License-Identifier: GPL-2.0-only
/*
 * mtk_vcu_hevc - direct in-kernel HEVC Main/Main10 decoder for MT6789 VDEC.
 *
 * The register sequence was reconstructed from the vendor
 * libvcodecdrv_v3a HEVC HAL and verified against MMIO traces captured
 * with the original v3avpud stack (docs/vcodec/HEVC_DIRECT_REGS.md).
 * SPS/PPS are parsed in software; the slice header (including RPS,
 * reference-list fields, prediction weights and entry points) is
 * consumed through the hardware HEVCVLD bitstream reader, exactly as
 * the vendor HAL does, leaving the hardware bit position at the start
 * of slice data.  The decoder keeps its own DPB, programs the
 * reference tables and triggers DecStart directly.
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
#include "mtk_vcu_hevc.h"

#define HEVC_VDEC_BASE		0x16020000UL
#define HEVC_VDEC_SIZE		0x10000UL

/* block offsets relative to 0x16020000 */
#define HEVC_BLK_VLD		0x0000
#define HEVC_BLK_VLDTOP		0x0800
#define HEVC_BLK_MC		0x1000
#define HEVC_BLK_HEVCMV		0x3000
#define HEVC_BLK_PP		0x4000
#define HEVC_BLK_MISC		0x5000
#define HEVC_BLK_HEVCVLD	0x8000
#define HEVC_BLK_UFO		0x9800
#define HEVC_BLK_SYS		0xf000

#define HEVC_BS_SIZE		0x501000UL
#define HEVC_WORK_COUNT		20
#define HEVC_DPB_MAX		16
#define HEVC_MAX_RPS		32
#define HEVC_MAX_LIST		16

struct hevc_buf {
	struct sg_table sgt;
	struct page **pages;
	int npages;
	dma_addr_t iova;
	void *vaddr;
	u32 size;
};

struct hevc_sps {
	bool valid;
	u32 sps_id;
	u32 chroma;
	u32 separate;
	u32 width;
	u32 height;
	u32 conf;
	u32 crop_l, crop_r, crop_t, crop_b;
	u32 bd_luma_minus8;
	u32 bd_chroma_minus8;
	u32 log2_poc_minus4;
	u32 max_dpb;
	u32 log2_min_cb_minus3;
	u32 log2_diff_max_min_cb;
	u32 log2_min_tb_minus2;
	u32 log2_diff_max_min_tb;
	u32 max_hier_inter;	/* ue + 1 */
	u32 max_hier_intra;	/* ue + 1 */
	u32 scaling_list_en;
	u32 amp;
	u32 sao;
	u32 pcm;
	u32 pcm_bd_luma;	/* pcm_sample_bit_depth_luma_minus1, default */
	u32 pcm_bd_chroma;
	u32 log2_min_pcm_minus3;
	u32 log2_pcm_cb;	/* pcm_min + diff + 3, default 5 */
	u32 pcm_loop_filter_disable;
	u32 num_st_rps;
	u32 long_term_en;
	u32 num_lt_sps;
	u32 temporal_mvp;
	u32 strong_intra;
	u32 log2_ctb;
	u32 ctb;
	u32 cols;
	u32 rows;
	u32 disp_width;
	u32 disp_height;
};

struct hevc_pps {
	bool valid;
	u32 pps_id;
	u32 sps_id;
	u32 dep;
	u32 outflag;
	u32 extra;
	u32 sign_data_hiding;
	u32 cabac_init_present;
	u32 num_ref_l0_def;
	u32 num_ref_l1_def;
	s32 init_qp_minus26;
	u32 constrained_intra;
	u32 transform_skip;
	u32 cu_qp_delta;
	u32 diff_cu_qp_delta_depth;
	s32 cb_qp_offset;
	s32 cr_qp_offset;
	u32 slice_chroma_qp_offsets;
	u32 weighted_pred;
	u32 weighted_bipred;
	u32 transquant_bypass;
	u32 tiles;
	u32 wpp;
	u32 num_tile_cols_minus1;
	u32 num_tile_rows_minus1;
	u32 loop_filter_across_tiles;
	u32 loop_filter_across_slices;
	u32 deblock_control;
	u32 deblock_override;
	u32 deblock_disable;
	s32 beta;
	s32 tc;
	u32 scaling_present;
	u32 lists_mod;
	u32 log2_parallel_merge_minus2;
	u32 slice_hdr_ext_present;
	u32 pps_ext;
};

struct hevc_rps_pic {
	int delta_poc;
	u32 used;
};

struct hevc_rps {
	int total;
	int num_neg;
	int num_pos;
	int used_count;
	struct hevc_rps_pic pics[HEVC_MAX_RPS];
};

struct hevc_slice_hdr {
	u32 nal_type;
	u32 temporal_id;
	u32 first_slice;
	u32 no_output;
	u32 pps_id;
	u32 dependent;
	u32 seg_addr;
	u32 slice_type_raw;
	u32 slice_type;		/* 0=B, 1=P, 2=I */
	u32 bc_word;
	u32 pic_output;
	u32 poc_lsb;
	int poc_msb;
	int poc;
	u32 st_rps_sps_flag;
	struct hevc_rps rps;
	u32 temporal_mvp_enable;
	u32 sao_luma;
	u32 sao_chroma;
	u32 num_ref_l0;
	u32 num_ref_l1;
	u32 mvd_l1_zero;
	u32 cabac_init;
	u32 collocated_from_l0;
	u32 collocated_ref;
	u32 five_minus_max_merge;
	int slice_qp;
	s32 slice_cb_delta;
	s32 slice_cr_delta;
	u32 deblock_override;
	u32 deblock_disable;
	s32 beta;
	s32 tc;
	u32 loop_filter_across_slices;
	u32 num_entry_points;
	u32 slice_hdr_ext_len;
	u32 is_idr;
	u32 is_irap;
	u32 is_ref;
};

struct hevc_dpb_entry {
	bool used;
	int poc;
	u32 slot;
	u64 y_iova;
	u64 c_iova;
	u64 mv_iova;
};

struct mtk_vcu_hevc_ctx {
	struct mtk_vcu *vcu;
	struct device *dma_dev;
	void __iomem *regs;
	struct mutex lock;

	struct hevc_sps sps[16];
	struct hevc_pps pps[64];

	struct hevc_dpb_entry dpb[HEVC_DPB_MAX];
	int prev_poc_msb;
	int prev_poc_lsb;
	bool have_prev;
	bool first_irap;

	u32 cfg_bw;
	u32 cfg_bh;
	u32 cfg_luma;
	bool configured;

	struct hevc_buf bs;
	struct hevc_buf mv[HEVC_WORK_COUNT];

	bool pending_valid;
	u32 pending_len;
	u32 pending_nal_type;
	u32 pending_temporal_id;
};

/* ------------------------------------------------------------------ */
/* Buffer allocation through the vcu-dma IOMMU device                  */
/* ------------------------------------------------------------------ */
static inline void hevc_dcache_clean(unsigned long start, unsigned long end)
{
	unsigned long a;

	asm volatile("dsb ishst" ::: "memory");
	for (a = start & ~63UL; a < end; a += 64)
		asm volatile("dc cvac, %0" :: "r"(a) : "memory");
	asm volatile("dsb ish" ::: "memory");
}

static inline void hevc_dcache_inval(unsigned long start, unsigned long end)
{
	unsigned long a;

	asm volatile("dsb ishst" ::: "memory");
	for (a = start & ~63UL; a < end; a += 64)
		asm volatile("dc ivac, %0" :: "r"(a) : "memory");
	asm volatile("dsb ish" ::: "memory");
}

static void hevc_buf_free(struct device *dma_dev, struct hevc_buf *b)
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

static int hevc_buf_alloc(struct device *dma_dev, struct hevc_buf *b, u32 size)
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
			dev_err(dma_dev, "hevc: non-contiguous IOVA\n");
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
	hevc_dcache_clean((unsigned long)b->vaddr,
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

static inline u32 hevc_rd(struct mtk_vcu_hevc_ctx *ctx, u32 blk, u32 off)
{
	return readl(ctx->regs + blk + off);
}

static inline void hevc_wr(struct mtk_vcu_hevc_ctx *ctx, u32 blk, u32 off,
			   u32 val)
{
	writel(val, ctx->regs + blk + off);
}

static inline void hevc_wr_mask(struct mtk_vcu_hevc_ctx *ctx, u32 blk,
				u32 off, u32 val, u32 mask)
{
	u32 old = readl(ctx->regs + blk + off);

	writel((old & ~mask) | (val & mask), ctx->regs + blk + off);
}

/* ------------------------------------------------------------------ */
/* Software RBSP reader (SPS/PPS only)                                 */
/* ------------------------------------------------------------------ */
struct hevc_rb {
	const u8 *d;
	int nbits;
	int pos;
	int err;
};

static u32 rb_bits(struct hevc_rb *b, int n)
{
	u32 v = 0;
	int i;

	for (i = 0; i < n; i++) {
		int p = b->pos++;

		if (p >= b->nbits) {
			b->err = 1;
			return v << (n - i - 1);
		}
		v = (v << 1) | ((b->d[p >> 3] >> (7 - (p & 7))) & 1);
	}
	return v;
}

static u32 rb_ue(struct hevc_rb *b)
{
	int z = 0;
	u32 v;

	while (b->pos < b->nbits && rb_bits(b, 1) == 0) {
		z++;
		if (z > 31) {
			b->err = 1;
			return 0;
		}
	}
	if (z == 0)
		return 0;
	v = rb_bits(b, z);
	return ((1U << z) - 1U) + v;
}

static s32 rb_se(struct hevc_rb *b)
{
	u32 v = rb_ue(b);

	if (v & 1)
		return (s32)((v + 1) >> 1);
	return -(s32)(v >> 1);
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

static void skip_scaling_list(struct hevc_rb *b)
{
	int size_id, matrix_id;

	for (size_id = 0; size_id < 4; size_id++) {
		for (matrix_id = 0; matrix_id < 6; matrix_id++) {
			if (!rb_bits(b, 1)) {
				(void)rb_ue(b);
			} else {
				int coef_num = min(64, 1 << (4 + (size_id << 1)));
				int i;

				if (size_id > 1)
					(void)rb_se(b);
				for (i = 0; i < coef_num; i++)
					(void)rb_se(b);
			}
		}
	}
}

static void skip_ptl(struct hevc_rb *b, u32 max_sub)
{
	u32 i;
	u32 prof[8] = { 0 };
	u32 lev[8] = { 0 };

	(void)rb_bits(b, 2);
	(void)rb_bits(b, 1);
	(void)rb_bits(b, 5);
	(void)rb_bits(b, 32);
	(void)rb_bits(b, 48);
	(void)rb_bits(b, 8);
	if (max_sub > 0) {
		for (i = 0; i < max_sub && i < 8; i++) {
			prof[i] = rb_bits(b, 1);
			lev[i] = rb_bits(b, 1);
		}
		for (i = max_sub; i < 8; i++)
			(void)rb_bits(b, 2);
		for (i = 0; i < max_sub && i < 8; i++) {
			if (prof[i])
				(void)rb_bits(b, 88);
			if (lev[i])
				(void)rb_bits(b, 8);
		}
	}
}

static int hevc_parse_sps(const u8 *payload, int len, struct hevc_sps *s)
{
	u8 *tmp;
	int ulen, ret = 0, i;
	struct hevc_rb b;
	u32 max_sub, sub_ord, lo;

	memset(s, 0, sizeof(*s));
	tmp = kmalloc(len + 1, GFP_KERNEL);
	if (!tmp)
		return -ENOMEM;
	ulen = rbsp_unescape(payload, len, tmp);
	b.d = tmp;
	b.nbits = ulen * 8;
	b.pos = 0;
	b.err = 0;

	(void)rb_bits(&b, 4);
	max_sub = rb_bits(&b, 3);
	(void)rb_bits(&b, 1);
	skip_ptl(&b, max_sub);
	s->sps_id = rb_ue(&b);
	s->chroma = rb_ue(&b);
	if (s->chroma == 3)
		s->separate = rb_bits(&b, 1);
	s->width = rb_ue(&b);
	s->height = rb_ue(&b);
	s->conf = rb_bits(&b, 1);
	if (s->conf) {
		s->crop_l = rb_ue(&b);
		s->crop_r = rb_ue(&b);
		s->crop_t = rb_ue(&b);
		s->crop_b = rb_ue(&b);
	}
	s->bd_luma_minus8 = rb_ue(&b);
	s->bd_chroma_minus8 = rb_ue(&b);
	s->log2_poc_minus4 = rb_ue(&b);
	sub_ord = rb_bits(&b, 1);
	lo = sub_ord ? 0 : max_sub;
	for (i = lo; i <= (int)max_sub; i++) {
		s->max_dpb = rb_ue(&b) + 1;
		(void)rb_ue(&b);	/* max_num_reorder_pics */
		(void)rb_ue(&b);	/* max_latency_increase_plus1 */
	}
	s->log2_min_cb_minus3 = rb_ue(&b);
	s->log2_diff_max_min_cb = rb_ue(&b);
	s->log2_min_tb_minus2 = rb_ue(&b);
	s->log2_diff_max_min_tb = rb_ue(&b);
	s->max_hier_inter = rb_ue(&b) + 1;
	s->max_hier_intra = rb_ue(&b) + 1;
	s->scaling_list_en = rb_bits(&b, 1);
	if (s->scaling_list_en) {
		if (rb_bits(&b, 1))
			skip_scaling_list(&b);
	}
	s->amp = rb_bits(&b, 1);
	s->sao = rb_bits(&b, 1);
	s->pcm = rb_bits(&b, 1);
	s->pcm_bd_luma = 7;
	s->pcm_bd_chroma = 7;
	s->log2_min_pcm_minus3 = 4;
	s->log2_pcm_cb = 5;
	if (s->pcm) {
		s->pcm_bd_luma = rb_bits(&b, 4);
		s->pcm_bd_chroma = rb_bits(&b, 4);
		s->log2_min_pcm_minus3 = rb_ue(&b);
		s->log2_pcm_cb = s->log2_min_pcm_minus3 + rb_ue(&b) + 3;
		s->pcm_loop_filter_disable = rb_bits(&b, 1);
	}
	s->num_st_rps = rb_ue(&b);
	if (s->num_st_rps) {
		ret = -EOPNOTSUPP;
		goto out;
	}
	s->long_term_en = rb_bits(&b, 1);
	if (s->long_term_en) {
		u32 n = rb_ue(&b);

		s->num_lt_sps = n;
		for (i = 0; i < (int)n; i++) {
			(void)rb_bits(&b, s->log2_poc_minus4 + 4);
			(void)rb_bits(&b, 1);
		}
		ret = -EOPNOTSUPP;
		goto out;
	}
	s->temporal_mvp = rb_bits(&b, 1);
	s->strong_intra = rb_bits(&b, 1);
	(void)rb_bits(&b, 1);	/* vui_parameters_present_flag */
	if (b.err) {
		ret = -EINVAL;
		goto out;
	}
	if (s->chroma != 1 || s->separate || s->scaling_list_en ||
	    s->pcm || !s->width || !s->height ||
	    s->width > 4096 || s->height > 4096 || s->sps_id > 15) {
		ret = -EOPNOTSUPP;
		goto out;
	}
	s->log2_ctb = s->log2_min_cb_minus3 + s->log2_diff_max_min_cb + 3;
	if (s->log2_ctb > 6) {
		ret = -EOPNOTSUPP;
		goto out;
	}
	s->ctb = 1U << s->log2_ctb;
	s->cols = (s->width + s->ctb - 1) / s->ctb;
	s->rows = (s->height + s->ctb - 1) / s->ctb;
	if (s->conf) {
		s->disp_width = s->width - (s->crop_l + s->crop_r) * 2;
		s->disp_height = s->height - (s->crop_t + s->crop_b) * 2;
	} else {
		s->disp_width = s->width;
		s->disp_height = s->height;
	}
	if (!s->disp_width || !s->disp_height ||
	    s->disp_width > s->width || s->disp_height > s->height) {
		ret = -EINVAL;
		goto out;
	}
	if (s->bd_luma_minus8 > 2 || s->bd_chroma_minus8 > 2) {
		ret = -EOPNOTSUPP;
		goto out;
	}
	s->valid = true;
	ret = 0;
out:
	kfree(tmp);
	return ret;
}

static int hevc_parse_pps(const u8 *payload, int len, struct hevc_pps *p)
{
	u8 *tmp;
	int ulen, ret = 0, i;
	struct hevc_rb b;

	memset(p, 0, sizeof(*p));
	tmp = kmalloc(len + 1, GFP_KERNEL);
	if (!tmp)
		return -ENOMEM;
	ulen = rbsp_unescape(payload, len, tmp);
	b.d = tmp;
	b.nbits = ulen * 8;
	b.pos = 0;
	b.err = 0;

	p->pps_id = rb_ue(&b);
	p->sps_id = rb_ue(&b);
	p->dep = rb_bits(&b, 1);
	p->outflag = rb_bits(&b, 1);
	p->extra = rb_bits(&b, 3);
	p->sign_data_hiding = rb_bits(&b, 1);
	p->cabac_init_present = rb_bits(&b, 1);
	p->num_ref_l0_def = rb_ue(&b);
	p->num_ref_l1_def = rb_ue(&b);
	p->init_qp_minus26 = rb_se(&b);
	p->constrained_intra = rb_bits(&b, 1);
	p->transform_skip = rb_bits(&b, 1);
	p->cu_qp_delta = rb_bits(&b, 1);
	if (p->cu_qp_delta)
		p->diff_cu_qp_delta_depth = rb_ue(&b);
	p->cb_qp_offset = rb_se(&b);
	p->cr_qp_offset = rb_se(&b);
	p->slice_chroma_qp_offsets = rb_bits(&b, 1);
	p->weighted_pred = rb_bits(&b, 1);
	p->weighted_bipred = rb_bits(&b, 1);
	p->transquant_bypass = rb_bits(&b, 1);
	p->tiles = rb_bits(&b, 1);
	p->wpp = rb_bits(&b, 1);
	p->num_tile_cols_minus1 = 0;
	p->num_tile_rows_minus1 = 0;
	p->loop_filter_across_tiles = 1;
	if (p->tiles) {
		p->num_tile_cols_minus1 = rb_ue(&b);
		p->num_tile_rows_minus1 = rb_ue(&b);
		if (!rb_bits(&b, 1)) {	/* uniform_spacing_flag */
			for (i = 0; i < (int)p->num_tile_cols_minus1; i++)
				(void)rb_ue(&b);
			for (i = 0; i < (int)p->num_tile_rows_minus1; i++)
				(void)rb_ue(&b);
		}
		p->loop_filter_across_tiles = rb_bits(&b, 1);
	}
	p->loop_filter_across_slices = rb_bits(&b, 1);
	p->deblock_control = rb_bits(&b, 1);
	if (p->deblock_control) {
		p->deblock_override = rb_bits(&b, 1);
		p->deblock_disable = rb_bits(&b, 1);
		if (!p->deblock_disable) {
			p->beta = rb_se(&b);
			p->tc = rb_se(&b);
		}
	}
	p->scaling_present = rb_bits(&b, 1);
	if (p->scaling_present)
		skip_scaling_list(&b);
	p->lists_mod = rb_bits(&b, 1);
	p->log2_parallel_merge_minus2 = rb_ue(&b);
	p->slice_hdr_ext_present = rb_bits(&b, 1);
	p->pps_ext = rb_bits(&b, 1);
	if (b.err || p->pps_id > 63 || p->sps_id > 15) {
		ret = -EINVAL;
		goto out;
	}
	if (p->tiles || p->scaling_present || p->lists_mod ||
	    p->slice_hdr_ext_present || p->pps_ext || p->dep ||
	    p->weighted_bipred || p->slice_chroma_qp_offsets ||
	    p->cabac_init_present || p->outflag || p->extra ||
	    p->deblock_control) {
		ret = -EOPNOTSUPP;
		goto out;
	}
	/* weighted_pred=0 is normal for intra-only HEIF/HEVC still pictures. */
	p->valid = true;
	ret = 0;
out:
	kfree(tmp);
	return ret;
}

/* ------------------------------------------------------------------ */
/* Hardware HEVCVLD bitstream reader                                   */
/* ------------------------------------------------------------------ */
static inline void hevc_hw_skip(struct mtk_vcu_hevc_ctx *ctx, u32 n)
{
	while (n >= 32) {
		(void)hevc_rd(ctx, HEVC_BLK_HEVCVLD, 0x80);
		n -= 32;
	}
	if (n)
		(void)hevc_rd(ctx, HEVC_BLK_HEVCVLD, n * 4);
}

/* H265_HAL_HEVCVLDGetBitS / GetRealBitStream for n <= 32 */
static u32 hevc_hw_bits(struct mtk_vcu_hevc_ctx *ctx, u32 n)
{
	u32 v;

	if (!n)
		return 0;
	v = hevc_rd(ctx, HEVC_BLK_HEVCVLD, 0x00);
	if (n >= 32) {
		u32 full = n >> 5;
		u32 rem = n & 31;

		while (full--)
			(void)hevc_rd(ctx, HEVC_BLK_HEVCVLD, 0x80);
		if (rem)
			(void)hevc_rd(ctx, HEVC_BLK_HEVCVLD, rem * 4);
		return v;
	}
	(void)hevc_rd(ctx, HEVC_BLK_HEVCVLD, n * 4);
	return v >> (32 - n);
}

static inline u32 hevc_hw_flag(struct mtk_vcu_hevc_ctx *ctx)
{
	return hevc_hw_bits(ctx, 1);
}

static inline u32 hevc_hw_ue(struct mtk_vcu_hevc_ctx *ctx)
{
	return hevc_rd(ctx, HEVC_BLK_HEVCVLD, 0x98);
}

static inline s32 hevc_hw_se(struct mtk_vcu_hevc_ctx *ctx)
{
	return (s32)hevc_rd(ctx, HEVC_BLK_HEVCVLD, 0x9c);
}

static void hevc_hw_reset_bits(struct mtk_vcu_hevc_ctx *ctx)
{
	hevc_wr_mask(ctx, HEVC_BLK_HEVCVLD, 0x88, 0x100, 0x100);
	hevc_wr_mask(ctx, HEVC_BLK_HEVCVLD, 0x88, 0, 0x100);
}

static void hevc_hw_trailing_bits(struct mtk_vcu_hevc_ctx *ctx)
{
	u32 v = hevc_rd(ctx, HEVC_BLK_HEVCVLD, 0x84);
	u32 x = (v & 0x7ff) >> 8;

	if (x == 0)
		(void)hevc_rd(ctx, HEVC_BLK_HEVCVLD, 0x20);
	else
		hevc_hw_skip(ctx, 8 - x);
}

static int hevc_hw_wpt(struct mtk_vcu_hevc_ctx *ctx)
{
	u32 v;
	int n;

	hevc_wr(ctx, HEVC_BLK_HEVCVLD, 0x94, 1);
	for (n = 0; n < 200000; n++) {
		v = hevc_rd(ctx, HEVC_BLK_HEVCVLD, 0x94);
		if (!(v & 1))
			return 0;
		cpu_relax();
	}
	return -ETIMEDOUT;
}

/* ------------------------------------------------------------------ */
/* VDEC hardware setup                                                  */
/* ------------------------------------------------------------------ */
static void hevc_hw_reset(struct mtk_vcu_hevc_ctx *ctx)
{
	hevc_wr(ctx, HEVC_BLK_VLD, 0x108, 0x101);
	hevc_wr(ctx, HEVC_BLK_MISC, 0xf4, 0);
	hevc_wr(ctx, HEVC_BLK_VLD, 0x108, 0x101);
	hevc_wr(ctx, HEVC_BLK_MISC, 0xc8, 0xfeff);
	hevc_wr(ctx, HEVC_BLK_MISC, 0xcc, 0x77e30180);
	hevc_wr(ctx, HEVC_BLK_MISC, 0x178, 0xfffdfa60);
	hevc_wr(ctx, HEVC_BLK_MISC, 0x84, 2);
	hevc_wr(ctx, HEVC_BLK_VLD, 0x108, 0);
	hevc_wr(ctx, HEVC_BLK_SYS, 0x18, 1);
	hevc_wr(ctx, HEVC_BLK_MISC, 0xec, 1);
	hevc_wr(ctx, HEVC_BLK_MISC, 0x4, 0x100);
	hevc_wr(ctx, HEVC_BLK_HEVCVLD, 0x84, 1);
}

static int hevc_hw_barrel_init(struct mtk_vcu_hevc_ctx *ctx, u32 len)
{
	u32 start = (u32)ctx->bs.iova;
	u32 end = start + len + 0x200;
	u32 v;
	int i;

	hevc_wr(ctx, HEVC_BLK_VLD, 0xec, 0x10000000);
	hevc_wr(ctx, HEVC_BLK_VLD, 0xb4, start >> 6);
	hevc_wr(ctx, HEVC_BLK_VLD, 0xb8, end >> 6);
	v = hevc_rd(ctx, HEVC_BLK_VLD, 0xf4);
	if ((v & 0x8000) && !(v & 1)) {
		for (i = 0; i < 50000; i++) {
			v = hevc_rd(ctx, HEVC_BLK_VLD, 0xf4);
			if (v & 1)
				break;
		}
	}
	hevc_wr(ctx, HEVC_BLK_VLD, 0xb0, start);
	hevc_wr(ctx, HEVC_BLK_VLD, 0x110, end & ~0x3fU);
	hevc_wr(ctx, HEVC_BLK_VLD, 0x108, 0x100);
	hevc_wr(ctx, HEVC_BLK_VLD, 0x108, 0);
	hevc_wr(ctx, HEVC_BLK_VLD, 0x8c, 0x100000);
	for (i = 0; i < 50000; i++) {
		v = hevc_rd(ctx, HEVC_BLK_VLD, 0xe8);
		if (v & 1)
			break;
	}
	if (!(v & 1))
		return -ETIMEDOUT;
	hevc_wr(ctx, HEVC_BLK_VLD, 0x8c, 0x800000);
	/* Start offset is page aligned (low nibble 0): no unaligned skip. */
	return 0;
}

/* H265_HAL_GetStartCode_PicStart (single VCL NAL at window start) */
static int hevc_hw_find_slice_nal(struct mtk_vcu_hevc_ctx *ctx, u32 *ntype)
{
	u32 v0, v, t;
	int it, n;

	for (it = 0; it < 0x8000; it++) {
		v0 = hevc_rd(ctx, HEVC_BLK_HEVCVLD, 0x00);
		if (v0 != 1 && (v0 & 0xffffff00U) != 0x100U) {
			hevc_wr_mask(ctx, HEVC_BLK_HEVCVLD, 0x84, 0x10, 0x10);
			hevc_wr(ctx, HEVC_BLK_HEVCVLD, 0x94, 0x100);
			for (n = 0; n < 0x20000; n++) {
				t = hevc_rd(ctx, HEVC_BLK_HEVCVLD, 0x94);
				if (!(t & 0x100))
					break;
			}
			if (n == 0x20000)
				return -ETIMEDOUT;
		}
		if (v0 == 1) {
			(void)hevc_rd(ctx, HEVC_BLK_HEVCVLD, 0);
			(void)hevc_rd(ctx, HEVC_BLK_HEVCVLD, 0x20);
		}
		(void)hevc_rd(ctx, HEVC_BLK_HEVCVLD, 0);
		(void)hevc_rd(ctx, HEVC_BLK_HEVCVLD, 0x20);
		(void)hevc_rd(ctx, HEVC_BLK_HEVCVLD, 0);
		v = hevc_rd(ctx, HEVC_BLK_HEVCVLD, 0);
		hevc_hw_skip(ctx, 32);
		t = hevc_rd(ctx, HEVC_BLK_HEVCVLD, 0);
		*ntype = (v & 0x7fff) >> 9;
		if (*ntype > 0x1f || t > 0x7fffffffU)
			return 0;
	}
	return -EINVAL;
}

/* ------------------------------------------------------------------ */
/* Slice header parsing through the HEVCVLD hardware bitreader         */
/* ------------------------------------------------------------------ */
static int hevc_parse_rps_hw(struct mtk_vcu_hevc_ctx *ctx,
			     const struct hevc_sps *sps,
			     struct hevc_rps *rps)
{
	int i, idx = 0, dp = 0;
	u32 num_neg, num_pos;

	/* Only inline, non-inter RPS (sps num_st_rps == 0). */
	if (sps->num_st_rps)
		return -EOPNOTSUPP;
	num_neg = hevc_hw_ue(ctx);
	num_pos = hevc_hw_ue(ctx);
	if (num_neg > HEVC_MAX_RPS || num_pos > HEVC_MAX_RPS ||
	    num_neg + num_pos > HEVC_MAX_RPS)
		return -EINVAL;
	rps->num_neg = num_neg;
	rps->num_pos = num_pos;
	rps->total = num_neg + num_pos;
	for (i = 0; i < (int)num_neg; i++) {
		u32 m = hevc_hw_ue(ctx);
		u32 used = hevc_hw_flag(ctx);

		dp -= (int)(m + 1);
		rps->pics[idx].delta_poc = dp;
		rps->pics[idx].used = used;
		if (used)
			rps->used_count++;
		idx++;
	}
	dp = 0;
	for (i = 0; i < (int)num_pos; i++) {
		u32 m = hevc_hw_ue(ctx);
		u32 used = hevc_hw_flag(ctx);

		dp += (int)(m + 1);
		rps->pics[idx].delta_poc = dp;
		rps->pics[idx].used = used;
		if (used)
			rps->used_count++;
		idx++;
	}
	return 0;
}

static int hevc_parse_slice_hdr_hw(struct mtk_vcu_hevc_ctx *ctx,
				   struct hevc_slice_hdr *sh,
				   const struct hevc_sps **out_sps,
				   const struct hevc_pps **out_pps)
{
	const struct hevc_pps *pps;
	const struct hevc_sps *sps;
	u32 pps_id, i, ctb_count;
	int bits, ret;

	memset(sh, 0, sizeof(*sh));
	sh->nal_type = ctx->pending_nal_type;
	sh->temporal_id = ctx->pending_temporal_id;
	sh->is_idr = (sh->nal_type == 19 || sh->nal_type == 20);
	sh->is_irap = (sh->nal_type >= 16 && sh->nal_type <= 23);
	sh->is_ref = (sh->nal_type >= 16 && sh->nal_type <= 23) ||
		     (sh->nal_type < 10 && (sh->nal_type & 1));
	sh->five_minus_max_merge = 5;
	sh->collocated_from_l0 = 1;

	hevc_hw_reset_bits(ctx);
	sh->first_slice = hevc_hw_flag(ctx);
	if (sh->is_irap)
		sh->no_output = hevc_hw_flag(ctx);
	pps_id = hevc_hw_ue(ctx);
	if (pps_id > 63 || !ctx->pps[pps_id].valid)
		return -EINVAL;
	sh->pps_id = pps_id;
	pps = &ctx->pps[pps_id];
	if (pps->sps_id > 15 || !ctx->sps[pps->sps_id].valid)
		return -EINVAL;
	sps = &ctx->sps[pps->sps_id];
	*out_pps = pps;
	*out_sps = sps;

	if (!sh->first_slice) {
		if (pps->dep)
			sh->dependent = hevc_hw_flag(ctx);
		ctb_count = sps->cols * sps->rows;
		bits = 0;
		while ((1U << bits) < ctb_count)
			bits++;
		sh->seg_addr = hevc_hw_bits(ctx, bits);
	}
	if (!sh->dependent) {
		for (i = 0; i < pps->extra; i++)
			(void)hevc_hw_flag(ctx);
		sh->slice_type_raw = hevc_hw_ue(ctx);
		if (sh->slice_type_raw > 2)
			sh->slice_type = sh->is_irap ? 2 : 0;
		else
			sh->slice_type = sh->slice_type_raw;
		{
			u32 log2ctbs = 0;

			while ((1U << log2ctbs) < sps->cols * sps->rows)
				log2ctbs++;
			sh->bc_word = (sh->is_idr ? 0x80000000U : 0) |
				((sh->slice_type & 3) << 28) |
				((sh->dependent & 1) << 30) |
				((log2ctbs & 0x1f) << 20);
			if (sh->first_slice)
				hevc_wr(ctx, HEVC_BLK_HEVCVLD, 0xbc,
					sh->bc_word);
		}
		if (pps->outflag)
			sh->pic_output = hevc_hw_flag(ctx);
		else
			sh->pic_output = 1;
		if (sps->separate) {
			/* unsupported, but keep bit position right */
			(void)hevc_hw_bits(ctx, 2);
		}
		if (!sh->is_idr) {
			int lsb, msb, maxpoc;

			sh->poc_lsb = hevc_hw_bits(ctx,
					sps->log2_poc_minus4 + 4);
			lsb = (int)sh->poc_lsb;
			maxpoc = 1 << (sps->log2_poc_minus4 + 4);
			msb = 0;
			if (ctx->have_prev) {
				int pl = ctx->prev_poc_lsb;
				int pm = ctx->prev_poc_msb;

				if (lsb < pl && (pl - lsb) >= maxpoc / 2)
					msb = pm + maxpoc;
				else if (lsb > pl &&
					 (lsb - pl) > maxpoc / 2)
					msb = pm - maxpoc;
				else
					msb = pm;
			}
			if (sh->nal_type >= 16 && sh->nal_type <= 18)
				msb = 0;
			if (sh->nal_type == 21 && ctx->first_irap)
				msb = 0;
			sh->poc_msb = msb;
			sh->poc = msb + lsb;

			sh->st_rps_sps_flag = hevc_hw_flag(ctx);
			if (sh->st_rps_sps_flag)
				return -EOPNOTSUPP;
			ret = hevc_parse_rps_hw(ctx, sps, &sh->rps);
			if (ret)
				return ret;
			if (sps->long_term_en)
				return -EOPNOTSUPP;
			if (sps->temporal_mvp)
				sh->temporal_mvp_enable = hevc_hw_flag(ctx);
		} else {
			sh->poc = 0;
			sh->poc_msb = 0;
			sh->poc_lsb = 0;
		}
		if (sps->sao) {
			sh->sao_luma = hevc_hw_flag(ctx);
			sh->sao_chroma = hevc_hw_flag(ctx);
		}
		if (sh->is_idr)
			sh->temporal_mvp_enable = 0;
		if (sh->slice_type != 2) {
			u32 override;

			override = hevc_hw_flag(ctx);
			if (override) {
				sh->num_ref_l0 = hevc_hw_ue(ctx) + 1;
				if (sh->slice_type == 0)
					sh->num_ref_l1 = hevc_hw_ue(ctx) + 1;
				else
					sh->num_ref_l1 = 0;
			} else {
				sh->num_ref_l0 = pps->num_ref_l0_def + 1;
				sh->num_ref_l1 = (sh->slice_type == 0) ?
					pps->num_ref_l1_def + 1 : 0;
			}
			if (sh->num_ref_l0 > 15 || sh->num_ref_l1 > 15)
				return -EINVAL;
			if (sh->first_slice) {
				u32 c4v = ((sh->num_ref_l0 - 1) & 0xf) |
					  (((sh->num_ref_l1 - 1) & 0xf) << 4);

				hevc_wr(ctx, HEVC_BLK_HEVCVLD, 0xc4, c4v);
			}
			if (sh->slice_type == 0)
				sh->mvd_l1_zero = hevc_hw_flag(ctx);
			if (pps->cabac_init_present)
				sh->cabac_init = hevc_hw_flag(ctx);
			if (sh->temporal_mvp_enable) {
				if (sh->slice_type == 0)
					sh->collocated_from_l0 =
						hevc_hw_flag(ctx);
				else
					sh->collocated_from_l0 = 1;
				{
					u32 cnt = sh->collocated_from_l0 ?
						sh->num_ref_l0 : sh->num_ref_l1;

					sh->collocated_ref = (cnt > 1) ?
						(hevc_hw_ue(ctx) & 0xf) : 0;
				}
			}
			if ((pps->weighted_pred && sh->slice_type == 1) ||
			    (pps->weighted_bipred && sh->slice_type == 0)) {
				ret = hevc_hw_wpt(ctx);
				if (ret)
					return ret;
			}
			if (sh->slice_type != 2)
				sh->five_minus_max_merge = hevc_hw_ue(ctx);
		}
		sh->slice_qp = 26 + pps->init_qp_minus26 +
			       hevc_hw_se(ctx);
		if (pps->slice_chroma_qp_offsets) {
			sh->slice_cb_delta = hevc_hw_se(ctx);
			sh->slice_cr_delta = hevc_hw_se(ctx);
		}
		if (pps->deblock_control) {
			if (pps->deblock_override)
				sh->deblock_override = hevc_hw_flag(ctx);
			if (sh->deblock_override) {
				sh->deblock_disable = hevc_hw_flag(ctx);
				if (!sh->deblock_disable) {
					sh->beta = hevc_hw_se(ctx);
					sh->tc = hevc_hw_se(ctx);
				}
			} else {
				sh->deblock_disable = pps->deblock_disable;
				sh->beta = pps->beta;
				sh->tc = pps->tc;
			}
		}
		if (pps->loop_filter_across_slices &&
		    (sh->sao_luma || sh->sao_chroma ||
		     !sh->deblock_disable))
			sh->loop_filter_across_slices = hevc_hw_flag(ctx);
		if (pps->tiles || pps->wpp) {
			sh->num_entry_points = hevc_hw_ue(ctx);
			if (sh->num_entry_points > 512)
				return -EINVAL;
			if (sh->num_entry_points) {
				u32 off_len = hevc_hw_ue(ctx) + 1;

				if (off_len > 32)
					return -EINVAL;
				for (i = 0; i < sh->num_entry_points; i++)
					(void)hevc_hw_bits(ctx, off_len);
			}
		}
		if (pps->slice_hdr_ext_present) {
			sh->slice_hdr_ext_len = hevc_hw_ue(ctx);
			if (sh->slice_hdr_ext_len > 256)
				return -EINVAL;
			for (i = 0; i < sh->slice_hdr_ext_len; i++)
				(void)hevc_hw_bits(ctx, 8);
		}
	}
	hevc_hw_trailing_bits(ctx);
	return 0;
}

/* ------------------------------------------------------------------ */
/* DPB / reference lists                                               */
/* ------------------------------------------------------------------ */
static struct hevc_dpb_entry *hevc_dpb_find(struct mtk_vcu_hevc_ctx *ctx,
					     int poc)
{
	int i;

	for (i = 0; i < HEVC_DPB_MAX; i++)
		if (ctx->dpb[i].used && ctx->dpb[i].poc == poc)
			return &ctx->dpb[i];
	return NULL;
}

static void hevc_dpb_flush(struct mtk_vcu_hevc_ctx *ctx)
{
	memset(ctx->dpb, 0, sizeof(ctx->dpb));
}

static int hevc_build_ref_lists(struct mtk_vcu_hevc_ctx *ctx,
				struct hevc_slice_hdr *sh,
				struct hevc_dpb_entry *l0[], int *n0,
				struct hevc_dpb_entry *l1[], int *n1)
{
	struct hevc_dpb_entry *neg[HEVC_MAX_RPS];
	struct hevc_dpb_entry *pos[HEVC_MAX_RPS];
	int nn = 0, np = 0, i, k;

	for (i = 0; i < sh->rps.total; i++) {
		int ref_poc;
		struct hevc_dpb_entry *d;

		if (!sh->rps.pics[i].used)
			continue;
		ref_poc = sh->poc + sh->rps.pics[i].delta_poc;
		d = hevc_dpb_find(ctx, ref_poc);
		if (!d) {
			dev_err(ctx->dma_dev,
				"hevc: ref POC %d (cur %d delta %d) missing\n",
				ref_poc, sh->poc,
				sh->rps.pics[i].delta_poc);
			return -ENOENT;
		}
		if (sh->rps.pics[i].delta_poc < 0)
			neg[nn++] = d;
		else
			pos[np++] = d;
	}
	k = 0;
	for (i = 0; i < nn && k < HEVC_MAX_LIST; i++)
		l0[k++] = neg[i];
	for (i = 0; i < np && k < HEVC_MAX_LIST; i++)
		l0[k++] = pos[i];
	*n0 = k;
	k = 0;
	for (i = 0; i < np && k < HEVC_MAX_LIST; i++)
		l1[k++] = pos[i];
	for (i = 0; i < nn && k < HEVC_MAX_LIST; i++)
		l1[k++] = neg[i];
	*n1 = k;
	return 0;
}

static void hevc_dpb_prune_and_add(struct mtk_vcu_hevc_ctx *ctx,
				   struct hevc_slice_hdr *sh,
				   u32 slot, u64 cur_y, u64 cur_c,
				   u64 cur_mv)
{
	struct hevc_dpb_entry nd[HEVC_DPB_MAX];
	int n = 0, i, k;

	memset(nd, 0, sizeof(nd));
	for (i = 0; i < HEVC_DPB_MAX; i++) {
		bool keep = false;

		if (!ctx->dpb[i].used)
			continue;
		for (k = 0; k < sh->rps.total; k++) {
			if (ctx->dpb[i].poc ==
			    sh->poc + sh->rps.pics[k].delta_poc) {
				keep = true;
				break;
			}
		}
		if (keep && n < HEVC_DPB_MAX)
			nd[n++] = ctx->dpb[i];
	}
	if (sh->is_ref && n < HEVC_DPB_MAX) {
		nd[n].used = true;
		nd[n].poc = sh->poc;
		nd[n].slot = slot;
		nd[n].y_iova = cur_y;
		nd[n].c_iova = cur_c;
		nd[n].mv_iova = cur_mv;
		n++;
	}
	memcpy(ctx->dpb, nd, sizeof(nd));
}

/* ------------------------------------------------------------------ */
/* Register setup                                                       */
/* ------------------------------------------------------------------ */
static u32 hevc_ceil_loop(u32 x, u32 step)
{
	u32 val = 0, i = 1, c;

	do {
		c = i & 0xff;
		i++;
		val += step;
	} while ((1U << c) < x);
	return val;
}

static void hevc_set_ref_pic_list_regs(struct mtk_vcu_hevc_ctx *ctx,
				       struct hevc_slice_hdr *sh,
				       struct hevc_dpb_entry *l0[], int n0,
				       struct hevc_dpb_entry *l1[], int n1,
				       u64 cur_y, u64 cur_c, u64 cur_mv)
{
	u32 i;

	hevc_wr(ctx, HEVC_BLK_MC, 0xa60, 0);
	/* SetJumpModeReg: no long-term; 8-bit/UFO off */
	hevc_wr_mask(ctx, HEVC_BLK_PP, 0xb80, 0, 4);
	hevc_wr_mask(ctx, HEVC_BLK_UFO, 0xc, 0, 1);

	/* Error-concealment default fill (fbuf chosen by vendor). */
	for (i = 0; i < HEVC_MAX_LIST; i++) {
		hevc_wr(ctx, HEVC_BLK_MC, 0x4dc + i * 4, (u32)cur_y);
		hevc_wr(ctx, HEVC_BLK_MC, 0x45c + i * 4, (u32)cur_y);
		hevc_wr(ctx, HEVC_BLK_MC, 0xbe0 + i * 4, (u32)cur_c);
		hevc_wr(ctx, HEVC_BLK_MC, 0xc60 + i * 4, (u32)cur_c);
		hevc_wr(ctx, HEVC_BLK_HEVCMV, 0x00 + i * 4,
			(u32)(cur_mv >> 4));
		hevc_wr(ctx, HEVC_BLK_HEVCMV, 0x40 + i * 4,
			(u32)(cur_mv >> 4));
	}
	hevc_wr(ctx, HEVC_BLK_HEVCVLD, 0xe0, 0xfffef7fb);
	hevc_wr(ctx, HEVC_BLK_HEVCVLD, 0xd0, ctx->pending_len + 5);
	hevc_wr_mask(ctx, HEVC_BLK_HEVCVLD, 0x2ac,
		     0x80000000, 0x80000000);
	hevc_wr(ctx, HEVC_BLK_HEVCVLD, 0xd4, 0x04011d01);
	hevc_wr(ctx, HEVC_BLK_PP, 0x40, 0xf011);
	hevc_wr(ctx, HEVC_BLK_HEVCMV, 0x210, 0);
	hevc_wr(ctx, HEVC_BLK_HEVCMV, 0x320,
		sh->slice_type == 1 ? 1 : 0);
	hevc_wr(ctx, HEVC_BLK_HEVCMV, 0x324, 0);

	if (n0 > 0) {
		for (i = 0; i < HEVC_MAX_LIST; i++) {
			struct hevc_dpb_entry *e = l0[i % n0];
			int d = sh->poc - e->poc;
			u32 meta;

			if (d < -128)
				d = -128;
			else if (d > 127)
				d = 127;
			meta = ((((e->slot & 0x1f) + 1) & 0x1f) << 8) |
			       ((u32)d & 0xff);
			hevc_wr(ctx, HEVC_BLK_HEVCMV, 0x338 + i * 4, meta);
		}
	}
	if (n1 > 0) {
		for (i = 0; i < HEVC_MAX_LIST; i++) {
			struct hevc_dpb_entry *e = l1[i % n1];
			int d = sh->poc - e->poc;
			u32 meta;

			if (d < -128)
				d = -128;
			else if (d > 127)
				d = 127;
			meta = ((((e->slot & 0x1f) + 1) & 0x1f) << 8) |
			       ((u32)d & 0xff);
			hevc_wr(ctx, HEVC_BLK_HEVCMV, 0x378 + i * 4, meta);
		}
	}
	hevc_wr(ctx, HEVC_BLK_HEVCMV, 0x20c, (u32)(cur_mv >> 4));
	hevc_wr_mask(ctx, HEVC_BLK_MC, 0xb5c, 1, 1);
	if (n0 > 0) {
		for (i = 0; i < HEVC_MAX_LIST; i++) {
			struct hevc_dpb_entry *e = l0[i % n0];

			hevc_wr(ctx, HEVC_BLK_HEVCMV, 0x00 + i * 4,
				(u32)(e->mv_iova >> 4));
			hevc_wr(ctx, HEVC_BLK_MC, 0x45c + i * 4,
				(u32)e->y_iova);
			hevc_wr(ctx, HEVC_BLK_MC, 0xbe0 + i * 4,
				(u32)e->c_iova);
		}
	}
	if (n1 > 0) {
		for (i = 0; i < HEVC_MAX_LIST; i++) {
			struct hevc_dpb_entry *e = l1[i % n1];

			hevc_wr(ctx, HEVC_BLK_HEVCMV, 0x40 + i * 4,
				(u32)(e->mv_iova >> 4));
			hevc_wr(ctx, HEVC_BLK_MC, 0x4dc + i * 4,
				(u32)e->y_iova);
			hevc_wr(ctx, HEVC_BLK_MC, 0xc60 + i * 4,
				(u32)e->c_iova);
		}
	}
}

static void hevc_set_pic_info_regs(struct mtk_vcu_hevc_ctx *ctx,
				   const struct hevc_sps *sps,
				   u64 cur_y, u64 cur_c)
{
	u32 bw = ctx->cfg_bw;
	u32 bh = ctx->cfg_bh;
	bool tenbit = sps->bd_luma_minus8 != 0 ||
		      sps->bd_chroma_minus8 != 0;

	hevc_wr_mask(ctx, HEVC_BLK_MC, 0xaf8, 0x100, 0x100);
	hevc_wr(ctx, HEVC_BLK_MC, 0x208, sps->width);
	hevc_wr(ctx, HEVC_BLK_MC, 0x20c, sps->height);
	hevc_wr(ctx, HEVC_BLK_MC, 0x980, bw >> 4);
	hevc_wr(ctx, HEVC_BLK_MC, 0x220, 1);
	hevc_wr(ctx, HEVC_BLK_MC, 0x224, (u32)(cur_y >> 9));
	hevc_wr(ctx, HEVC_BLK_MC, 0x228, (u32)(cur_c >> 8));
	hevc_wr(ctx, HEVC_BLK_MC, 0x22c, bw >> 4);
	hevc_wr(ctx, HEVC_BLK_MC, 0x238, 3);
	hevc_wr(ctx, HEVC_BLK_MC, 0x250, 1);
	hevc_wr(ctx, HEVC_BLK_MC, 0x260, (bw >> 4) - 1);
	hevc_wr(ctx, HEVC_BLK_MC, 0x264, (bh >> 4) - 1);
	hevc_wr(ctx, HEVC_BLK_MC, 0xcec, tenbit ? 1 : 0);
	hevc_wr(ctx, HEVC_BLK_PP, 0xb8c, tenbit ? 1 : 0);
	hevc_wr(ctx, HEVC_BLK_PP, 0xb90, tenbit ? 1 : 0);
}

static void hevc_set_shdr_regs(struct mtk_vcu_hevc_ctx *ctx,
			       struct hevc_slice_hdr *sh,
			       const struct hevc_sps *sps,
			       const struct hevc_pps *pps)
{
	u32 bc = sh->bc_word, c0, c4, c8, cc;

	c0 = (((sh->sao_luma & sh->first_slice) & 1) << 5) |
	     (((sh->sao_chroma & sh->first_slice) & 1) << 6) |
	     ((sh->cabac_init & 1) << 7) |
	     (((u32)sh->slice_qp & 0x7f) << 8) |
	     ((((u32)sh->slice_cb_delta +
		(u32)pps->cb_qp_offset) & 0x1f) << 16) |
	     ((((u32)sh->slice_cr_delta +
		(u32)pps->cr_qp_offset) & 0x1f) << 24);

	c4 = (((sh->num_ref_l0 - 1) & 0xf)) |
	     ((((sh->num_ref_l1 - 1) & 0xf) << 4)) |
	     ((sh->collocated_ref & 0xf) << 8) |
	     ((((u32)(5 - (int)sh->five_minus_max_merge)) & 7) << 12) |
	     (((u32)sh->beta & 0x1f) << 16) |
	     (((u32)sh->tc & 0x1f) << 21) |
	     ((sh->temporal_mvp_enable & 1) << 26) |
	     ((sh->collocated_from_l0 & 1) << 27) |
	     ((sh->mvd_l1_zero & 1) << 28) |
	     ((sh->loop_filter_across_slices & 1) << 29) |
	     ((sh->deblock_disable & 1) << 30);

	c8 = ((u32)sh->rps.total & 0x3f) << 8;

	cc = (u32)sh->rps.used_count;
	{
		u32 cnt = cc;
		u32 acc = (cnt > 1) ? 0x10 - 0x10 : (u32)-0x10;
		u32 t = cnt - (cnt > 1);

		do {
			acc += 0x10;
			t >>= 1;
		} while (t != 0);
		cc = (acc & 0x70) + (cnt & 0xf);
	}
	hevc_wr(ctx, HEVC_BLK_HEVCVLD, 0xbc, bc);
	hevc_wr(ctx, HEVC_BLK_HEVCVLD, 0xc0, c0);
	hevc_wr(ctx, HEVC_BLK_HEVCVLD, 0xc4, c4);
	hevc_wr(ctx, HEVC_BLK_HEVCVLD, 0xc8, c8);
	hevc_wr(ctx, HEVC_BLK_HEVCVLD, 0xcc, cc);
	hevc_wr(ctx, HEVC_BLK_HEVCVLD, 0xf4,
		((sh->nal_type & 0x3f) << 8) | 0xffff0015U);
}

static void hevc_set_sps_regs(struct mtk_vcu_hevc_ctx *ctx,
			      const struct hevc_sps *sps,
			      const struct hevc_pps *pps)
{
	u32 log2ctu = sps->log2_min_cb_minus3 + sps->log2_diff_max_min_cb + 3;
	u32 a0, a4, a8;

	hevc_wr(ctx, HEVC_BLK_VLDTOP, 0x68,
		((sps->rows - 1) & 0xfff) << 16 |
		((sps->cols - 1) & 0xfff));
	hevc_wr(ctx, HEVC_BLK_VLDTOP, 0x70,
		(sps->height << 16) | (sps->width & 0xffff));
	hevc_wr(ctx, HEVC_BLK_VLDTOP, 0x94,
		((sps->rows & 0xfff) << 16) | (sps->cols & 0xfff));
	hevc_wr(ctx, HEVC_BLK_VLDTOP, 0x100,
		(sps->bd_luma_minus8 & 0xf) |
		((sps->bd_chroma_minus8 & 0xf) << 4));

	a0 = (sps->chroma & 3) |
	     ((sps->pcm & 1) << 2) |
	     ((pps->lists_mod & 1) << 3) |
	     ((sps->amp & 1) << 4) |
	     ((sps->sao & 1) << 5) |
	     ((sps->pcm_loop_filter_disable & 1) << 6) |
	     ((sps->temporal_mvp & 1) << 7) |
	     ((sps->pcm_bd_luma & 0xf) << 8) |
	     ((sps->pcm_bd_chroma & 0xf) << 12) |
	     ((sps->num_lt_sps & 0x3f) << 16) |
	     ((sps->long_term_en & 1) << 22) |
	     ((sps->num_st_rps & 0x7f) << 24);
	a4 = (hevc_ceil_loop(sps->num_lt_sps & 0x3f, 0x1000) & 0x7000) |
	     (hevc_ceil_loop(sps->num_st_rps & 0x7f, 0x100) & 0x700) |
	     (((sps->log2_poc_minus4 + 4) & 0x1f)) |
	     ((sps->strong_intra & 1) << 16);
	a8 = ((sps->log2_min_pcm_minus3 * 0x10000 + 0x30000) & 0x70000) +
	     ((sps->log2_min_cb_minus3 + 3) & 7) +
	     (((((sps->log2_min_tb_minus2 + sps->log2_diff_max_min_tb) *
		  0x1000 + 0x2000) & 0x7000) |
	       ((log2ctu & 7) << 4))) +
	     (((sps->log2_min_tb_minus2 * 0x100 + 0x200) & 0x700) |
	      ((sps->log2_pcm_cb & 7) << 20) |
	      ((sps->max_hier_inter * 0x1000000 + 0x7000000) & 0x7000000) |
	      ((sps->max_hier_intra * 0x10000000 + 0x70000000) & 0x70000000));
	hevc_wr(ctx, HEVC_BLK_HEVCVLD, 0xa0, a0);
	hevc_wr(ctx, HEVC_BLK_HEVCVLD, 0xa4, a4);
	hevc_wr(ctx, HEVC_BLK_HEVCVLD, 0xa8, a8);
}

static void hevc_set_pps_regs(struct mtk_vcu_hevc_ctx *ctx,
			      const struct hevc_sps *sps,
			      const struct hevc_pps *pps)
{
	u32 log2ctu = sps->log2_min_cb_minus3 + sps->log2_diff_max_min_cb + 3;
	u32 ac, b0, b4, b8;

	ac = (pps->sign_data_hiding & 1) |
	     ((pps->cabac_init_present & 1) << 1) |
	     ((pps->constrained_intra & 1) << 2) |
	     ((pps->transform_skip & 1) << 3) |
	     ((pps->weighted_pred & 1) << 4) |
	     ((pps->weighted_bipred & 1) << 5) |
	     ((pps->outflag & 1) << 6) |
	     ((pps->transquant_bypass & 1) << 7) |
	     ((pps->dep & 1) << 8) |
	     ((pps->wpp & 1) << 9) |
	     ((pps->slice_hdr_ext_present & 1) << 11) |
	     ((pps->num_ref_l0_def & 0xf) << 16) |
	     ((pps->num_ref_l1_def & 0xf) << 20) |
	     ((((u32)pps->log2_parallel_merge_minus2 + 2) & 7) << 24) |
	     ((pps->extra & 7) << 28);
	b0 = ((((u32)pps->init_qp_minus26 + 26) & 0x7f) << 8) |
	     (pps->cu_qp_delta & 1) |
	     ((pps->slice_chroma_qp_offsets & 1) << 1) |
	     (((log2ctu - pps->diff_cu_qp_delta_depth) & 7) << 4) |
	     (((u32)pps->cb_qp_offset & 0x1f) << 16) |
	     (((u32)pps->cr_qp_offset & 0x1f) << 24);
	b4 = (pps->tiles & 1) |
	     ((pps->num_tile_cols_minus1 & 0x1f) << 8) |
	     ((pps->num_tile_rows_minus1 & 0x1f) << 16) |
	     ((pps->loop_filter_across_tiles & 1) << 24);
	b8 = (pps->loop_filter_across_slices & 1) |
	     ((pps->deblock_control & 1) << 1) |
	     ((pps->deblock_override & 1) << 2) |
	     ((pps->deblock_disable & 1) << 3) |
	     (((u32)pps->beta & 0x1f) << 4) |
	     (((u32)pps->tc & 0x1f) << 9);

	hevc_wr(ctx, HEVC_BLK_HEVCVLD, 0xac, ac);
	hevc_wr(ctx, HEVC_BLK_HEVCVLD, 0xb0, b0);
	hevc_wr(ctx, HEVC_BLK_HEVCVLD, 0xb4, b4);
	hevc_wr(ctx, HEVC_BLK_HEVCVLD, 0xb8, b8);
}

static void hevc_set_tiles_regs(struct mtk_vcu_hevc_ctx *ctx)
{
	static const u16 offs1[] = {
		0x140, 0x144, 0x148, 0x14c, 0x150, 0x154, 0x158, 0x15c,
		0x160, 0x164, 0x168, 0x16c, 0x170, 0x174, 0x178, 0x17c,
	};
	static const u16 offs2[] = {
		0x180, 0x184, 0x188, 0x18c, 0x190, 0x194, 0x198, 0x19c,
		0x1a0, 0x1a4, 0x1a8, 0x1ac, 0x1b0, 0x1b4, 0x1b8, 0x1bc,
	};
	u32 i;

	for (i = 0; i < ARRAY_SIZE(offs1); i++)
		hevc_wr(ctx, HEVC_BLK_HEVCVLD, offs1[i],
			offs1[i] == 0x140 ? 0x200 : 0);
	hevc_wr(ctx, HEVC_BLK_HEVCVLD, 0x1c0, 0);
	for (i = 0; i < ARRAY_SIZE(offs2); i++)
		hevc_wr(ctx, HEVC_BLK_HEVCVLD, offs2[i],
			offs2[i] == 0x180 ? 0x80 : 0);
	hevc_wr(ctx, HEVC_BLK_HEVCVLD, 0x1d0, 0);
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

static int sw_peek_hevc_pps_id(const u8 *nal, int len, u32 nal_type,
			       u32 *pps_id)
{
	u8 tmp[64];
	int n = min_t(int, len, (int)sizeof(tmp) - 1);
	int ulen, pos = 0;
	struct hevc_rb b;

	if (len < 2 || n <= 0)
		return -EINVAL;
	ulen = rbsp_unescape(nal, n, tmp);
	b.d = tmp;
	b.nbits = ulen * 8;
	b.pos = 0;
	b.err = 0;
	(void)rb_bits(&b, 1);	/* first_slice_segment_in_pic_flag */
	if (nal_type >= 16 && nal_type <= 23)
		(void)rb_bits(&b, 1);
	*pps_id = rb_ue(&b);
	(void)pos;
	return 0;
}

static int hevc_setup_buffers(struct mtk_vcu_hevc_ctx *ctx, u32 bw, u32 bh)
{
	u32 mv_size;
	int i, ret;

	if (ctx->configured && ctx->cfg_bw == bw && ctx->cfg_bh == bh)
		return 0;
	for (i = 0; i < HEVC_WORK_COUNT; i++)
		hevc_buf_free(ctx->dma_dev, &ctx->mv[i]);
	ctx->configured = false;
	mv_size = ((bw & ~0xfU) * 4 * (bh >> 4)) + 0x200;
	if (mv_size < 0x20000)
		mv_size = 0x20000;
	mv_size = PAGE_ALIGN(mv_size + 0x1000);
	for (i = 0; i < HEVC_WORK_COUNT; i++) {
		ret = hevc_buf_alloc(ctx->dma_dev, &ctx->mv[i], mv_size);
		if (ret) {
			while (--i >= 0)
				hevc_buf_free(ctx->dma_dev, &ctx->mv[i]);
			return ret;
		}
	}
	ctx->cfg_bw = bw;
	ctx->cfg_bh = bh;
	ctx->cfg_luma = bw * bh;
	ctx->configured = true;
	return 0;
}

int mtk_vcu_hevc_ctx_parse(struct mtk_vcu_hevc_ctx *ctx,
			   const u8 *data, size_t len,
			   struct hevc_pic_info *info)
{
	size_t pos = 0;
	bool found_slice = false;
	u32 pps_id_used = 0;
	bool have_pps_id = false;

	memset(info, 0, sizeof(*info));
	ctx->pending_valid = false;
	while (pos + 3 <= len) {
		size_t sc, nstart, nend, j;
		int sclen;
		u8 hdr0, hdr1;
		u32 nt;
		size_t payload_len;

		if (find_next_start(data, len, pos, &sc, &sclen))
			break;
		nstart = sc + sclen;
		if (nstart + 2 > len)
			break;
		hdr0 = data[nstart];
		hdr1 = data[nstart + 1];
		nt = (hdr0 >> 1) & 0x3f;
		nend = len;
		for (j = nstart + 2; j + 3 <= len; j++) {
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
		payload_len = nend - (nstart + 2);
		if (nt == 33) {
			struct hevc_sps s;

			if (!hevc_parse_sps(data + nstart + 2,
					   (int)payload_len, &s))
				ctx->sps[s.sps_id] = s;
		} else if (nt == 34) {
			struct hevc_pps p;

			if (!hevc_parse_pps(data + nstart + 2,
					   (int)payload_len, &p))
				ctx->pps[p.pps_id] = p;
		} else if (nt < 32 && !found_slice) {
			size_t span = nend - sc;
			u8 *dst = ctx->bs.vaddr;
			u32 pps_id = 0;

			if (!dst || span + 0x400 > ctx->bs.size)
				return -EINVAL;
			if (!sw_peek_hevc_pps_id(data + nstart + 2,
						(int)payload_len, nt,
						&pps_id)) {
				pps_id_used = pps_id;
				have_pps_id = true;
			}
			memcpy(dst, data + sc, span);
			memset(dst + span, 0, 0x400);
			hevc_dcache_clean((unsigned long)dst,
					  (unsigned long)dst + span + 0x400);
			dma_sync_sgtable_for_device(ctx->dma_dev,
						    &ctx->bs.sgt,
						    DMA_BIDIRECTIONAL);
			ctx->pending_len = (u32)span;
			ctx->pending_nal_type = nt;
			ctx->pending_temporal_id = (hdr1 & 7) - 1;
			found_slice = true;
		}
		pos = nend;
	}
	if (!found_slice) {
		info->no_slice = true;
		return 0;
	}
	{
		const struct hevc_pps *pps = NULL;
		const struct hevc_sps *sps = NULL;

		if (have_pps_id && pps_id_used < 64 &&
		    ctx->pps[pps_id_used].valid)
			pps = &ctx->pps[pps_id_used];
		if (!pps) {
			int i;

			for (i = 0; i < 64; i++)
				if (ctx->pps[i].valid) {
					pps = &ctx->pps[i];
					break;
				}
		}
		if (!pps || pps->sps_id > 15 ||
		    !ctx->sps[pps->sps_id].valid)
			return -EINVAL;
		sps = &ctx->sps[pps->sps_id];
		info->width = sps->disp_width;
		info->height = sps->disp_height;
		info->bw = ALIGN(sps->width, 64);
		info->bh = ALIGN(sps->height, 64);
		info->bit_depth = 8 + sps->bd_luma_minus8;
		ctx->pending_valid = true;
		if (hevc_setup_buffers(ctx, info->bw, info->bh))
			return -ENOMEM;
	}
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_vcu_hevc_ctx_parse);

/* ------------------------------------------------------------------ */
/* Decode execution                                                     */
/* ------------------------------------------------------------------ */
int mtk_vcu_hevc_ctx_decode(struct mtk_vcu_hevc_ctx *ctx,
			    u64 cur_y_iova, u32 slot,
			    struct hevc_frame_result *res)
{
	struct hevc_slice_hdr sh;
	const struct hevc_sps *sps = NULL;
	const struct hevc_pps *pps = NULL;
	struct hevc_dpb_entry *l0[HEVC_MAX_LIST], *l1[HEVC_MAX_LIST];
	int n0 = 0, n1 = 0, ret;
	u64 cur_c, cur_mv;
	u32 nal_type;
	bool tenbit;

	if (!ctx->pending_valid || slot >= HEVC_WORK_COUNT ||
	    !ctx->configured)
		return -EINVAL;
	cur_mv = ctx->mv[slot].iova;

	dma_sync_sgtable_for_device(ctx->dma_dev, &ctx->bs.sgt,
				    DMA_BIDIRECTIONAL);
	ret = mtk_vcu_kensure_power(ctx->vcu);
	if (ret)
		return ret;
	mtk_vcu_kclear_irq(ctx->vcu);

	hevc_hw_reset(ctx);
	ret = hevc_hw_barrel_init(ctx, ctx->pending_len);
	if (ret)
		return ret;
	ret = hevc_hw_find_slice_nal(ctx, &nal_type);
	if (ret)
		return ret;
	ret = hevc_parse_slice_hdr_hw(ctx, &sh, &sps, &pps);
	if (ret) {
		dev_err(ctx->dma_dev, "hevc: slice hdr parse failed %d\n", ret);
		return ret;
	}
	tenbit = sps->bd_luma_minus8 != 0 || sps->bd_chroma_minus8 != 0;
	if (ALIGN(sps->width, 64) != ctx->cfg_bw ||
	    ALIGN(sps->height, 64) != ctx->cfg_bh)
		return -EINVAL;
	cur_c = cur_y_iova + (tenbit ? (u64)ctx->cfg_luma * 10 / 8 :
			     ctx->cfg_luma);

	if (sh.is_idr || (sh.nal_type >= 16 && sh.nal_type <= 18))
		hevc_dpb_flush(ctx);
	ret = hevc_build_ref_lists(ctx, &sh, l0, &n0, l1, &n1);
	if (ret)
		return ret;

	hevc_set_ref_pic_list_regs(ctx, &sh, l0, n0, l1, n1,
				   cur_y_iova, cur_c, cur_mv);
	hevc_set_pic_info_regs(ctx, sps, cur_y_iova, cur_c);
	hevc_wr(ctx, HEVC_BLK_PP, 0x630, 0);
	hevc_set_shdr_regs(ctx, &sh, sps, pps);
	hevc_set_sps_regs(ctx, sps, pps);
	hevc_set_pps_regs(ctx, sps, pps);
	hevc_set_tiles_regs(ctx);

	/* DecStart */
	(void)hevc_rd(ctx, HEVC_BLK_HEVCVLD, 0x00);
	hevc_wr(ctx, HEVC_BLK_HEVCVLD, 0x90, 1);
	ret = mtk_vcu_kwait_irq(ctx->vcu);
	if (ret) {
		dev_err(ctx->dma_dev, "hevc: wait irq failed %d\n", ret);
		return ret;
	}

	hevc_dpb_prune_and_add(ctx, &sh, slot, cur_y_iova, cur_c, cur_mv);
	if (sh.is_idr) {
		ctx->prev_poc_msb = 0;
		ctx->prev_poc_lsb = 0;
		ctx->have_prev = true;
	} else if (sh.nal_type != 8 &&
		   (sh.nal_type & 0xf9) != 0 &&
		   sh.nal_type != 7 && sh.nal_type != 9 &&
		   sh.temporal_id == 0) {
		ctx->prev_poc_msb = sh.poc_msb;
		ctx->prev_poc_lsb = (int)sh.poc_lsb;
		ctx->have_prev = true;
	}
	if (sh.is_irap)
		ctx->first_irap = false;
	res->poc = sh.poc;
	res->idr = sh.is_idr;
	res->irap = sh.is_irap;
	res->nal_ref = sh.is_ref;
	ctx->pending_valid = false;
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_vcu_hevc_ctx_decode);

/* ------------------------------------------------------------------ */
/* Context create / reset / destroy                                     */
/* ------------------------------------------------------------------ */
struct mtk_vcu_hevc_ctx *mtk_vcu_hevc_ctx_create(struct mtk_vcu *vcu,
						 struct device *dma_dev)
{
	struct mtk_vcu_hevc_ctx *ctx;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return NULL;
	ctx->vcu = vcu;
	ctx->dma_dev = dma_dev;
	mutex_init(&ctx->lock);
	ctx->first_irap = true;
	ctx->regs = ioremap(HEVC_VDEC_BASE, HEVC_VDEC_SIZE);
	if (!ctx->regs) {
		kfree(ctx);
		return NULL;
	}
	if (hevc_buf_alloc(dma_dev, &ctx->bs, HEVC_BS_SIZE)) {
		iounmap(ctx->regs);
		kfree(ctx);
		return NULL;
	}
	return ctx;
}
EXPORT_SYMBOL_GPL(mtk_vcu_hevc_ctx_create);

void mtk_vcu_hevc_ctx_reset(struct mtk_vcu_hevc_ctx *ctx)
{
	int i;

	if (!ctx)
		return;
	mutex_lock(&ctx->lock);
	memset(ctx->dpb, 0, sizeof(ctx->dpb));
	ctx->prev_poc_msb = 0;
	ctx->prev_poc_lsb = 0;
	ctx->have_prev = false;
	ctx->first_irap = true;
	ctx->pending_valid = false;
	/* Free MV buffers so a new resolution reallocates cleanly. */
	for (i = 0; i < HEVC_WORK_COUNT; i++)
		hevc_buf_free(ctx->dma_dev, &ctx->mv[i]);
	ctx->configured = false;
	ctx->cfg_bw = 0;
	ctx->cfg_bh = 0;
	ctx->cfg_luma = 0;
	mutex_unlock(&ctx->lock);
}
EXPORT_SYMBOL_GPL(mtk_vcu_hevc_ctx_reset);

void mtk_vcu_hevc_ctx_destroy(struct mtk_vcu_hevc_ctx *ctx)
{
	int i;

	if (!ctx)
		return;
	for (i = 0; i < HEVC_WORK_COUNT; i++)
		hevc_buf_free(ctx->dma_dev, &ctx->mv[i]);
	hevc_buf_free(ctx->dma_dev, &ctx->bs);
	if (ctx->regs)
		iounmap(ctx->regs);
	mutex_destroy(&ctx->lock);
	kfree(ctx);
}
EXPORT_SYMBOL_GPL(mtk_vcu_hevc_ctx_destroy);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek MT6789 direct in-kernel HEVC decoder");
