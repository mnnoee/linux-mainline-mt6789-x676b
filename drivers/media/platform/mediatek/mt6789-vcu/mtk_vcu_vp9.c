// SPDX-License-Identifier: GPL-2.0-only
/*
 * mtk_vcu_vp9 - direct in-kernel VP9 decoder for the MT6789 VDEC.
 *
 * The register sequence and state layout were reconstructed from the
 * vendor libvcodecdrv_v3a VP9 HAL (docs/vcodec/VP9_DIRECT_REGS.md) and
 * verified against MMIO/state snapshots on MT6789.  The uncompressed
 * header is parsed in software; compressed-header probability updates
 * and symbol-count collection are done by the VDEC hardware.  The
 * frame context probability tables are packed/unpacked through the
 * VP9VLD probability-table portals and adapted with the V4L2 VP9
 * helpers (CONFIG_V4L2_VP9) without v3avpud or /dev/vcu.
 */
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/vmalloc.h>
#include <asm/barrier.h>
#include <media/v4l2-vp9.h>

#include "mtk_vcu_kapi.h"
#include "mtk_vcu_vp9.h"

#define VP9_VDEC_BASE		0x16000000UL
#define VP9_VDEC_SIZE		0x30000UL

#define VP9_BS_SIZE		0x400000UL
#define VP9_MV_SIZE		0x400000UL
#define VP9_SEG_SIZE		0x20000UL
#define VP9_TILE_SIZE		0x1000UL
#define VP9_COUNTS_SIZE		0x4000UL

/* block offsets relative to 0x16000000 */
#define B_SYS			0x00000
#define B_GCON			0x2f000
#define B_MISC			0x25000
#define B_VLD			0x20000
#define B_VLDTOP		0x20800
#define B_ARC		0x21000	/* MC in vendor naming */
#define B_MV			0x23000
#define B_PP			0x24000
#define B_VLD2			0x26800
#define B_VP9VLD		0x28400
#define B_UFO			0x29800

#define VP9_MAX_TILES		8

struct vp9_buf {
	struct sg_table sgt;
	struct page **pages;
	int npages;
	dma_addr_t iova;
	void *vaddr;
	u32 size;
};

struct vp9_seg_params {
	u32 enabled;
	u32 update_map;
	u32 temporal_update;
	u32 update_data;
	u32 abs_or_delta;
	u8 tree_probs[7];
	u8 pred_probs[3];
	u32 feature_enabled[8];
	s16 feature_value[8][4];
	u32 pack8;
	u32 packc;
	u32 pack10;
};

struct vp9_state {
	u32 frame_type;
	u32 show_existing;
	u32 show_frame;
	u32 profile;
	u32 bitdepth;
	u32 last_bitdepth;
	u32 color_space;
	u32 subsampling_x;
	u32 subsampling_y;
	u32 width;
	u32 height;
	u32 display_w;
	u32 display_h;
	u32 mi_cols;
	u32 mi_rows;
	u32 error_resilient;
	u32 intra_only;
	u32 allow_high_precision_mv;
	u32 interp_filter;
	u32 reset_frame_context;
	u32 refresh_frame_context;
	u32 frame_parallel;
	u32 frame_context_idx;
	u32 same_size;
	u32 refresh_frame_flags;
	u32 ref_idx[3];
	u32 sign_bias[4];
	u32 loop_filter_level;
	u32 loop_filter_sharpness;
	u32 delta_enabled;
	u32 delta_update;
	s8 ref_deltas[4];
	s8 mode_deltas[2];
	u32 base_q_idx;
	s32 delta_q_y_dc;
	s32 delta_q_uv_dc;
	s32 delta_q_uv_ac;
	u32 lossless;
	struct vp9_seg_params seg;
	u32 tile_cols_log2;
	u32 tile_rows_log2;
	u32 compressed_hdr_size;
	u32 hdr_bytes;
	u32 tx_mode;
	u32 ref_mode;
	u32 comp08;
	u32 comp0c;
	u32 comp10;
	u32 last_frame_type;
	u32 quant_tbl[8][4];
};

struct vdec_vp9_slice_frame_counts {
	union {
		struct {
			u32 band_0[3];
			u32 padding0[1];
			u32 band_1_5[5][6];
			u32 padding1[2];
		} eob_branch[4][2][2];
		u32 eob_branch_space[256 * 4];
	};
	struct {
		u32 band_0[3][4];
		u32 band_1_5[5][6][4];
	} coef_probs[4][2][2];
	u32 intra_inter[4][2];
	u32 comp_inter[5][2];
	u32 comp_inter_padding[2];
	u32 comp_ref[5][2];
	u32 comp_ref_padding[2];
	u32 single_ref[5][2][2];
	u32 inter_mode[7][4];
	u32 y_mode[4][12];
	u32 uv_mode[10][10];
	u32 partition[16][4];
	u32 switchable_interp[4][4];
	u32 tx_p8x8[2][2];
	u32 tx_p16x16[2][4];
	u32 tx_p32x32[2][4];
	u32 skip[3][4];
	u32 joint[4];
	struct {
		u32 sign[2];
		u32 class0[2];
		u32 classes[12];
		u32 bits[10][2];
		u32 padding[4];
		u32 class0_fp[2][4];
		u32 fp[4];
		u32 class0_hp[2];
		u32 hp[2];
	} mvcomp[2];
	u32 reserved[126][4];
};

struct vdec_vp9_slice_counts_map {
	u32 skip[3][2];
	u32 y_mode[4][10];
	u32 filter[4][3];
	u32 sign[2][2];
	u32 classes[2][11];
	u32 class0[2][2];
	u32 bits[2][10][2];
	u32 class0_fp[2][2][4];
	u32 fp[2][4];
	u32 class0_hp[2][2];
	u32 hp[2][2];
};

struct mtk_vcu_vp9_ctx {
	struct mtk_vcu *vcu;
	struct device *dma_dev;
	void __iomem *regs;
	struct mutex lock;

	struct vp9_buf bs;
	struct vp9_buf mv;
	struct vp9_buf seg;
	struct vp9_buf tile;
	struct vp9_buf counts;

	struct vp9_state st;
	struct v4l2_vp9_frame_context ctx_bank[4];

	/* reference frame map (8 slots -> ring slot) */
	int ref_slot[8];
	u64 ref_iova[8];
	u32 ref_w[8];
	u32 ref_h[8];
	bool ref_valid[8];

	u32 last_width;
	u32 last_height;
	u32 last_show_frame;

	u32 in_len;
	u32 cur_slot;
	u64 cur_y_iova;
	u32 cur_width;
	u32 cur_height;
	bool parse_valid;
	bool have_frame;

	/* counts mapping scratch */
	struct vdec_vp9_slice_counts_map counts_map;
	struct v4l2_vp9_frame_symbol_counts counts_helper;
	/* probability scratch */
	u32 portal_a[0x200];
	u32 portal_b[0x80];
	u8 prob_stream[1920];
	struct v4l2_vp9_frame_context hw_probs;
	struct v4l2_vp9_frame_context work;
	struct v4l2_vp9_frame_context adapted;
};

#include "mtk_vcu_vp9_tables.h"

/* counts layout (from drivers/media/platform/mediatek/vcodec */
/* decoder/vdec/vdec_vp9_req_lat_if.c, matches hardware sizes) */
static inline s32 vp9_clamp(s32 v, s32 lo, s32 hi)
{
	if (v < lo)
		return lo;
	if (v > hi)
		return hi;
	return v;
}

/* ------------------------------------------------------------------ */
/* Buffer allocation through the vcu-dma IOMMU device                  */
/* ------------------------------------------------------------------ */
static inline void vp9_dcache_clean(unsigned long start, unsigned long end)
{
	unsigned long a;

	asm volatile("dsb ishst" ::: "memory");
	for (a = start & ~63UL; a < end; a += 64)
		asm volatile("dc cvac, %0" :: "r"(a) : "memory");
	asm volatile("dsb ish" ::: "memory");
}

static inline void vp9_dcache_inval(unsigned long start, unsigned long end)
{
	unsigned long a;

	asm volatile("dsb ishst" ::: "memory");
	for (a = start & ~63UL; a < end; a += 64)
		asm volatile("dc ivac, %0" :: "r"(a) : "memory");
	asm volatile("dsb ish" ::: "memory");
}

static void vp9_buf_free(struct device *dma_dev, struct vp9_buf *b)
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

static int vp9_buf_alloc(struct device *dma_dev, struct vp9_buf *b, u32 size)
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
		b->pages[j] = alloc_page(GFP_KERNEL | __GFP_DMA32 | __GFP_ZERO);
		if (!b->pages[j]) {
			ret = -ENOMEM;
			goto err_pages;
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
	vp9_dcache_clean((unsigned long)b->vaddr,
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

/* ------------------------------------------------------------------ */
/* Register access                                                     */
/* ------------------------------------------------------------------ */
static inline u32 vp9_rd(struct mtk_vcu_vp9_ctx *c, u32 blk, u32 off)
{
	return readl(c->regs + blk + off);
}

static inline void vp9_wr(struct mtk_vcu_vp9_ctx *c, u32 blk, u32 off, u32 v)
{
	writel(v, c->regs + blk + off);
	dsb(sy);
}

static int vp9_poll_bits(struct mtk_vcu_vp9_ctx *c, u32 blk, u32 off,
			 u32 mask, u32 want)
{
	u32 v;
	int i;

	for (i = 0; i < 200000; i++) {
		v = vp9_rd(c, blk, off);
		if ((v & mask) == want)
			return 0;
		if (!(i & 0x3ff))
			cpu_relax();
	}
	return -ETIMEDOUT;
}

static int vp9_poll_bits_timeout(struct mtk_vcu_vp9_ctx *c, u32 blk, u32 off,
				 u32 mask, u32 want, int loop)
{
	int i;

	for (i = 0; i < loop; i++) {
		if ((vp9_rd(c, blk, off) & mask) == want)
			return 0;
		udelay(1);
	}
	return -ETIMEDOUT;
}

/* ------------------------------------------------------------------ */
/* VP9 raw bit reader (VP9VLD) + software bit reader                   */
/* ------------------------------------------------------------------ */
static void vp9_hw_advance_bits(struct mtk_vcu_vp9_ctx *c, u32 bits)
{
	/* Read-Literal-Raw side effect advances the raw barrel shifter by
	 * the amount encoded in the register offset (4*n bits).
	 */
	while (bits >= 32) {
		(void)vp9_rd(c, B_VP9VLD, 0x80);
		bits -= 32;
	}
	while (bits >= 16) {
		(void)vp9_rd(c, B_VP9VLD, 0x40);
		bits -= 16;
	}
	if (bits & 8)
		(void)vp9_rd(c, B_VP9VLD, 0x20);
	if (bits & 4)
		(void)vp9_rd(c, B_VP9VLD, 0x10);
	if (bits & 2)
		(void)vp9_rd(c, B_VP9VLD, 0x08);
	if (bits & 1)
		(void)vp9_rd(c, B_VP9VLD, 0x04);
}

static u32 vp9_hw_get_bits_count(struct mtk_vcu_vp9_ctx *c)
{
	return vp9_rd(c, B_VP9VLD, 0x138);
}

static u32 vp9_hw_reset_bits_count(struct mtk_vcu_vp9_ctx *c)
{
	vp9_wr(c, B_VP9VLD, 0x144, 1);
	vp9_wr(c, B_VP9VLD, 0x144, 0);
	return vp9_rd(c, B_VP9VLD, 0x138);
}

struct vp9_swbr {
	const u8 *d;
	size_t len;
	size_t bitpos;
	int err;
};

static u32 sw_bit(struct vp9_swbr *b)
{
	u32 v;

	if (b->bitpos >= b->len * 8) {
		b->err = 1;
		return 0;
	}
	v = (b->d[b->bitpos >> 3] >> (7 - (b->bitpos & 7))) & 1;
	b->bitpos++;
	return v;
}

static u32 sw_bits(struct vp9_swbr *b, int n)
{
	u32 v = 0;
	int i;

	for (i = 0; i < n; i++)
		v = (v << 1) | sw_bit(b);
	return v;
}

/* ------------------------------------------------------------------ */
/* Quantization                                                        */
/* ------------------------------------------------------------------ */
static u32 vp9_dc_quant(u32 bitdepth, u32 q, s32 delta)
{
	s32 idx = (s32)q + delta;

	idx = vp9_clamp(idx, 0, 255);
	if (bitdepth == 8)
		return vp9_dc8_q[idx];
	if (bitdepth == 10)
		return vp9_dc10_q[idx];
	return vp9_dc12_q[idx];
}

static u32 vp9_ac_quant(u32 bitdepth, u32 q, s32 delta)
{
	s32 idx = (s32)q + delta;

	idx = vp9_clamp(idx, 0, 255);
	if (bitdepth == 8)
		return vp9_ac8_q[idx];
	if (bitdepth == 10)
		return vp9_ac10_q[idx];
	return vp9_ac12_q[idx];
}

static void vp9_compute_quant_tbl(struct mtk_vcu_vp9_ctx *c)
{
	struct vp9_state *s = &c->st;
	int i;

	for (i = 0; i < 8; i++) {
		u32 q = s->base_q_idx;

		if (s->seg.enabled &&
		    (s->seg.feature_enabled[i] & 1)) {
			s32 v = s->seg.feature_value[i][0];
			s32 qq = s->seg.abs_or_delta ? v :
				 (s32)s->base_q_idx + v;

			q = (u32)vp9_clamp(qq, 0, 255);
		}
		s->quant_tbl[i][0] = vp9_dc_quant(s->bitdepth, q,
						  s->delta_q_y_dc);
		s->quant_tbl[i][1] = vp9_ac_quant(s->bitdepth, q, 0);
		s->quant_tbl[i][2] = vp9_dc_quant(s->bitdepth, q,
						  s->delta_q_uv_dc);
		s->quant_tbl[i][3] = vp9_ac_quant(s->bitdepth, q,
						  s->delta_q_uv_ac);
	}
}

/* ------------------------------------------------------------------ */
/* Uncompressed header parser (software bit reader)                    */
/* ------------------------------------------------------------------ */
static s32 read_delta_q(struct vp9_swbr *b)
{
	u32 f, v, sign;

	f = sw_bit(b);
	if (!f)
		return 0;
	v = sw_bits(b, 4);
	sign = sw_bit(b);
	return sign ? -(s32)v : (s32)v;
}

static void parse_display_size(struct vp9_swbr *b, struct vp9_state *s)
{
	if (sw_bit(b)) {
		s->display_w = sw_bits(b, 16) + 1;
		s->display_h = sw_bits(b, 16) + 1;
	} else {
		s->display_w = s->width;
		s->display_h = s->height;
	}
}

static int parse_sync_code(struct vp9_swbr *b)
{
	u32 a = sw_bits(b, 8);
	u32 c = sw_bits(b, 8);
	u32 d = sw_bits(b, 8);

	if (a != 0x49 || c != 0x83 || d != 0x42)
		return -EINVAL;
	return 0;
}

static int parse_bitdepth_colorspace(struct vp9_swbr *b, struct vp9_state *s)
{
	u32 cs;

	s->last_bitdepth = s->bitdepth;
	s->bitdepth = 8;
	cs = sw_bits(b, 3);
	s->color_space = cs;
	if (cs == 7) {
		if ((s->profile | 2) != 3)
			return -EOPNOTSUPP;
		s->subsampling_x = 0;
		s->subsampling_y = 0;
		return -EOPNOTSUPP;
	}
	(void)sw_bit(b);	/* color range bit (ignored by decoder) */
	if ((s->profile | 2) != 3) {
		s->subsampling_x = 1;
		s->subsampling_y = 1;
	} else {
		return -EOPNOTSUPP;
	}
	return 0;
}

static void parse_segmentation(struct vp9_swbr *b, struct vp9_seg_params *g)
{
	int i, f;

	g->update_map = 0;
	g->temporal_update = 0;
	g->update_data = 0;
	g->enabled = sw_bit(b);
	if (!g->enabled)
		return;
	g->update_map = sw_bit(b);
	if (g->update_map) {
		for (i = 0; i < 7; i++) {
			if (!sw_bit(b))
				g->tree_probs[i] = 0xff;
			else
				g->tree_probs[i] = sw_bits(b, 8);
		}
		g->temporal_update = sw_bit(b);
		if (g->temporal_update) {
			for (i = 0; i < 3; i++) {
				if (!sw_bit(b))
					g->pred_probs[i] = 0xff;
				else
					g->pred_probs[i] = sw_bits(b, 8);
			}
		} else {
			g->pred_probs[0] = 0xff;
			g->pred_probs[1] = 0xff;
			g->pred_probs[2] = 0xff;
		}
	}
	g->update_data = sw_bit(b);
	if (!g->update_data)
		return;
	g->abs_or_delta = sw_bit(b);
	g->pack8 = (g->abs_or_delta & 1) << 8;
	g->packc = 0;
	g->pack10 = 0;
	memset(g->feature_enabled, 0, sizeof(g->feature_enabled));
	memset(g->feature_value, 0, sizeof(g->feature_value));
	for (i = 0; i < 8; i++) {
		for (f = 0; f < 4; f++) {
			int en = sw_bit(b);
			s16 val = 0;

			if (!en)
				continue;
			g->feature_enabled[i] |= 1U << f;
			if (f == 0) {
				u32 v = sw_bits(b, 8);

				val = sw_bit(b) ? -(s16)v : (s16)v;
			} else if (f == 1) {
				u32 v = sw_bits(b, 6);

				val = sw_bit(b) ? -(s16)v : (s16)v;
			} else if (f == 2) {
				val = (s16)sw_bits(b, 2);
			}
			g->feature_value[i][f] = val;
			if (f == 1) {
				g->pack8 |= 1U << i;
				if (i < 4)
					g->packc |= ((u32)(u8)val) << (i * 8);
				else
					g->pack10 |= ((u32)(u8)val) <<
						     ((i * 8) - 32);
			}
		}
	}
}

static void parse_tile_info(struct vp9_swbr *b, struct vp9_state *s,
			    int *out_err)
{
	u32 sb_cols = (s->mi_cols + 7) >> 3;
	u32 v1 = 0, v3 = 0, v4 = 0;

	while ((sb_cols >> v1) > 3) {
		v1++;
		if (v1 > 31) {
			*out_err = -EINVAL;
			return;
		}
	}
	do {
		v4 = v3;
		v3 = v4 + 1;
	} while ((0x40U << (v4 & 31)) < sb_cols && v4 < 31);
	s->tile_cols_log2 = v4;
	{
		u32 maxv = v1 < 1 ? 1 : v1;
		u32 rem;

		if (maxv != v3) {
			rem = maxv;
			do {
				if (!sw_bit(b))
					break;
				rem--;
				s->tile_cols_log2++;
			} while (rem != v3);
		}
	}
	s->tile_rows_log2 = sw_bit(b);
	if (s->tile_rows_log2)
		s->tile_rows_log2 += sw_bit(b);
}

static int parse_uncompressed_header(struct mtk_vcu_vp9_ctx *c,
				     const u8 *data, size_t len,
				     struct vp9_state *s)
{
	struct vp9_swbr b = { .d = data, .len = len };
	u32 marker, i, found;
	u32 total_bits;

	/* preserve previous frame_type for adaptation */
	s->last_frame_type = s->frame_type;
	s->ref_mode = 0;
	s->comp08 = 0;
	s->comp0c = 0;
	s->comp10 = 0;
	s->tx_mode = 0;
	s->intra_only = 0;
	s->reset_frame_context = 0;
	s->seg.update_map = 0;
	s->seg.temporal_update = 0;
	s->seg.update_data = 0;
	s->interp_filter = 0;
	s->allow_high_precision_mv = 0;
	s->display_w = s->width;
	s->display_h = s->height;

	marker = sw_bits(&b, 2);
	if (marker != 2)
		return -EINVAL;
	s->profile = sw_bit(&b) | (sw_bit(&b) << 1);
	if (s->profile > 2) {
		u32 extra = sw_bit(&b);

		if (s->profile + extra > 3)
			return -EINVAL;
	}
	if (s->profile != 0)
		return -EOPNOTSUPP;
	s->show_existing = sw_bit(&b);
	if (s->show_existing) {
		(void)sw_bits(&b, 3);
		return -EOPNOTSUPP;
	}
	s->frame_type = sw_bit(&b);
	s->show_frame = sw_bit(&b);
	s->error_resilient = sw_bit(&b);

	if (s->frame_type == 0) {
		int ret;

		ret = parse_sync_code(&b);
		if (ret)
			return ret;
		ret = parse_bitdepth_colorspace(&b, s);
		if (ret)
			return ret;
		s->refresh_frame_flags = 0xff;
		s->width = sw_bits(&b, 16) + 1;
		s->height = sw_bits(&b, 16) + 1;
		s->mi_cols = (s->width + 7) >> 3;
		s->mi_rows = (s->height + 7) >> 3;
		parse_display_size(&b, s);
	} else {
		if (!s->show_frame)
			s->intra_only = sw_bit(&b);
		if (!s->error_resilient)
			s->reset_frame_context = sw_bits(&b, 2);
		if (s->intra_only) {
			int ret;

			ret = parse_sync_code(&b);
			if (ret)
				return ret;
			s->subsampling_x = 1;
			s->subsampling_y = 1;
			s->last_bitdepth = s->bitdepth;
			s->bitdepth = 8;
			s->refresh_frame_flags = sw_bits(&b, 8);
			s->width = sw_bits(&b, 16) + 1;
			s->height = sw_bits(&b, 16) + 1;
			s->mi_cols = (s->width + 7) >> 3;
			s->mi_rows = (s->height + 7) >> 3;
			parse_display_size(&b, s);
		} else {
			s->refresh_frame_flags = sw_bits(&b, 8);
			for (i = 0; i < 3; i++) {
				s->ref_idx[i] = sw_bits(&b, 3);
				if (s->ref_idx[i] > 7)
					return -EINVAL;
				s->sign_bias[1 + i] = sw_bit(&b);
			}
			s->sign_bias[0] = 0;
			found = 0;
			for (i = 0; i < 3; i++) {
				if (sw_bit(&b)) {
					u32 idx = s->ref_idx[i];

					if (!c->ref_valid[idx])
						return -EINVAL;
					s->width = c->ref_w[idx];
					s->height = c->ref_h[idx];
					found = 1;
					break;
				}
			}
			if (!found) {
				s->width = sw_bits(&b, 16) + 1;
				s->height = sw_bits(&b, 16) + 1;
			}
			s->mi_cols = (s->width + 7) >> 3;
			s->mi_rows = (s->height + 7) >> 3;
			parse_display_size(&b, s);
			s->allow_high_precision_mv = sw_bit(&b);
			if (sw_bit(&b))
				s->interp_filter = 4;
			else
				s->interp_filter = sw_bits(&b, 2);
		}
	}

	if (!s->error_resilient) {
		s->refresh_frame_context = sw_bit(&b);
		s->frame_parallel = sw_bit(&b);
	} else {
		s->refresh_frame_context = 0;
		s->frame_parallel = 1;
	}
	s->frame_context_idx = sw_bits(&b, 2);

	if (s->frame_type == 0 || s->intra_only || s->error_resilient) {
		/* setup_past_independence */
		memset(&s->seg, 0, sizeof(s->seg));
		s->ref_deltas[0] = 1;
		s->ref_deltas[1] = 0;
		s->ref_deltas[2] = -1;
		s->ref_deltas[3] = -1;
		s->mode_deltas[0] = 0;
		s->mode_deltas[1] = 0;
		s->sign_bias[0] = 0;
		s->sign_bias[1] = 0;
		s->sign_bias[2] = 0;
		s->sign_bias[3] = 0;
		if (s->frame_type == 0 || s->error_resilient ||
		    s->reset_frame_context == 3) {
			for (i = 0; i < 4; i++)
				c->ctx_bank[i] = v4l2_vp9_default_probs;
		} else if (s->reset_frame_context == 2) {
			c->ctx_bank[s->frame_context_idx] =
				v4l2_vp9_default_probs;
		}
		s->frame_context_idx = 0;
	}

	/* loop filter */
	s->loop_filter_level = sw_bits(&b, 6);
	s->loop_filter_sharpness = sw_bits(&b, 3);
	s->delta_enabled = sw_bit(&b);
	s->delta_update = 0;
	if (s->delta_enabled) {
		s->delta_update = sw_bit(&b);
		if (s->delta_update) {
			for (i = 0; i < 4; i++) {
				if (sw_bit(&b)) {
					u32 v = sw_bits(&b, 6);
					u32 sg = sw_bit(&b);

					s->ref_deltas[i] =
						sg ? -(s8)v : (s8)v;
				}
			}
			for (i = 0; i < 2; i++) {
				if (sw_bit(&b)) {
					u32 v = sw_bits(&b, 6);
					u32 sg = sw_bit(&b);

					s->mode_deltas[i] =
						sg ? -(s8)v : (s8)v;
				}
			}
		}
	}

	/* quantization */
	s->base_q_idx = sw_bits(&b, 8);
	s->delta_q_y_dc = read_delta_q(&b);
	s->delta_q_uv_dc = read_delta_q(&b);
	s->delta_q_uv_ac = read_delta_q(&b);
	s->lossless = (s->base_q_idx == 0 && s->delta_q_y_dc == 0 &&
		       s->delta_q_uv_dc == 0 && s->delta_q_uv_ac == 0);

	parse_segmentation(&b, &s->seg);
	{
		int err = 0;

		parse_tile_info(&b, s, &err);
		if (err)
			return err;
	}
	if (s->tile_cols_log2 > 1)
		return -EINVAL;
	if (((1U << s->tile_cols_log2) *
	     (1U << s->tile_rows_log2)) >= 9)
		return -EOPNOTSUPP;

	s->compressed_hdr_size = sw_bits(&b, 16);
	if (s->compressed_hdr_size == 0)
		return -EINVAL;
	total_bits = (u32)b.bitpos;
	if (total_bits & 7)
		(void)sw_bits(&b, 8 - (total_bits & 7));
	s->hdr_bytes = (total_bits + 7) >> 3;
	if (b.err)
		return -EINVAL;
	if (s->width == 0 || s->height == 0 ||
	    s->width > 0x1000 || s->width * s->height > 0x880000)
		return -EINVAL;
	if (s->hdr_bytes + s->compressed_hdr_size > len)
		return -EINVAL;
	return 0;
}

/* ------------------------------------------------------------------ */
/* Probability table packing / unpacking (VP9VLD portals)              */
/* ------------------------------------------------------------------ */
static void vp9_pack_probs(struct mtk_vcu_vp9_ctx *c,
			   const struct v4l2_vp9_frame_context *ctx)
{
	u8 buf[480];
	u8 blk[16];
	int tx, d1, d2, band, m, i;

	vp9_wr(c, B_VP9VLD, 0x198, 0x10000);
	vp9_wr(c, B_VP9VLD, 0x1a0, 0x10000);

	for (tx = 0; tx < 4; tx++) {
		memset(buf, 0, sizeof(buf));
		for (d1 = 0; d1 < 2; d1++) {
			for (d2 = 0; d2 < 2; d2++) {
				int combo = d1 * 2 + d2;

				for (band = 0; band < 6; band++) {
					int nctx = band == 0 ? 3 : 6;
					int off = combo * 120 + band * 20;

					for (m = 0; m < nctx; m++) {
						const u8 *p =
							&ctx->coef[tx][d1][d2]
							      [band][m][0];

						buf[off + m * 3 + 0] = p[0];
						buf[off + m * 3 + 1] = p[1];
						buf[off + m * 3 + 2] = p[2];
					}
				}
			}
		}
		/* 480 bytes -> 120 LE words; every 5th word goes to bank B */
		for (i = 0; i < 120; i++) {
			u32 w = (u32)buf[i * 4] |
				((u32)buf[i * 4 + 1] << 8) |
				((u32)buf[i * 4 + 2] << 16) |
				((u32)buf[i * 4 + 3] << 24);

			if ((i % 5) == 4)
				vp9_wr(c, B_VP9VLD, 0x1a4, w);
			else
				vp9_wr(c, B_VP9VLD, 0x19c, w);
		}
	}

	/* uv_mode: A 0x1d0, 10 rows x 4 words (9 bytes + zero) */
	vp9_wr(c, B_VP9VLD, 0x198, 0x101d0);
	for (i = 0; i < 10; i++) {
		const u8 *p = &ctx->uv_mode[i][0];
		u32 w0, w1, w2;

		memcpy(&w0, p, 4);
		memcpy(&w1, p + 4, 4);
		w2 = p[8];
		vp9_wr(c, B_VP9VLD, 0x19c, w0);
		vp9_wr(c, B_VP9VLD, 0x19c, w1);
		vp9_wr(c, B_VP9VLD, 0x19c, w2);
		vp9_wr(c, B_VP9VLD, 0x19c, 0);
	}

	/* y_mode: A 0x180, 4 rows x 4 words (9 bytes + 7 zero) */
	vp9_wr(c, B_VP9VLD, 0x198, 0x10180);
	for (i = 0; i < 4; i++) {
		const u8 *p = &ctx->y_mode[i][0];
		u32 w0, w1, w2;

		memcpy(&w0, p, 4);
		memcpy(&w1, p + 4, 4);
		w2 = p[8];
		vp9_wr(c, B_VP9VLD, 0x19c, w0);
		vp9_wr(c, B_VP9VLD, 0x19c, w1);
		vp9_wr(c, B_VP9VLD, 0x19c, w2);
		vp9_wr(c, B_VP9VLD, 0x19c, 0);
	}

	/* interp_filter: A 0x190, 4 rows x 4 words (2 bytes + zero) */
	vp9_wr(c, B_VP9VLD, 0x198, 0x10190);
	for (i = 0; i < 4; i++) {
		u32 w0 = (u32)ctx->interp_filter[i][0] |
			 ((u32)ctx->interp_filter[i][1] << 8);

		vp9_wr(c, B_VP9VLD, 0x19c, w0);
		vp9_wr(c, B_VP9VLD, 0x19c, 0);
		vp9_wr(c, B_VP9VLD, 0x19c, 0);
		vp9_wr(c, B_VP9VLD, 0x19c, 0);
	}

	/* partition: B 0x60, 16 rows (3 bytes + zero) */
	vp9_wr(c, B_VP9VLD, 0x1a0, 0x10060);
	for (i = 0; i < 16; i++) {
		u32 w = (u32)ctx->partition[i][0] |
			((u32)ctx->partition[i][1] << 8) |
			((u32)ctx->partition[i][2] << 16);

		vp9_wr(c, B_VP9VLD, 0x1a4, w);
	}

	/* Set_Probs_Table2 */
	vp9_wr(c, B_VP9VLD, 0x1a0, 0x1007e);
	{
		u32 w;

		memcpy(&w, ctx->is_inter, 4);
		vp9_wr(c, B_VP9VLD, 0x1a4, w);
	}
	vp9_wr(c, B_VP9VLD, 0x198, 0x101a8);
	{
		u32 w;

		memcpy(&w, ctx->comp_mode, 4);
		vp9_wr(c, B_VP9VLD, 0x19c, w);
		vp9_wr(c, B_VP9VLD, 0x19c, ctx->comp_mode[4]);
	}
	vp9_wr(c, B_VP9VLD, 0x198, 0x101ac);
	{
		u32 w;

		memcpy(&w, ctx->comp_ref, 4);
		vp9_wr(c, B_VP9VLD, 0x19c, w);
		vp9_wr(c, B_VP9VLD, 0x19c, ctx->comp_ref[4]);
	}
	vp9_wr(c, B_VP9VLD, 0x198, 0x101b0);
	{
		u8 b[10];
		u32 w0, w1;

		memcpy(b, ctx->single_ref, 10);
		memcpy(&w0, b, 4);
		memcpy(&w1, b + 4, 4);
		vp9_wr(c, B_VP9VLD, 0x19c, w0);
		vp9_wr(c, B_VP9VLD, 0x19c, w1);
		vp9_wr(c, B_VP9VLD, 0x19c, (u32)b[8] | ((u32)b[9] << 8));
	}
	vp9_wr(c, B_VP9VLD, 0x1a0, 0x10078);
	vp9_wr(c, B_VP9VLD, 0x1a4, ctx->tx8[0][0]);
	vp9_wr(c, B_VP9VLD, 0x1a4, ctx->tx8[1][0]);
	vp9_wr(c, B_VP9VLD, 0x1a4,
	       (u32)ctx->tx16[0][0] | ((u32)ctx->tx16[0][1] << 8));
	vp9_wr(c, B_VP9VLD, 0x1a4,
	       (u32)ctx->tx16[1][0] | ((u32)ctx->tx16[1][1] << 8));
	vp9_wr(c, B_VP9VLD, 0x1a4,
	       (u32)ctx->tx32[0][0] | ((u32)ctx->tx32[0][1] << 8) |
	       ((u32)ctx->tx32[0][2] << 16));
	vp9_wr(c, B_VP9VLD, 0x1a4,
	       (u32)ctx->tx32[1][0] | ((u32)ctx->tx32[1][1] << 8) |
	       ((u32)ctx->tx32[1][2] << 16));
	vp9_wr(c, B_VP9VLD, 0x1a0, 0x10077);
	vp9_wr(c, B_VP9VLD, 0x1a4,
	       (u32)ctx->skip[0] | ((u32)ctx->skip[1] << 8) |
	       ((u32)ctx->skip[2] << 16));
	vp9_wr(c, B_VP9VLD, 0x1a0, 0x10070);
	for (i = 0; i < 7; i++) {
		u32 w = (u32)ctx->inter_mode[i][0] |
			((u32)ctx->inter_mode[i][1] << 8) |
			((u32)ctx->inter_mode[i][2] << 16);

		vp9_wr(c, B_VP9VLD, 0x1a4, w);
	}
	vp9_wr(c, B_VP9VLD, 0x198, 0x101b4);
	vp9_wr(c, B_VP9VLD, 0x19c,
	       (u32)ctx->mv.joint[0] | ((u32)ctx->mv.joint[1] << 8) |
	       ((u32)ctx->mv.joint[2] << 16));
	vp9_wr(c, B_VP9VLD, 0x198, 0x101b8);

	/* six 16-byte MV blocks */
	for (i = 0; i < 6; i++) {
		int comp = i & 1;

		memset(blk, 0, sizeof(blk));
		switch (i >> 1) {
		case 0:
			blk[0] = ctx->mv.sign[comp];
			memcpy(blk + 1, ctx->mv.classes[comp], 10);
			break;
		case 1:
			blk[0] = ctx->mv.class0_bit[comp];
			memcpy(blk + 1, ctx->mv.bits[comp], 10);
			break;
		default:
			memcpy(blk + 0, ctx->mv.class0_fr[comp][0], 3);
			memcpy(blk + 3, ctx->mv.class0_fr[comp][1], 3);
			memcpy(blk + 6, ctx->mv.fr[comp], 3);
			blk[9] = ctx->mv.class0_hp[comp];
			blk[10] = ctx->mv.hp[comp];
			break;
		}
		{
			u32 w[4];

			memcpy(w, blk, 16);
			vp9_wr(c, B_VP9VLD, 0x19c, w[0]);
			vp9_wr(c, B_VP9VLD, 0x19c, w[1]);
			vp9_wr(c, B_VP9VLD, 0x19c, w[2]);
			vp9_wr(c, B_VP9VLD, 0x19c, w[3]);
		}
	}
}

static void vp9_read_portal_banks(struct mtk_vcu_vp9_ctx *c,
				  u32 *A, u32 *B)
{
	int i;

	for (i = 0; i < 0x200; i++) {
		vp9_wr(c, B_VP9VLD, 0x198, (u32)i);
		A[i] = vp9_rd(c, B_VP9VLD, 0x19c);
	}
	for (i = 0; i < 0x80; i++) {
		vp9_wr(c, B_VP9VLD, 0x1a0, (u32)i);
		B[i] = vp9_rd(c, B_VP9VLD, 0x1a4);
	}
}

static void vp9_unpack_probs(struct mtk_vcu_vp9_ctx *c,
			     struct v4l2_vp9_frame_context *ctx)
{
	u32 *A = c->portal_a;
	u32 *B = c->portal_b;
	u8 *stream = c->prob_stream;
	int i, j, tx, d1, d2, band, m;

	vp9_read_portal_banks(c, A, B);
	memset(ctx, 0, sizeof(*ctx));

	/* reconstruct 480-word interleaved stream */
	for (i = 0; i < 480; i++) {
		u32 w;
		int bi = i / 5;
		int ai = i - bi;

		if ((i % 5) == 4)
			w = B[bi];
		else
			w = A[ai];
		stream[i * 4 + 0] = w & 0xff;
		stream[i * 4 + 1] = (w >> 8) & 0xff;
		stream[i * 4 + 2] = (w >> 16) & 0xff;
		stream[i * 4 + 3] = (w >> 24) & 0xff;
	}
	for (tx = 0; tx < 4; tx++) {
		const u8 *tbuf = stream + tx * 480;

		for (d1 = 0; d1 < 2; d1++) {
			for (d2 = 0; d2 < 2; d2++) {
				int combo = d1 * 2 + d2;

				for (band = 0; band < 6; band++) {
					int nctx = band == 0 ? 3 : 6;
					int off = combo * 120 + band * 20;

					for (m = 0; m < nctx; m++) {
						u8 *p = &ctx->coef[tx][d1][d2]
							       [band][m][0];

						p[0] = tbuf[off + m * 3 + 0];
						p[1] = tbuf[off + m * 3 + 1];
						p[2] = tbuf[off + m * 3 + 2];
					}
				}
			}
		}
	}

	/* y_mode: A 0x180, 4 x 16B rows (first 9 bytes) */
	for (i = 0; i < 4; i++) {
		const u8 *p = (const u8 *)&A[0x180 + i * 4];

		memcpy(ctx->y_mode[i], p, 9);
	}
	/* uv_mode: A 0x1d0, 10 x 16B rows */
	for (i = 0; i < 10; i++) {
		const u8 *p = (const u8 *)&A[0x1d0 + i * 4];

		memcpy(ctx->uv_mode[i], p, 9);
	}
	/* interp_filter: A 0x190, 4 x 16B rows (first 2 bytes) */
	for (i = 0; i < 4; i++) {
		const u8 *p = (const u8 *)&A[0x190 + i * 4];

		ctx->interp_filter[i][0] = p[0];
		ctx->interp_filter[i][1] = p[1];
	}
	{
		u8 *p = (u8 *)&A[0x1a8];
		u8 *q = (u8 *)&A[0x1ac];
		u8 *s = (u8 *)&A[0x1b0];

		memcpy(ctx->comp_mode, p, 5);
		memcpy(ctx->comp_ref, q, 5);
		memcpy(ctx->single_ref, s, 10);
	}
	memcpy(ctx->mv.joint, (const u8 *)&A[0x1b4], 3);
	for (i = 0; i < 6; i++) {
		int comp = i & 1;
		u8 *w = (u8 *)&A[0x1b8 + i * 4];

		if (i < 2) {
			ctx->mv.sign[comp] = w[0];
			memcpy(ctx->mv.classes[comp], w + 1, 10);
		} else if (i < 4) {
			ctx->mv.class0_bit[comp] = w[0];
			memcpy(ctx->mv.bits[comp], w + 1, 10);
		} else {
			memcpy(ctx->mv.class0_fr[comp][0], w + 0, 3);
			memcpy(ctx->mv.class0_fr[comp][1], w + 3, 3);
			memcpy(ctx->mv.fr[comp], w + 6, 3);
			ctx->mv.class0_hp[comp] = w[9];
			ctx->mv.hp[comp] = w[10];
		}
	}
	for (i = 0; i < 16; i++) {
		u8 *w = (u8 *)&B[0x60 + i];

		memcpy(ctx->partition[i], w, 3);
	}
	for (i = 0; i < 7; i++) {
		u8 *w = (u8 *)&B[0x70 + i];

		memcpy(ctx->inter_mode[i], w, 3);
	}
	memcpy(ctx->skip, (const u8 *)&B[0x77], 3);
	ctx->tx8[0][0] = B[0x78] & 0xff;
	ctx->tx8[1][0] = B[0x79] & 0xff;
	ctx->tx16[0][0] = B[0x7a] & 0xff;
	ctx->tx16[0][1] = (B[0x7a] >> 8) & 0xff;
	ctx->tx16[1][0] = B[0x7b] & 0xff;
	ctx->tx16[1][1] = (B[0x7b] >> 8) & 0xff;
	for (j = 0; j < 3; j++) {
		ctx->tx32[0][j] = (B[0x7c] >> (j * 8)) & 0xff;
		ctx->tx32[1][j] = (B[0x7d] >> (j * 8)) & 0xff;
	}
	ctx->is_inter[0] = B[0x7e] & 0xff;
	ctx->is_inter[1] = (B[0x7e] >> 8) & 0xff;
	ctx->is_inter[2] = (B[0x7e] >> 16) & 0xff;
	ctx->is_inter[3] = (B[0x7e] >> 24) & 0xff;
}

/* ------------------------------------------------------------------ */
/* Counts mapping (raw WDMA -> v4l2_vp9_frame_symbol_counts)           */
/* ------------------------------------------------------------------ */
static void vp9_map_counts_eob_coef(unsigned int i, unsigned int j,
				    unsigned int k,
				    struct vdec_vp9_slice_frame_counts *counts,
				    struct v4l2_vp9_frame_symbol_counts *h)
{
	u32 l = 0, m;

	for (m = 0; m < 3; m++) {
		h->coeff[i][j][k][l][m] =
			(u32 (*)[3])&counts->coef_probs[i][j][k].band_0[m];
		h->eob[i][j][k][l][m][0] =
			&counts->eob_branch[i][j][k].band_0[m];
		h->eob[i][j][k][l][m][1] =
			&counts->coef_probs[i][j][k].band_0[m][3];
	}
	for (l = 1; l < 6; l++) {
		for (m = 0; m < 6; m++) {
			h->coeff[i][j][k][l][m] =
				(u32 (*)[3])&counts->coef_probs[i][j][k]
					.band_1_5[l - 1][m];
			h->eob[i][j][k][l][m][0] =
				&counts->eob_branch[i][j][k]
					.band_1_5[l - 1][m];
			h->eob[i][j][k][l][m][1] =
				&counts->coef_probs[i][j][k]
					.band_1_5[l - 1][m][3];
		}
	}
}

static void vp9_map_counts(struct vdec_vp9_slice_counts_map *map,
			   struct vdec_vp9_slice_frame_counts *counts,
			   struct v4l2_vp9_frame_symbol_counts *h)
{
	int i, j, k;

	memset(map, 0, sizeof(*map));
	memset(h, 0, sizeof(*h));
	h->partition = &counts->partition;
	h->intra_inter = &counts->intra_inter;
	h->tx32p = &counts->tx_p32x32;
	h->tx16p = &counts->tx_p16x16;
	h->tx8p = &counts->tx_p8x8;
	h->uv_mode = &counts->uv_mode;
	h->comp = &counts->comp_inter;
	h->comp_ref = &counts->comp_ref;
	h->single_ref = &counts->single_ref;
	h->mv_mode = &counts->inter_mode;
	h->mv_joint = &counts->joint;

	for (i = 0; i < 3; i++)
		memcpy(map->skip[i], counts->skip[i], sizeof(map->skip[0]));
	h->skip = &map->skip;

	for (i = 0; i < 4; i++)
		memcpy(map->y_mode[i], counts->y_mode[i],
		       sizeof(map->y_mode[0]));
	h->y_mode = &map->y_mode;

	for (i = 0; i < 4; i++)
		memcpy(map->filter[i], counts->switchable_interp[i],
		       sizeof(map->filter[0]));
	h->filter = &map->filter;

	for (i = 0; i < 2; i++) {
		memcpy(map->sign[i], counts->mvcomp[i].sign,
		       sizeof(map->sign[0]));
		memcpy(map->classes[i], counts->mvcomp[i].classes,
		       sizeof(map->classes[0]));
		memcpy(map->class0[i], counts->mvcomp[i].class0,
		       sizeof(map->class0[0]));
		for (j = 0; j < 10; j++)
			memcpy(map->bits[i][j], counts->mvcomp[i].bits[j],
			       sizeof(map->bits[0][0]));
		for (j = 0; j < 2; j++)
			memcpy(map->class0_fp[i][j],
			       counts->mvcomp[i].class0_fp[j],
			       sizeof(map->class0_fp[0][0]));
		memcpy(map->fp[i], counts->mvcomp[i].fp,
		       sizeof(map->fp[0]));
		memcpy(map->class0_hp[i], counts->mvcomp[i].class0_hp,
		       sizeof(map->class0_hp[0]));
		memcpy(map->hp[i], counts->mvcomp[i].hp,
		       sizeof(map->hp[0]));
	}
	h->sign = &map->sign;
	h->classes = &map->classes;
	h->class0 = &map->class0;
	h->bits = &map->bits;
	h->class0_fp = &map->class0_fp;
	h->fp = &map->fp;
	h->class0_hp = &map->class0_hp;
	h->hp = &map->hp;

	for (i = 0; i < 4; i++)
		for (j = 0; j < 2; j++)
			for (k = 0; k < 2; k++)
				vp9_map_counts_eob_coef(i, j, k, counts, h);
}

/* ------------------------------------------------------------------ */
/* Hardware register setup (vendor HAL semantics)                      */
/* ------------------------------------------------------------------ */
static int vp9_sw_reset(struct mtk_vcu_vp9_ctx *c)
{
	u32 v;

	vp9_wr(c, B_GCON, 0x00, 1);
	vp9_wr(c, B_MISC, 0xf4, 0);
	vp9_wr(c, B_MISC, 0xec, 1);
	vp9_wr(c, B_GCON, 0x18, 1);
	vp9_wr(c, B_VLD, 0x108, 0x101);
	vp9_wr(c, B_MISC, 0xc8, 0xfdff);
	vp9_wr(c, B_MISC, 0xcc, 0x71e31182);
	vp9_wr(c, B_MISC, 0x178, 0xfffff041);
	vp9_wr(c, B_MISC, 0x84, 2);
	vp9_wr(c, B_VLD, 0x108, 0);
	vp9_wr(c, B_MISC, 0x04, 3);
	vp9_wr(c, B_VP9VLD, 0xa4, 1);
	vp9_wr(c, B_VP9VLD, 0x1a8, 1);
	if (vp9_poll_bits(c, B_VP9VLD, 0x1a8, 1, 0))
		return -ETIMEDOUT;
	v = vp9_rd(c, B_GCON, 0x00);
	(void)v;
	return 0;
}

static int vp9_init_barrel_shifter(struct mtk_vcu_vp9_ctx *c, u64 in_iova,
				   u32 in_len)
{
	u32 v, i;
	int ret;

	vp9_wr(c, B_VLD, 0xb4, lower_32_bits(in_iova) >> 6);
	vp9_wr(c, B_VLD, 0xb8, (lower_32_bits(in_iova) + in_len + 0x200) >> 6);
	vp9_wr(c, B_VLD2, 0xb4, lower_32_bits(in_iova) >> 6);
	vp9_wr(c, B_VLD2, 0xb8,
	       (lower_32_bits(in_iova) + in_len + 0x200) >> 6);
	vp9_wr(c, B_VLD, 0xec, vp9_rd(c, B_VLD, 0xec) | 0x10000000);
	vp9_wr(c, B_VLD2, 0xec, vp9_rd(c, B_VLD2, 0xec) | 0x10000000);
	v = vp9_rd(c, B_VLD, 0xf4);
	if ((v & 0x80000000U) && !(v & 1)) {
		for (i = 0; i < 50000; i++) {
			if (vp9_rd(c, B_VLD, 0xf4) & 1)
				break;
			cpu_relax();
		}
		if (i == 50000)
			return -ETIMEDOUT;
	}
	vp9_wr(c, B_VLD, 0xb0, lower_32_bits(in_iova));
	vp9_wr(c, B_VLD, 0x110,
	       (lower_32_bits(in_iova) + in_len + 0x200) & ~0x3fU);
	for (i = 0; i < 5; i++)
		vp9_wr(c, B_VLD, 0x108, 0x100);
	vp9_wr(c, B_VLD, 0x108, 0);
	vp9_wr(c, B_VLD, 0x8c, 0x100000);
	ret = vp9_poll_bits_timeout(c, B_VLD, 0xe8, 1, 1, 10000);
	if (ret)
		return ret;
	vp9_wr(c, B_VLD, 0x8c, 0x800000);
	for (i = lower_32_bits(in_iova) & 0xf; i; i--) {
		(void)vp9_rd(c, B_VP9VLD, 0);
		(void)vp9_rd(c, B_VP9VLD, 0x20);
	}
	vp9_hw_reset_bits_count(c);
	if (vp9_hw_get_bits_count(c) != 0)
		return -EIO;
	return 0;
}

static void vp9_set_uncompressed(struct mtk_vcu_vp9_ctx *c)
{
	struct vp9_state *s = &c->st;
	u32 v;
	s32 sum1 = 0;
	u32 mask2 = 0, mask3 = 0;
	int i;

	if (s->bitdepth == 10)
		vp9_wr(c, B_VLDTOP, 0x100, 0x22);
	else if (s->bitdepth == 12)
		vp9_wr(c, B_VLDTOP, 0x100, 0x44);

	vp9_wr(c, B_VLDTOP, 0x70, s->width | (s->height << 16));
	vp9_wr(c, B_VLDTOP, 0x68,
	       (((s->height << 10) - 0x400) & 0xffff0000U) +
	       ((s->width + 0x3f) >> 6) - 1);
	vp9_wr(c, B_VP9VLD, 0xa4, 1);

	v = ((s->interp_filter & 0xff) << 24) |
	    ((s->allow_high_precision_mv & 1) << 31) |
	    ((s->seg.temporal_update & 1) << 10) |
	    ((s->seg.update_map & 1) << 9) |
	    ((s->seg.enabled & 1) << 8) |
	    ((s->error_resilient & 1) << 4) |
	    ((s->frame_parallel & 1) << 3) |
	    ((s->lossless & 1) << 2) |
	    ((s->intra_only & 1) << 1) |
	    (s->frame_type & 1);
	if (s->bitdepth == 8 && s->intra_only && s->frame_type)
		v &= ~1U;
	vp9_wr(c, B_VP9VLD, 0xa8, v);

	for (i = 0; i < 8; i++) {
		sum1 += (s32)(s16)s->seg.feature_value[i][2] << (2 * i);
		if (s->seg.feature_enabled[i] & 4)
			mask2 |= 1U << i;
		if (s->seg.feature_enabled[i] & 8)
			mask3 |= 1U << i;
	}
	vp9_wr(c, B_VP9VLD, 0xac,
	       mask3 | ((u32)sum1 << 8) | (mask2 << 24));

	v = ((s->loop_filter_level & 0xff) << 16) |
	    ((s->loop_filter_sharpness & 0xff) << 8) |
	    (s->delta_enabled & 0xf);
	vp9_wr(c, B_PP, 0xd8, v);
	if (s->delta_enabled) {
		u32 rd = (u8)s->ref_deltas[0] |
			 ((u32)(u8)s->ref_deltas[1] << 8) |
			 ((u32)(u8)s->ref_deltas[2] << 16) |
			 ((u32)(u8)s->ref_deltas[3] << 24);
		u32 md = (u8)s->mode_deltas[0] |
			 ((u32)(u8)s->mode_deltas[1] << 8);

		vp9_wr(c, B_PP, 0xdc, rd);
		vp9_wr(c, B_PP, 0xe0, md);
	}
	if (s->seg.enabled) {
		vp9_wr(c, B_PP, 0xe4, s->seg.pack8);
		vp9_wr(c, B_PP, 0xe8, s->seg.packc);
		vp9_wr(c, B_PP, 0xec, s->seg.pack10);
	}
	if (s->lossless)
		vp9_wr(c, B_PP, 0x9c0, 0xe00);
}

static void vp9_set_segmentation(struct mtk_vcu_vp9_ctx *c)
{
	struct vp9_state *s = &c->st;
	u32 v;

	if (!s->seg.enabled)
		return;
	vp9_wr(c, B_VP9VLD, 0x1f0,
	       (u32)s->seg.tree_probs[0] |
	       ((u32)s->seg.tree_probs[1] << 8) |
	       ((u32)s->seg.tree_probs[2] << 16) |
	       ((u32)s->seg.tree_probs[3] << 24));
	v = (u32)s->seg.tree_probs[4] |
	    ((u32)s->seg.tree_probs[5] << 8) |
	    ((u32)s->seg.tree_probs[6] << 16);
	vp9_wr(c, B_VP9VLD, 0x1f4, v);
	v = (u32)s->seg.pred_probs[0] |
	    ((u32)s->seg.pred_probs[1] << 8) |
	    ((u32)s->seg.pred_probs[2] << 16);
	vp9_wr(c, B_VP9VLD, 0x1f8, v);
	vp9_wr(c, B_VLDTOP, 0x118, lower_32_bits(c->seg.iova));
	vp9_wr(c, B_VLDTOP, 0x11c, lower_32_bits(c->seg.iova));
}

static int vp9_wait_bool_init(struct mtk_vcu_vp9_ctx *c)
{
	u32 v;
	int i;

	vp9_wr(c, B_VP9VLD, 0x110, 1);
	for (i = 0; i < 200000; i++) {
		v = vp9_rd(c, B_VP9VLD, 0x110);
		if (v & 0x10000)
			return 0;
		if (!(i & 0x3ff))
			cpu_relax();
	}
	return -ETIMEDOUT;
}

static u32 vp9_read_literal_bool(struct mtk_vcu_vp9_ctx *c, int n)
{
	return vp9_rd(c, B_VP9VLD, 0x80 + 4 * n);
}

static u32 vp9_read_bit_bool(struct mtk_vcu_vp9_ctx *c)
{
	return vp9_rd(c, B_VP9VLD, 0x84) & 1;
}

static u32 vp9_read_tx_mode(struct mtk_vcu_vp9_ctx *c)
{
	u32 v = vp9_read_literal_bool(c, 2) & 3;

	if (v == 3)
		v = 3 + vp9_read_bit_bool(c);
	return v;
}

static int vp9_update_probs(struct mtk_vcu_vp9_ctx *c, u32 cmd)
{
	u32 v;
	int i;

	vp9_wr(c, B_VP9VLD, 0xc8, cmd);
	vp9_wr(c, B_VP9VLD, 0xc8, 0);
	for (i = 0; i < 200000; i++) {
		v = vp9_rd(c, B_VP9VLD, 0xcc);
		if ((v & cmd) == cmd)
			return 0;
		if (!(i & 0x3ff))
			cpu_relax();
	}
	return -ETIMEDOUT;
}

static u32 vp9_read_frame_ref_mode(struct mtk_vcu_vp9_ctx *c)
{
	struct vp9_state *s = &c->st;

	if (s->sign_bias[2] == s->sign_bias[1] &&
	    s->sign_bias[3] == s->sign_bias[1])
		return 0;
	if (!vp9_read_bit_bool(c))
		return 0;
	return vp9_read_bit_bool(c) ? 2 : 1;
}

static int vp9_compressed_header_parse(struct mtk_vcu_vp9_ctx *c)
{
	struct vp9_state *s = &c->st;
	u32 ref_mode;
	int ret;

	ret = vp9_wait_bool_init(c);
	if (ret)
		return ret;
	if (!s->lossless)
		s->tx_mode = vp9_read_tx_mode(c);
	else
		s->tx_mode = 0;
	vp9_wr(c, B_VP9VLD, 0xb4, s->tx_mode);
	if (s->tx_mode == 4) {
		ret = vp9_update_probs(c, 1);
		if (ret)
			return ret;
	}
	ret = vp9_update_probs(c, 2);
	if (ret)
		return ret;
	ret = vp9_update_probs(c, 4);
	if (ret)
		return ret;

	if (!s->intra_only && s->frame_type != 0) {
		ret = vp9_update_probs(c, 8);
		if (ret)
			return ret;
		if (s->interp_filter == 4) {
			ret = vp9_update_probs(c, 0x10);
			if (ret)
				return ret;
		}
		ret = vp9_update_probs(c, 0x20);
		if (ret)
			return ret;
		ref_mode = vp9_read_frame_ref_mode(c);
		s->ref_mode = ref_mode;
		if (ref_mode != 0) {
			if (s->sign_bias[1] == s->sign_bias[2]) {
				s->comp0c = 1;
				s->comp08 = 3;
				s->comp10 = 2;
			} else {
				if (s->sign_bias[1] == s->sign_bias[3]) {
					s->comp0c = 1;
					s->comp08 = 2;
				} else {
					s->comp0c = 2;
					s->comp08 = 1;
				}
				s->comp10 = 3;
			}
		}
		if (ref_mode == 2) {
			ret = vp9_update_probs(c, 0x40);
			if (ret)
				return ret;
		}
		if (ref_mode != 1) {
			ret = vp9_update_probs(c, 0x80);
			if (ret)
				return ret;
		}
		if (ref_mode != 0) {
			ret = vp9_update_probs(c, 0x100);
			if (ret)
				return ret;
		}
		ret = vp9_update_probs(c, 0x200);
		if (ret)
			return ret;
		ret = vp9_update_probs(c, 0x400);
		if (ret)
			return ret;
		ret = vp9_update_probs(c, 0x800);
		if (ret)
			return ret;
		ret = vp9_update_probs(c, 0x1000);
		if (ret)
			return ret;
		if (s->allow_high_precision_mv) {
			ret = vp9_update_probs(c, 0x2000);
			if (ret)
				return ret;
		}
	}
	return 0;
}

static u32 vp9_max_rrf_blk(s32 x)
{
	return (x * 1000 < 0xfa4000) ? 4 : 3;
}

static void vp9_set_sqt_q_table(struct mtk_vcu_vp9_ctx *c)
{
	struct vp9_state *s = &c->st;
	int seg, i;

	for (seg = 0; seg < 8; seg++) {
		u32 *q = s->quant_tbl[seg];
		int base = 1 + seg * 2;

		for (i = 0; i < 2; i++) {
			u32 w;

			vp9_wr(c, B_VLD, 0x260, base - 1 + i);
			if (i == 0)
				w = (q[0] & 0xffff) |
				    ((q[1] & 0xffff) << 16);
			else
				w = (q[2] & 0xffff) |
				    ((q[3] & 0xffff) << 16);
			vp9_wr(c, B_VLD, 0x264, w);
		}
	}
}

static int vp9_set_pic_info(struct mtk_vcu_vp9_ctx *c)
{
	struct vp9_state *s = &c->st;
	u64 ref_y[3], cur_y = c->cur_y_iova;
	u32 ref_w[3], ref_h[3], ref_ysize[3], ref_c[3];
	u32 ysize = (u32)ALIGN((u64)s->width, 64) *
		    (u32)ALIGN((u64)s->height, 64);
	u64 cur_c = cur_y + ysize;
	u32 packed_bias, v, same;
	int i;

	if (s->frame_type == 0 || s->intra_only) {
		for (i = 0; i < 3; i++) {
			ref_y[i] = cur_y;
			ref_w[i] = s->width;
			ref_h[i] = s->height;
		}
	} else {
		for (i = 0; i < 3; i++) {
			u32 idx = s->ref_idx[i];

			if (!c->ref_valid[idx])
				return -EINVAL;
			ref_y[i] = c->ref_iova[idx];
			ref_w[i] = c->ref_w[idx];
			ref_h[i] = c->ref_h[idx];
		}
	}
	for (i = 0; i < 3; i++) {
		ref_ysize[i] = (u32)ALIGN((u64)ref_w[i], 64) *
			       (u32)ALIGN((u64)ref_h[i], 64);
		ref_c[i] = lower_32_bits(ref_y[i]) + ref_ysize[i];
	}

	packed_bias = (s->sign_bias[0] & 1) |
		      ((s->sign_bias[1] & 1) << 1) |
		      ((s->sign_bias[2] & 1) << 2) |
		      ((s->sign_bias[3] & 1) << 3);
	v = (((s->comp0c + s->comp10 * 4) & 0xff) << 24) |
	    ((packed_bias & 0xf) << 16) |
	    ((s->comp08 & 0xff) << 8) |
	    (s->ref_mode & 0xff);
	vp9_wr(c, B_VP9VLD, 0xb0, v);

	same = (!s->error_resilient && s->width == c->last_width &&
		s->height == c->last_height && s->intra_only == 0 &&
		c->last_show_frame != 0);
	s->same_size = same;
	v = vp9_rd(c, B_MV, 0x3c4);
	if (same)
		v |= 1;
	else
		v &= ~1U;
	vp9_wr(c, B_MV, 0x3c4, v);

	vp9_wr(c, B_MV, 0x3c0, lower_32_bits(c->mv.iova) >> 4);
	vp9_wr(c, B_MV, 0x20c, lower_32_bits(c->mv.iova) >> 4);
	if (s->bitdepth != 8)
		vp9_wr(c, B_ARC, 0xcec, 1);

	for (i = 0; i < 3; i++) {
		vp9_wr(c, B_ARC, 0xd28 + 4 * i, lower_32_bits(ref_y[i]));
		vp9_wr(c, B_ARC, 0xd34 + 4 * i, ref_c[i]);
	}

	if (s->frame_type != 0) {
		u32 a8[3], b8[3], valid[3];

		for (i = 0; i < 3; i++) {
			u32 xscale = 0xffffffff, yscale = 0xffffffff;
			u32 xstep = 0, ystep = 0;
			int ok = 0;

			vp9_wr(c, B_ARC, 0xd4c + 4 * i,
			       ref_h[i] | (ref_w[i] << 16));
			if (!((u64)ref_h[i] * 16 < s->height ||
			      (u64)ref_w[i] * 16 < s->width ||
			      (u64)ref_w[i] > (u64)s->width * 2 ||
			      (u64)ref_h[i] > (u64)s->height * 2)) {
				xscale = ((u64)ref_w[i] << 14) / s->width;
				yscale = ((u64)ref_h[i] << 14) / s->height;
				xstep = (xscale & 0xfffffff) >> 10;
				ystep = (yscale & 0xfffffff) >> 10;
				ok = !(xscale == 0x4000 && yscale == 0x4000);
			}
			valid[i] = ok ? 1 : 0;
			if (ok) {
				vp9_wr(c, B_ARC, 0xd40 + 4 * i,
				       ystep | (xstep << 16));
				vp9_wr(c, B_ARC, 0xd58 + 8 * i, xscale);
				vp9_wr(c, B_ARC, 0xd5c + 8 * i, yscale);
				a8[i] = vp9_max_rrf_blk((s32)yscale);
				b8[i] = vp9_max_rrf_blk((s32)xscale);
			} else {
				a8[i] = 7;
				b8[i] = 7;
			}
			vp9_wr(c, B_ARC, 0xd70 + 4 * i,
			       (((ref_w[i] + 15) >> 4) + 3) & ~3U);
		}
		vp9_wr(c, B_ARC, 0xd80,
		       (valid[0] << 8) | (valid[1] << 4) | valid[2]);
		v = (b8[0] << 24) | (b8[1] << 20) | (b8[2] << 16) |
		    (a8[0] << 8) | (a8[1] << 4) | a8[2];
		vp9_wr(c, B_ARC, 0xd7c, v);
	}
	vp9_wr(c, B_ARC, 0xd88, s->mi_rows | (s->mi_cols << 16));
	vp9_wr(c, B_ARC, 0x220, 1);
	vp9_wr(c, B_ARC, 0x224, lower_32_bits(cur_y) >> 9);
	vp9_wr(c, B_ARC, 0x228, lower_32_bits(cur_c) >> 8);
	vp9_wr(c, B_ARC, 0x22c, ((s->width + 0x3f) >> 4) & ~3U);
	vp9_wr(c, B_ARC, 0x238, 3);
	vp9_wr(c, B_ARC, 0x250, 1);
	vp9_wr(c, B_ARC, 0x260, ((s->width + 0x3f) >> 6) * 4 - 1);
	vp9_wr(c, B_ARC, 0x264, ((s->height + 0x3f) >> 6) * 4 - 1);
	vp9_wr(c, B_PP, 0xf0, s->width | (s->height << 16));
	if (s->bitdepth != 8) {
		vp9_wr(c, B_PP, 0xb8c, 1);
		vp9_wr(c, B_PP, 0xb90, 1);
		vp9_wr(c, B_PP, 0xb80, vp9_rd(c, B_PP, 0xb80) & ~4U);
	}
	vp9_wr(c, B_PP, 0x504, 1);
	vp9_set_sqt_q_table(c);
	vp9_wr(c, B_PP, 0x504, 0);
	vp9_wr(c, B_ARC, 0xa60, 0);
	vp9_wr(c, B_ARC, 0x208, s->width);
	vp9_wr(c, B_ARC, 0x20c, s->height);
	return 0;
}

static void vp9_tile_bounds(struct vp9_state *s, u32 row, u32 col,
			    u32 *start_row, u32 *end_row,
			    u32 *start_col, u32 *end_col)
{
	u32 sb_rows = (s->mi_rows + 7) >> 3;
	u32 sb_cols = (s->mi_cols + 7) >> 3;
	u32 sr = ((sb_rows * row) >> s->tile_rows_log2) << 3;
	u32 er = ((sb_rows * (row + 1)) >> s->tile_rows_log2) << 3;
	u32 sc = ((sb_cols * col) >> s->tile_cols_log2) << 3;
	u32 ec = ((sb_cols * (col + 1)) >> s->tile_cols_log2) << 3;

	*start_row = min(s->mi_rows, sr);
	*end_row = min(s->mi_rows, er);
	*start_col = min(s->mi_cols, sc);
	*end_col = min(s->mi_cols, ec);
}

static int vp9_set_tile_info(struct mtk_vcu_vp9_ctx *c)
{
	struct vp9_state *s = &c->st;
	u32 cols = 1U << s->tile_cols_log2;
	u32 rows = 1U << s->tile_rows_log2;
	u32 pos = s->hdr_bytes + s->compressed_hdr_size;
	u32 eff_rows = rows;
	u32 r, col;

	if (pos > c->in_len)
		return -EINVAL;
	for (r = 0; r < rows; r++) {
		for (col = 0; col < cols; col++) {
			u32 rem = c->in_len - pos;
			u32 tsize, tiova, sr, er, sc, ec;
			u32 rows_sb, cols_sb, r0, r1, r2, r3;
			bool last = (r == rows - 1 && col == cols - 1);

			if (last) {
				tsize = rem;
				tiova = lower_32_bits(c->bs.iova) + pos;
			} else {
				const u8 *p;

				if (rem < 4)
					return -EINVAL;
				p = (const u8 *)c->bs.vaddr + pos;
				tsize = ((u32)p[0] << 24) | ((u32)p[1] << 16) |
					((u32)p[2] << 8) | (u32)p[3];
				if (tsize > rem - 4)
					return -EINVAL;
				tiova = lower_32_bits(c->bs.iova) + pos + 4;
				pos += 4;
			}
			if (tsize > c->in_len - pos)
				return -EINVAL;

			vp9_tile_bounds(s, r, col, &sr, &er, &sc, &ec);
			rows_sb = (er - sr + 7) >> 3;
			cols_sb = (ec - sc + 7) >> 3;
			r0 = (((rows_sb * 0x40) + 0x7fc0) & 0x7fc0) |
			     ((cols_sb - 1) & 0x3f);
			r3 = (((tiova - lower_32_bits(c->bs.iova)) << 3) &
			      0x78) + (tsize << 3);
			r2 = tiova & ~0xfU;
			r1 = (tiova << 3) & 0x78;
			vp9_wr(c, B_VP9VLD, 0x104, r3);
			vp9_wr(c, B_VP9VLD, 0x104, r2);
			vp9_wr(c, B_VP9VLD, 0x104, r1);
			vp9_wr(c, B_VP9VLD, 0x104, r0);
			pos += tsize;
		}
	}
	vp9_wr(c, B_VP9VLD, 0xc4,
	       cols + (eff_rows << 16) - 0x10001);
	vp9_wr(c, B_VP9VLD, 0x100, 0);
	vp9_wr(c, B_VLD, 0x140, 0x100014);
	vp9_wr(c, B_VLD2, 0x140, 0x100014);
	if (eff_rows * cols < 9) {
		vp9_wr(c, B_VP9VLD, 0xbc, 0x10111);
	} else {
		vp9_wr(c, B_VLDTOP, 0xb8, lower_32_bits(c->tile.iova));
		vp9_wr(c, B_VP9VLD, 0xbc, 0x111);
	}
	return 0;
}

static int vp9_read_counts(struct mtk_vcu_vp9_ctx *c)
{
	int ret;

	vp9_wr(c, B_VLDTOP, 0x188, 0);
	vp9_wr(c, B_VP9VLD, 0x1dc, 1);
	vp9_wr(c, B_VP9VLD, 0x1e0, lower_32_bits(c->counts.iova));
	vp9_wr(c, B_VP9VLD, 0x1e8, 1);
	ret = vp9_poll_bits_timeout(c, B_VP9VLD, 0x1ec, 1, 1, 10000);
	if (ret)
		return ret;
	dma_sync_sgtable_for_cpu(c->dma_dev, &c->counts.sgt,
				 DMA_BIDIRECTIONAL);
	vp9_dcache_inval((unsigned long)c->counts.vaddr,
			 (unsigned long)c->counts.vaddr + VP9_COUNTS_SIZE);
	return 0;
}

/* ------------------------------------------------------------------ */
/* Public API                                                          */
/* ------------------------------------------------------------------ */
static void vp9_init_state(struct mtk_vcu_vp9_ctx *c)
{
	int i;

	memset(&c->st, 0, sizeof(c->st));
	c->st.bitdepth = 8;
	c->st.frame_type = 0;
	c->st.last_frame_type = 0;
	c->st.ref_deltas[0] = 1;
	c->st.ref_deltas[1] = 0;
	c->st.ref_deltas[2] = -1;
	c->st.ref_deltas[3] = -1;
	for (i = 0; i < 4; i++)
		c->ctx_bank[i] = v4l2_vp9_default_probs;
	for (i = 0; i < 8; i++) {
		c->ref_slot[i] = -1;
		c->ref_iova[i] = 0;
		c->ref_w[i] = 0;
		c->ref_h[i] = 0;
		c->ref_valid[i] = false;
	}
	c->last_width = 0;
	c->last_height = 0;
	c->last_show_frame = 0;
	c->in_len = 0;
	c->parse_valid = false;
	c->have_frame = false;
}

int mtk_vcu_vp9_ctx_parse(struct mtk_vcu_vp9_ctx *c, const u8 *data,
			  size_t len, struct vp9_pic_info *info)
{
	struct vp9_state *s;
	int ret;

	if (!c || !data || !len || len > VP9_BS_SIZE - 0x400)
		return -EINVAL;
	mutex_lock(&c->lock);
	c->parse_valid = false;
	s = &c->st;
	memset(c->bs.vaddr, 0, len + 0x400);
	memcpy(c->bs.vaddr, data, len);
	vp9_dcache_clean((unsigned long)c->bs.vaddr,
			 (unsigned long)c->bs.vaddr + len + 0x400);
	dma_sync_sgtable_for_device(c->dma_dev, &c->bs.sgt,
				    DMA_BIDIRECTIONAL);
	c->in_len = (u32)len;

	ret = parse_uncompressed_header(c, c->bs.vaddr, len, s);
	if (ret) {
		if (ret != -EOPNOTSUPP)
			pr_err("mtk_vcu_vp9: header parse failed %d len=%zu\n",
			       ret, len);
		goto out;
	}
	vp9_compute_quant_tbl(c);
	c->parse_valid = true;
	if (info) {
		info->width = s->width;
		info->height = s->height;
		info->key = (s->frame_type == 0);
		info->show_frame = (s->show_frame != 0);
	}
	pr_debug("mtk_vcu_vp9: parse ok %ux%u key=%d tc=%u tr=%u hdr=%u chdr=%u refmode=%u hp=%u interp=%u\n",
		 s->width, s->height, s->frame_type == 0,
		 s->tile_cols_log2, s->tile_rows_log2, s->hdr_bytes,
		 s->compressed_hdr_size, s->ref_mode,
		 s->allow_high_precision_mv, s->interp_filter);
	ret = 0;
out:
	mutex_unlock(&c->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_vcu_vp9_ctx_parse);

int mtk_vcu_vp9_ctx_decode(struct mtk_vcu_vp9_ctx *c, u64 cur_y_iova,
			   u32 slot, struct vp9_frame_result *res)
{
	struct vp9_state *s;
	struct v4l2_vp9_frame_context *hw_probs = &c->hw_probs;
	struct v4l2_vp9_frame_context *work = &c->work;
	struct v4l2_vp9_frame_context *adapted = &c->adapted;
	struct vdec_vp9_slice_frame_counts *counts;
	struct v4l2_vp9_frame_symbol_counts *ch;
	int ret, i;
	bool frame_is_intra, use_128;

	if (!c || !c->parse_valid)
		return -EINVAL;
	mutex_lock(&c->lock);
	s = &c->st;
	c->cur_y_iova = cur_y_iova;
	c->cur_slot = slot;
	c->cur_width = s->width;
	c->cur_height = s->height;

	ret = mtk_vcu_kensure_power(c->vcu);
	if (ret)
		goto out;
	mtk_vcu_kclear_irq(c->vcu);

	ret = vp9_sw_reset(c);
	if (ret) {
		pr_err("mtk_vcu_vp9: sw_reset timeout\n");
		goto out;
	}
	ret = vp9_init_barrel_shifter(c, c->bs.iova, c->in_len);
	if (ret) {
		pr_err("mtk_vcu_vp9: barrel shifter init failed %d\n", ret);
		goto out;
	}
	/* advance raw reader over the uncompressed header (byte aligned) */
	vp9_hw_advance_bits(c, s->hdr_bytes * 8);

	vp9_set_uncompressed(c);
	vp9_set_segmentation(c);

	*work = c->ctx_bank[s->frame_context_idx];
	vp9_pack_probs(c, work);
	(void)vp9_hw_reset_bits_count(c);

	ret = vp9_compressed_header_parse(c);
	if (ret) {
		pr_err("mtk_vcu_vp9: compressed header failed %d\n", ret);
		goto out;
	}
	(void)vp9_hw_get_bits_count(c);
	ret = vp9_set_pic_info(c);
	if (ret) {
		pr_err("mtk_vcu_vp9: set_pic_info failed %d\n", ret);
		goto out;
	}
	ret = vp9_set_tile_info(c);
	if (ret) {
		pr_err("mtk_vcu_vp9: set_tile_info failed %d\n", ret);
		goto out;
	}
	/* Clear_Counts_Table */
	vp9_wr(c, B_VP9VLD, 0x1a8, 1);
	if (vp9_poll_bits_timeout(c, B_VP9VLD, 0x1a8, 1, 0, 1000)) {
		pr_err("mtk_vcu_vp9: clear counts timeout\n");
		ret = -ETIMEDOUT;
		goto out;
	}
	/* Set_Seg_Prefetch_Size */
	i = vp9_rd(c, B_VLDTOP, 0x124);
	vp9_wr(c, B_VLDTOP, 0x124, (i & 0xffff0000U) | 0x10);

	/* Trigger_Dec */
	if (s->show_existing || s->show_frame == 2) {
		ret = -EOPNOTSUPP;
		goto out;
	}
	if (s->width * s->height > 0x1fe000) {
		vp9_wr(c, B_MISC, 0x160, 0x30ff10);
		vp9_wr(c, B_MISC, 0x1f0, 0x1d00fff);
	}
	vp9_wr(c, B_VP9VLD, 0xb8, 1);

	ret = mtk_vcu_kwait_irq(c->vcu);
	if (ret) {
		pr_err("mtk_vcu_vp9: irq timeout VP9VLD_b8=%#x VLD_b0=%#x MC208=%#x MC224=%#x MC228=%#x MISC4=%#x\n",
		       vp9_rd(c, B_VP9VLD, 0xb8), vp9_rd(c, B_VLD, 0xb0),
		       vp9_rd(c, B_ARC, 0x208), vp9_rd(c, B_ARC, 0x224),
		       vp9_rd(c, B_ARC, 0x228), vp9_rd(c, B_MISC, 4));
		goto out;
	}

	vp9_unpack_probs(c, hw_probs);
	ret = vp9_read_counts(c);
	if (ret) {
		pr_err("mtk_vcu_vp9: counts read failed %d\n", ret);
		goto out;
	}

	frame_is_intra = (s->frame_type == 0 || s->intra_only != 0);
	use_128 = (!frame_is_intra && s->last_frame_type == 0);

	*adapted = c->ctx_bank[s->frame_context_idx];
	if (!s->error_resilient && !s->frame_parallel) {
		counts = (struct vdec_vp9_slice_frame_counts *)c->counts.vaddr;
		ch = &c->counts_helper;
		vp9_map_counts(&c->counts_map, counts, ch);
		v4l2_vp9_adapt_coef_probs(adapted, ch, use_128,
					  frame_is_intra);
		if (!frame_is_intra) {
			u32 flags = 0;

			if (s->allow_high_precision_mv)
				flags |= V4L2_VP9_FRAME_FLAG_ALLOW_HIGH_PREC_MV;
			v4l2_vp9_adapt_noncoef_probs(
				adapted, ch,
				V4L2_VP9_REFERENCE_MODE_SINGLE_REFERENCE,
				s->interp_filter, s->tx_mode, flags);
		}
	}

	/* assemble result context */
	*work = *hw_probs;
	if (!s->error_resilient && !s->frame_parallel) {
		/* coef always adapted from pre-header bank */
		memcpy(work->coef, adapted->coef, sizeof(work->coef));
		if (!frame_is_intra) {
			/* non-coef adapted for inter frames */
			memcpy(work->skip, adapted->skip, sizeof(work->skip));
			memcpy(work->inter_mode, adapted->inter_mode,
			       sizeof(work->inter_mode));
			memcpy(work->interp_filter, adapted->interp_filter,
			       sizeof(work->interp_filter));
			memcpy(work->is_inter, adapted->is_inter,
			       sizeof(work->is_inter));
			memcpy(work->comp_mode, adapted->comp_mode,
			       sizeof(work->comp_mode));
			memcpy(work->single_ref, adapted->single_ref,
			       sizeof(work->single_ref));
			memcpy(work->comp_ref, adapted->comp_ref,
			       sizeof(work->comp_ref));
			memcpy(work->y_mode, adapted->y_mode,
			       sizeof(work->y_mode));
			memcpy(work->uv_mode, adapted->uv_mode,
			       sizeof(work->uv_mode));
			memcpy(work->partition, adapted->partition,
			       sizeof(work->partition));
			memcpy(work->tx8, adapted->tx8, sizeof(work->tx8));
			memcpy(work->tx16, adapted->tx16, sizeof(work->tx16));
			memcpy(work->tx32, adapted->tx32, sizeof(work->tx32));
			memcpy(&work->mv, &adapted->mv, sizeof(work->mv));
		}
	}
	if (s->refresh_frame_context)
		c->ctx_bank[s->frame_context_idx] = *work;

	/* Swap_Frame_Buffers: update reference map from refresh flags */
	for (i = 0; i < 8; i++) {
		if (s->refresh_frame_flags & (1U << i)) {
			c->ref_slot[i] = (int)slot;
			c->ref_iova[i] = cur_y_iova;
			c->ref_w[i] = s->width;
			c->ref_h[i] = s->height;
			c->ref_valid[i] = true;
		}
	}
	c->last_width = s->width;
	c->last_height = s->height;
	if (!s->show_existing)
		c->last_show_frame = s->show_frame;
	c->parse_valid = false;
	if (res) {
		res->key = (s->frame_type == 0);
		res->show_frame = (s->show_frame != 0);
	}
	ret = 0;
out:
	mutex_unlock(&c->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_vcu_vp9_ctx_decode);

void mtk_vcu_vp9_ctx_reset(struct mtk_vcu_vp9_ctx *c)
{
	if (!c)
		return;
	mutex_lock(&c->lock);
	vp9_init_state(c);
	mutex_unlock(&c->lock);
}
EXPORT_SYMBOL_GPL(mtk_vcu_vp9_ctx_reset);

struct mtk_vcu_vp9_ctx *mtk_vcu_vp9_ctx_create(struct mtk_vcu *vcu,
					       struct device *dma_dev)
{
	struct mtk_vcu_vp9_ctx *c;
	int ret;

	c = kzalloc(sizeof(*c), GFP_KERNEL);
	if (!c)
		return NULL;
	c->vcu = vcu;
	c->dma_dev = dma_dev;
	mutex_init(&c->lock);
	c->regs = ioremap(VP9_VDEC_BASE, VP9_VDEC_SIZE);
	if (!c->regs) {
		kfree(c);
		return NULL;
	}
	ret = vp9_buf_alloc(dma_dev, &c->bs, VP9_BS_SIZE);
	if (ret)
		goto err;
	ret = vp9_buf_alloc(dma_dev, &c->mv, VP9_MV_SIZE);
	if (ret)
		goto err;
	ret = vp9_buf_alloc(dma_dev, &c->seg, VP9_SEG_SIZE);
	if (ret)
		goto err;
	ret = vp9_buf_alloc(dma_dev, &c->tile, VP9_TILE_SIZE);
	if (ret)
		goto err;
	ret = vp9_buf_alloc(dma_dev, &c->counts, VP9_COUNTS_SIZE);
	if (ret)
		goto err;
	vp9_init_state(c);
	c->have_frame = true;
	return c;
err:
	vp9_buf_free(dma_dev, &c->counts);
	vp9_buf_free(dma_dev, &c->tile);
	vp9_buf_free(dma_dev, &c->seg);
	vp9_buf_free(dma_dev, &c->mv);
	vp9_buf_free(dma_dev, &c->bs);
	if (c->regs)
		iounmap(c->regs);
	mutex_destroy(&c->lock);
	kfree(c);
	return NULL;
}
EXPORT_SYMBOL_GPL(mtk_vcu_vp9_ctx_create);

void mtk_vcu_vp9_ctx_destroy(struct mtk_vcu_vp9_ctx *c)
{
	if (!c)
		return;
	vp9_buf_free(c->dma_dev, &c->counts);
	vp9_buf_free(c->dma_dev, &c->tile);
	vp9_buf_free(c->dma_dev, &c->seg);
	vp9_buf_free(c->dma_dev, &c->mv);
	vp9_buf_free(c->dma_dev, &c->bs);
	if (c->regs)
		iounmap(c->regs);
	mutex_destroy(&c->lock);
	kfree(c);
}
EXPORT_SYMBOL_GPL(mtk_vcu_vp9_ctx_destroy);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek MT6789 direct in-kernel VP9 decoder");
