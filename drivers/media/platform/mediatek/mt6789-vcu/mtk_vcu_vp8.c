// SPDX-License-Identifier: GPL-2.0-only
/*
 * mtk_vcu_vp8 - direct in-kernel VP8 decoder for the MT6789 VDEC.
 *
 * The register programming, probability handling and frame-header parser
 * were ported from the vendor libvcodecdrv_v3a VP8 HAL
 * (docs/vcodec/VP8_DIRECT_REGS.md).  VP8 is decoded without v3avpud or
 * /dev/vcu: the kernel owns the work buffers, the three reference frame
 * slots and the probability/bootstrap state, and programs the hardware
 * through the mtk_vcu register window.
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

#include "mtk_vcu_kapi.h"
#include "mtk_vcu_vp8.h"

#define VP8_VDEC_BASE		0x16000000UL
#define VP8_VDEC_SIZE		0x40000UL
#define VP8_HDR_SIZE		0xf90
#define VP8_BS_SIZE		0x501000UL
#define VP8_W0_SIZE		0x40000
#define VP8_W1_SIZE		0xf000
#define VP8_W2_SIZE		0x1e000
#define VP8_INTERNAL_WORDS	0x440

/* block offsets relative to 0x16000000 */
#define B_SOC		0x00000
#define B_GCON		0x2f000
#define B_MISC		0x25000
#define B_VLD		0x20000
#define B_VLDTOP	0x20800
#define B_MC		0x21000
#define B_MV		0x23000
#define B_PP		0x24000
#define B_VP8VLD2	0x26800
#define B_VP8VLD	0x27800

/* reference frame indices */
#define VP8_REF_LAST	0
#define VP8_REF_GOLD	1
#define VP8_REF_ALT	2

struct vp8_buf {
	struct sg_table sgt;
	struct page **pages;
	int npages;
	dma_addr_t iova;
	void *vaddr;
	u32 size;
};

struct mtk_vcu_vp8_ctx {
	struct mtk_vcu *vcu;
	struct device *dma_dev;
	void __iomem *regs;
	struct mutex lock;

	u8 *hdr;
	u32 internal[VP8_INTERNAL_WORDS];

	struct vp8_buf bs;
	struct vp8_buf w0;
	struct vp8_buf w1;
	struct vp8_buf w2;

	u32 vis_w, vis_h;
	u32 bw, bh;
	bool have_dims;

	int ref_slot[3];
	u64 ref_iova[3];
	bool ref_valid[3];

	u32 cur_slot;
	u64 cur_y_iova;
	bool parse_valid;
};

#include "mtk_vcu_vp8_tables.h"

static inline s32 vp8_clamp(s32 v, s32 lo, s32 hi)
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
static inline void vp8_dcache_clean(unsigned long start, unsigned long end)
{
	unsigned long a;

	asm volatile("dsb ishst" ::: "memory");
	for (a = start & ~63UL; a < end; a += 64)
		asm volatile("dc cvac, %0" :: "r"(a) : "memory");
	asm volatile("dsb ish" ::: "memory");
}

static inline void vp8_dcache_inval(unsigned long start, unsigned long end)
{
	unsigned long a;

	asm volatile("dsb ishst" ::: "memory");
	for (a = start & ~63UL; a < end; a += 64)
		asm volatile("dc ivac, %0" :: "r"(a) : "memory");
	asm volatile("dsb ish" ::: "memory");
}

static void vp8_buf_free(struct device *dma_dev, struct vp8_buf *b)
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

static int vp8_buf_alloc(struct device *dma_dev, struct vp8_buf *b, u32 size)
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
	vp8_dcache_clean((unsigned long)b->vaddr,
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
/* Register access (vendor HAL semantics)                              */
/* ------------------------------------------------------------------ */
static inline u32 vp8_rd(struct mtk_vcu_vp8_ctx *c, u32 blk, u32 off)
{
	return readl(c->regs + blk + off);
}

static inline void vp8_wr(struct mtk_vcu_vp8_ctx *c, u32 blk, u32 off, u32 v)
{
	writel(v, c->regs + blk + off);
	dsb(sy);
}

static inline u32 h8(struct mtk_vcu_vp8_ctx *c, u32 o)
{
	return c->hdr[o];
}

static inline u32 h16u(struct mtk_vcu_vp8_ctx *c, u32 o)
{
	u16 v;

	memcpy(&v, c->hdr + o, 2);
	return v;
}

static inline s16 h16s(struct mtk_vcu_vp8_ctx *c, u32 o)
{
	s16 v;

	memcpy(&v, c->hdr + o, 2);
	return v;
}

static inline void s16h(struct mtk_vcu_vp8_ctx *c, u32 o, s16 v)
{
	memcpy(c->hdr + o, &v, 2);
}

static inline void su16h(struct mtk_vcu_vp8_ctx *c, u32 o, u16 v)
{
	memcpy(c->hdr + o, &v, 2);
}

static inline u32 h32(struct mtk_vcu_vp8_ctx *c, u32 o)
{
	u32 v;

	memcpy(&v, c->hdr + o, 4);
	return v;
}

static inline void s32h(struct mtk_vcu_vp8_ctx *c, u32 o, u32 v)
{
	memcpy(c->hdr + o, &v, 4);
}

#define W_SOC(c, o, v)		vp8_wr(c, B_SOC, o, v)
#define W_GCON(c, o, v)		vp8_wr(c, B_GCON, o, v)
#define W_MISC(c, o, v)		vp8_wr(c, B_MISC, o, v)
#define R_MISC(c, o)		vp8_rd(c, B_MISC, o)
#define W_VLD(c, o, v)		vp8_wr(c, B_VLD, o, v)
#define R_VLD(c, o)		vp8_rd(c, B_VLD, o)
#define W_VLDTOP(c, o, v)	vp8_wr(c, B_VLDTOP, o, v)
#define R_VLDTOP(c, o)		vp8_rd(c, B_VLDTOP, o)
#define W_MC(c, o, v)		vp8_wr(c, B_MC, o, v)
#define R_MC(c, o)		vp8_rd(c, B_MC, o)
#define W_MV(c, o, v)		vp8_wr(c, B_MV, o, v)
#define W_PP(c, o, v)		vp8_wr(c, B_PP, o, v)
#define R_PP(c, o)		vp8_rd(c, B_PP, o)
#define W_VP8VLD(c, o, v)	vp8_wr(c, B_VP8VLD, o, v)
#define R_VP8VLD(c, o)		vp8_rd(c, B_VP8VLD, o)
#define W_VP8VLD2(c, o, v)	vp8_wr(c, B_VP8VLD2, o, v)
#define R_VP8VLD2(c, o)		vp8_rd(c, B_VP8VLD2, o)

static void vp8_set_seg_id_addr(struct mtk_vcu_vp8_ctx *c, u32 addr)
{
	W_VLDTOP(c, 0x3c, addr);
}

/* Hardware barrel shifter: every access advances the bit position. */
static u32 vp8_vld_get_bits(struct mtk_vcu_vp8_ctx *c, int win, u32 nbits)
{
	u32 base = B_VP8VLD + (win ? 0x200 : 0);
	u32 k = nbits >> 5;
	u32 w;

	while (k--)
		(void)readl(c->regs + base + 0x80);
	w = readl(c->regs + base);
	(void)readl(c->regs + base + ((nbits & 0x1f) << 2));
	return w >> ((32 - nbits) & 31);
}

static u32 vp8_vld_read_literal(struct mtk_vcu_vp8_ctx *c, int n)
{
	return readl(c->regs + B_VP8VLD + 0x80 + 4 * n);
}

static u32 vp8_reverse_integer(u32 x, int n)
{
	u32 r = 0;
	int i;

	for (i = 0; i < n; i++)
		r = ((x >> (i * 8)) & 0xff) | (r << 8);
	return r;
}

static void vp8_version_cfg(u32 version, u32 *flags)
{
	u32 v = *flags & ~0xfu;

	switch (version) {
	case 1:
		v |= 6;
		break;
	case 2:
		v |= 5;
		break;
	case 3:
		v |= 0xf;
		break;
	default:
		break;
	}
	*flags = v;
}

static int vp8_wait_vld_fetch_ok(struct mtk_vcu_vp8_ctx *c, int win)
{
	u32 v;
	int i;

	if (!win) {
		v = R_VLD(c, 0xe8);
		if (!(v & 1)) {
			for (i = 0; i < 0x1000; i++) {
				v = R_VLD(c, 0xe8);
				if (v & 1)
					break;
			}
			if (!(v & 1))
				return 0;
		}
	} else {
		v = R_VP8VLD2(c, 0xe8);
		if (!(v & 1)) {
			for (i = 0; i < 0x1000; i++) {
				v = R_VP8VLD2(c, 0xe8);
				if (v & 1)
					break;
			}
			if (!(v & 1))
				return 0;
		}
	}
	v = R_VLD(c, 0xf4);
	if (v & 0x8000) {
		for (i = 0; i < 50000; i++) {
			v = R_VLD(c, 0xf4);
			if (v & 1)
				return 1;
		}
		return 0;
	}
	return 1;
}

static int vp8_init_barrel_shifter(struct mtk_vcu_vp8_ctx *c, int win)
{
	u32 v;
	int tries, n, i;

	v = R_VLD(c, 0xf4);
	if (v & 0x8000) {
		for (i = 0; i < 0x1000; i++) {
			v = R_VLD(c, 0xf4);
			if (v & 1)
				break;
		}
	}
	if (!win) {
		W_VLD(c, 0xb4, h32(c, 0x24) >> 6);
		W_VLD(c, 0xb8, h32(c, 0x28) >> 6);
	} else {
		W_VP8VLD2(c, 0xb4, h32(c, 0x24) >> 6);
		W_VP8VLD2(c, 0xb8, h32(c, 0x28) >> 6);
	}
	n = h32(c, 0x14) & 0xf;
	tries = 5;
	do {
		if (!win) {
			W_VLD(c, 0xb0, h32(c, 0x18));
			W_VLD(c, 0x110, h32(c, 0x38));
			W_VLD(c, 0x108, 0x100);
			W_VLD(c, 0x108, 0);
			W_VLD(c, 0x8c, 0x100000);
			if (vp8_wait_vld_fetch_ok(c, 0)) {
				W_VLD(c, 0x8c, 0x800000);
				goto ok;
			}
		} else {
			W_VP8VLD2(c, 0xb0, h32(c, 0x18));
			W_VP8VLD2(c, 0x110, h32(c, 0x38));
			W_VP8VLD2(c, 0x108, 0x100);
			W_VP8VLD2(c, 0x108, 0);
			W_VP8VLD2(c, 0x8c, 0x100000);
			if (vp8_wait_vld_fetch_ok(c, 1)) {
				W_VP8VLD2(c, 0x8c, 0x800000);
				goto ok;
			}
		}
		tries--;
	} while (tries);
	return 0;
ok:
	while (n--)
		vp8_vld_get_bits(c, win, 8);
	return 1;
}

static void vp8_reset_vld(struct mtk_vcu_vp8_ctx *c, int win)
{
	u32 v;

	W_SOC(c, 0xf000, 1);
	W_SOC(c, 0xf0f0, 0x40000004);
	W_GCON(c, 0, 1);
	v = R_MISC(c, 0xf4);
	W_MISC(c, 0xf4, v & ~1u);
	W_GCON(c, 0, 1);
	if (!win) {
		W_VLD(c, 0x108, 0x101);
		W_MISC(c, 0x84, 1);
		W_MISC(c, 0xc8, 0xff7f);
		W_MISC(c, 0xcc, 0x71201102);
		W_MISC(c, 0x178, 0xfffffffb);
		v = R_MC(c, 0x920);
		W_MC(c, 0x920, v | 0x1000000);
		W_VLD(c, 0x108, 0);
	} else {
		W_VP8VLD2(c, 0x108, 0x101);
		W_MISC(c, 0x84, 1);
		W_MISC(c, 0xc8, 0xff7f);
		W_MISC(c, 0xcc, 0x71201102);
		W_MISC(c, 0x178, 0xfffffffb);
		v = R_MC(c, 0x920);
		W_MC(c, 0x920, v | 0x1000000);
		W_VP8VLD2(c, 0x108, 0);
	}
	W_GCON(c, 0x18, 1);
	W_MISC(c, 0xec, 1);
	W_VP8VLD(c, 0xa4, 1);
	W_MISC(c, 0x160, 0x65ff10);
}

static int vp8_dec_reset(struct mtk_vcu_vp8_ctx *c, int win)
{
	int retries = 0;

	vp8_reset_vld(c, 0);
	if (!win) {
		while (!vp8_init_barrel_shifter(c, 0)) {
			if (++retries > 10)
				return -EIO;
			vp8_reset_vld(c, 0);
		}
		W_VP8VLD(c, 0x144, 1);
		W_VP8VLD(c, 0x144, 0);
		vp8_reset_vld(c, 1);
		W_VP8VLD2(c, 0xb4, h32(c, 0x24) >> 6);
		W_VP8VLD2(c, 0xb8, h32(c, 0x28) >> 6);
	} else {
		vp8_reset_vld(c, 1);
	}
	W_MISC(c, 4, 1);
	return 0;
}

/* ------------------------------------------------------------------ */
/* Probability tables                                                  */
/* ------------------------------------------------------------------ */
static void vp8_flush_ctx_probs(struct mtk_vcu_vp8_ctx *c, const u8 *p,
				int mode)
{
	if (!mode) {
		W_VP8VLD(c, 0x120, 0x8080a2a4);
		W_VP8VLD(c, 0x108, 0x0c);
		W_VP8VLD(c, 0x10c, 0x93ac92e1);
		W_VP8VLD(c, 0x10c, 0x009c27d6);
		W_VP8VLD(c, 0x108, 0x10);
		W_VP8VLD(c, 0x10c, 0x4b848180);
		W_VP8VLD(c, 0x10c, 0xefceb291);
		W_VP8VLD(c, 0x10c, 0x0000fefe);
		W_VP8VLD(c, 0x108, 0x14);
		W_VP8VLD(c, 0x10c, 0xeb77aacc);
		W_VP8VLD(c, 0x10c, 0x00e4e68c);
		W_VP8VLD(c, 0x108, 0x18);
		W_VP8VLD(c, 0x10c, 0x4a828280);
		W_VP8VLD(c, 0x10c, 0xeccbb494);
		W_VP8VLD(c, 0x10c, 0x0000fefe);
		return;
	}
	W_VP8VLD(c, 0x108, 4);
	W_VP8VLD(c, 0x10c, p[0] | ((u32)p[1] << 8) |
		 ((u32)p[2] << 16) | ((u32)p[3] << 24));
	W_VP8VLD(c, 0x108, 8);
	W_VP8VLD(c, 0x10c, p[4] | ((u32)p[5] << 8) | ((u32)p[6] << 16));
	W_VP8VLD(c, 0x120, p[0x43a] | ((u32)p[0x427] << 8) |
		 ((u32)p[0x43b] << 16) | ((u32)p[0x428] << 24));
	W_VP8VLD(c, 0x108, 0x0c);
	W_VP8VLD(c, 0x10c, p[0x429] | ((u32)p[0x42a] << 8) |
		 ((u32)p[0x42b] << 16) | ((u32)p[0x42c] << 24));
	W_VP8VLD(c, 0x10c, p[0x42d] | ((u32)p[0x42e] << 8) |
		 ((u32)p[0x42f] << 16));
	W_VP8VLD(c, 0x108, 0x10);
	W_VP8VLD(c, 0x10c, p[0x430] | ((u32)p[0x431] << 8) |
		 ((u32)p[0x432] << 16) | ((u32)p[0x433] << 24));
	W_VP8VLD(c, 0x10c, p[0x434] | ((u32)p[0x435] << 8) |
		 ((u32)p[0x436] << 16) | ((u32)p[0x437] << 24));
	W_VP8VLD(c, 0x10c, p[0x438] | ((u32)p[0x439] << 8));
	W_VP8VLD(c, 0x108, 0x14);
	W_VP8VLD(c, 0x10c, p[0x43c] | ((u32)p[0x43d] << 8) |
		 ((u32)p[0x43e] << 16) | ((u32)p[0x43f] << 24));
	W_VP8VLD(c, 0x10c, p[0x440] | ((u32)p[0x441] << 8) |
		 ((u32)p[0x442] << 16));
	W_VP8VLD(c, 0x108, 0x18);
	W_VP8VLD(c, 0x10c, p[0x443] | ((u32)p[0x444] << 8) |
		 ((u32)p[0x445] << 16) | ((u32)p[0x446] << 24));
	W_VP8VLD(c, 0x10c, p[0x447] | ((u32)p[0x448] << 8) |
		 ((u32)p[0x449] << 16) | ((u32)p[0x44a] << 24));
	W_VP8VLD(c, 0x10c, p[0x44b] | ((u32)p[0x44c] << 8));
}

static void vp8_flush_coef_probs(struct mtk_vcu_vp8_ctx *c, const u8 *p)
{
	int grp, row, blk, k;
	u32 idx = 0;

	for (grp = 0; grp < 4; grp++) {
		const u8 *rp = p + 7 + grp * 0x108;

		for (row = 0; row < 8; row++) {
			const u8 *bp = rp + row * 0x21;

			for (blk = 0; blk < 3; blk++) {
				const u8 *cp = bp + blk * 0xb;
				u32 word = 0;

				W_VP8VLD(c, 0x100, idx);
				for (k = 0; k < 0xb; k++) {
					u32 sh = (k & 3) << 3;

					if ((k & 3) == 0)
						word = 0;
					word |= ((u32)cp[k]) << sh;
					if ((k & 3) == 3)
						W_VP8VLD(c, 0x104, word);
				}
				W_VP8VLD(c, 0x104, word);
				idx += 4;
			}
		}
	}
}

static void vp8_load_coef_probs(struct mtk_vcu_vp8_ctx *c, u8 *p)
{
	int grp, row, blk;
	u32 idx = 0;

	for (grp = 0; grp < 4; grp++) {
		for (row = 0; row < 8; row++) {
			u8 *base = p + 0x11 + grp * 0x108 + row * 0x21;

			for (blk = 0; blk < 3; blk++) {
				u8 *q = base + blk * 0xb;
				u32 w;

				W_VP8VLD(c, 0x100, idx + blk * 4);
				w = R_VP8VLD(c, 0x104);
				memcpy(q - 10, &w, 4);
				w = R_VP8VLD(c, 0x104);
				memcpy(q - 6, &w, 4);
				w = R_VP8VLD(c, 0x104);
				q[-2] = (u8)w;
				q[-1] = (u8)(w >> 8);
				q[0] = (u8)(w >> 16);
			}
			idx += 0xc;
		}
	}
}

static void vp8_load_ctx_probs(struct mtk_vcu_vp8_ctx *c, u8 *p)
{
	u32 w;

	W_VP8VLD(c, 0x108, 4);
	w = R_VP8VLD(c, 0x10c);
	memcpy(p, &w, 4);
	W_VP8VLD(c, 0x108, 8);
	w = R_VP8VLD(c, 0x10c);
	p[4] = (u8)w;
	p[5] = (u8)(w >> 8);
	p[6] = (u8)(w >> 16);
	w = R_VP8VLD(c, 0x120);
	p[0x43a] = (u8)w;
	p[0x43b] = (u8)(w >> 16);
	p[0x427] = (u8)(w >> 8);
	p[0x428] = (u8)(w >> 24);
	W_VP8VLD(c, 0x108, 0x0c);
	w = R_VP8VLD(c, 0x10c);
	memcpy(p + 0x429, &w, 4);
	w = R_VP8VLD(c, 0x10c);
	p[0x42d] = (u8)w;
	p[0x42e] = (u8)(w >> 8);
	p[0x42f] = (u8)(w >> 16);
	W_VP8VLD(c, 0x108, 0x10);
	w = R_VP8VLD(c, 0x10c);
	memcpy(p + 0x430, &w, 4);
	w = R_VP8VLD(c, 0x10c);
	memcpy(p + 0x434, &w, 4);
	w = R_VP8VLD(c, 0x10c);
	memcpy(p + 0x438, &w, 2);
	W_VP8VLD(c, 0x108, 0x14);
	w = R_VP8VLD(c, 0x10c);
	memcpy(p + 0x43c, &w, 4);
	w = R_VP8VLD(c, 0x10c);
	p[0x440] = (u8)w;
	p[0x441] = (u8)(w >> 8);
	p[0x442] = (u8)(w >> 16);
	W_VP8VLD(c, 0x108, 0x18);
	w = R_VP8VLD(c, 0x10c);
	memcpy(p + 0x443, &w, 4);
	w = R_VP8VLD(c, 0x10c);
	memcpy(p + 0x447, &w, 4);
	w = R_VP8VLD(c, 0x10c);
	memcpy(p + 0x44b, &w, 2);
}

static int vp8_hw_acc_coef(struct mtk_vcu_vp8_ctx *c)
{
	u32 v;
	int i;

	W_VP8VLD(c, 0x148, 1);
	for (i = 0; i < 1000000; i++) {
		v = R_VP8VLD(c, 0x148);
		if (!v)
			return 0;
	}
	return -ETIMEDOUT;
}

static int vp8_hw_acc_mv(struct mtk_vcu_vp8_ctx *c)
{
	u32 v;
	int i;

	W_VP8VLD(c, 0x14c, 1);
	for (i = 0; i < 1000000; i++) {
		v = R_VP8VLD(c, 0x14c);
		if (!v)
			return 0;
	}
	return -ETIMEDOUT;
}

/* ------------------------------------------------------------------ */
/* Dequantization                                                      */
/* ------------------------------------------------------------------ */
static void vp8_init_deq(struct mtk_vcu_vp8_ctx *c, const u8 *qmask)
{
	int t, i;

	for (t = 0; t < 6; t++) {
		u32 base;
		s32 q;
		int is_dc;

		if (!qmask[t])
			continue;
		base = (t & ~1) * 0x100;
		q = h16s(c, 0xc2 + t * 2);
		is_dc = (t < 5) && ((1U << t) & 0x16U);
		if (is_dc) {
			for (i = 0; i < 128; i++) {
				s32 idx = vp8_clamp(q + i, 0, 127);
				s32 v = vp8_dc_qlookup[idx];

				if (t == 4) {
					if (v > 132)
						v = 132;
				} else if (t == 2) {
					v <<= 1;
				}
				s16h(c, 0x96e + base + i * 4, (s16)v);
			}
		} else {
			for (i = 0; i < 128; i++) {
				s32 idx = vp8_clamp(q + i, 0, 127);
				s32 v = vp8_ac_qlookup[idx];

				if (t == 3) {
					v = (v * 155) / 100;
					if (v < 8)
						v = 8;
				}
				s16h(c, 0x970 + base + i * 4, (s16)v);
			}
		}
	}
}

static void vp8_mb_init_dequantizer(struct mtk_vcu_vp8_ctx *c)
{
	u32 flags = h32(c, 0x94);
	int i;

	for (i = 0; i < 4; i++) {
		int qi;
		u16 a, b;

		if (flags & (1U << 6)) {
			if (flags & (1U << 9)) {
				qi = (s8)c->hdr[0x9c + i];
			} else {
				qi = vp8_clamp((s32)h16s(c, 0xc2) +
					       (s8)c->hdr[0x9c + i], 0, 127);
			}
		} else {
			qi = h16s(c, 0xc2);
		}
		if (qi < 0)
			qi = 0;
		if (qi > 127)
			qi = 127;

		a = h16u(c, 0xb6e + qi * 4);
		b = h16u(c, 0xb70 + qi * 4);
		W_VLD(c, 0x260, i * 0x10);
		W_VLD(c, 0x264, ((u32)a << 16) | b);

		a = h16u(c, 0x96e + qi * 4);
		b = h16u(c, 0x970 + qi * 4);
		W_VLD(c, 0x260, i * 0x10 + 4);
		W_VLD(c, 0x264, ((u32)a << 16) | b);

		a = h16u(c, 0xd6e + qi * 4);
		b = h16u(c, 0xd70 + qi * 4);
		W_VLD(c, 0x260, i * 0x10 + 8);
		W_VLD(c, 0x264, ((u32)a << 16) | b);
	}
}

/* ------------------------------------------------------------------ */
/* Internal SRAM save/restore                                          */
/* ------------------------------------------------------------------ */
static int vp8_write_internal_sram(struct mtk_vcu_vp8_ctx *c)
{
	u32 base;
	int k, ret;

	ret = vp8_dec_reset(c, 0);
	if (ret)
		return ret;
	{
		u32 r = R_VLDTOP(c, 0x3c);

		base = ((r >> 2) & ~3U) + 0x10000;
	}
	for (k = 0; k < 0x110; k++) {
		u32 idx = base + 4 * k;

		W_MC(c, 0x93c, idx + 3);
		W_MC(c, 0x940, c->internal[4 * k + 3]);
		W_MC(c, 0x93c, idx + 2);
		W_MC(c, 0x940, c->internal[4 * k + 2]);
		W_MC(c, 0x93c, idx + 1);
		W_MC(c, 0x940, c->internal[4 * k + 1]);
		W_MC(c, 0x93c, idx);
		W_MC(c, 0x940, c->internal[4 * k]);
	}
	return 0;
}

static void vp8_read_internal_sram(struct mtk_vcu_vp8_ctx *c)
{
	u32 base = (R_VLDTOP(c, 0x3c) >> 2) & ~3U;
	int k;

	for (k = 0; k < 0x110; k++) {
		u32 idx = base + 4 * k;

		W_MC(c, 0x93c, idx + 3);
		c->internal[4 * k + 3] = R_MC(c, 0x940);
		W_MC(c, 0x93c, idx + 2);
		c->internal[4 * k + 2] = R_MC(c, 0x940);
		W_MC(c, 0x93c, idx + 1);
		c->internal[4 * k + 1] = R_MC(c, 0x940);
		W_MC(c, 0x93c, idx);
		c->internal[4 * k] = R_MC(c, 0x940);
	}
}

/* ------------------------------------------------------------------ */
/* Frame header parser                                                 */
/* ------------------------------------------------------------------ */
static void vp8_cur_advance(struct mtk_vcu_vp8_ctx *c, u32 n)
{
	u32 v = h32(c, 0x14) + n;

	if (h32(c, 0x20) <= v)
		v = (v - h32(c, 0x20)) + h32(c, 0x1c);
	s32h(c, 0x14, v);
	v = h32(c, 0x18) + n;
	if (h32(c, 0x28) <= v)
		v = (v - h32(c, 0x28)) + h32(c, 0x24);
	s32h(c, 0x18, v);
}

static int vp8_parse_frame_header(struct mtk_vcu_vp8_ctx *c)
{
	u8 *h = c->hdr;
	u32 r24, u9, u10, fl;
	int key, i14, ret;
	int i, j;

	r24 = vp8_vld_get_bits(c, 0, 24);
	u9 = vp8_reverse_integer(r24, 3);
	u10 = (u9 & 0xf) >> 1;
	h[0xc] = (u8)u10;
	h[1] = (u8)((u9 & 0x1f) >> 4);
	h[0] = (u8)(u9 & 1);
	s32h(c, 0x2c, u9 >> 5);
	u10 = h32(c, 0x30) - 3;
	s32h(c, 0x30, u10);
	if (u10 < (u9 >> 5))
		return -EINVAL;
	s32h(c, 0x30, u10 - (u9 >> 5));

	fl = h32(c, 0x94);
	vp8_version_cfg((u9 & 0xf) >> 1, &fl);
	key = h[0];

	if (key == 0) {
		u32 sync, raw_w, raw_h;

		sync = vp8_vld_get_bits(c, 0, 24);
		if (sync != 0x9d012a) {
			pr_err("vp8: bad keyframe sync %#x\n", sync);
			return -EINVAL;
		}
		raw_w = vp8_reverse_integer(vp8_vld_get_bits(c, 0, 16), 2);
		s32h(c, 4, raw_w & 0x3fff);
		h[2] = (u8)(raw_w >> 14);
		raw_h = vp8_reverse_integer(vp8_vld_get_bits(c, 0, 16), 2);
		h[3] = (u8)(raw_h >> 14);
		s32h(c, 8, raw_h & 0x3fff);
		s32h(c, 0x30, h32(c, 0x30) - 7);
		raw_w &= 0x3fff;
		raw_h &= 0x3fff;
		if (!c->have_dims) {
			c->vis_w = raw_w;
			c->vis_h = raw_h;
			c->bw = ALIGN(raw_w, 16);
			c->bh = ALIGN(raw_h, 32);
			c->have_dims = true;
		}
		if (ALIGN(raw_w, 16) != c->bw ||
		    ALIGN(raw_h, 32) != c->bh) {
			pr_err("vp8: resolution change %ux%u -> %ux%u\n",
			       c->vis_w, c->vis_h, raw_w, raw_h);
			return -EINVAL;
		}
		i14 = 10;
	} else {
		if (!c->have_dims)
			return -EINVAL;
		i14 = 3;
	}

	/* keyframe preserves the encoded (unaligned) hdr w/h if they match */
	if (key == 0 && (ALIGN(h32(c, 4), 16) != c->bw ||
			 ALIGN(h32(c, 8), 32) != c->bh)) {
		s32h(c, 4, c->bw);
		s32h(c, 8, c->bh);
	}
	{
		u32 w = h32(c, 4), hh = h32(c, 8);

		if (!w || !hh)
			return -EINVAL;
		W_VLDTOP(c, 0x68,
			 ((((w + 0xf) >> 4) - 1) & 0x3ff) +
			 ((hh * 0x1000 + 0x3fff000U) & 0x3ff0000));
	}
	W_VP8VLD(c, 0xa8,
		 (((u32)(h[0xc] & 7) << 1) |
		  (((h32(c, 0x2c) + i14) & 0x7ffff) << 8)) +
		 (h[0] & 1));
	if (key == 0)
		vp8_flush_ctx_probs(c, NULL, 0);
	(void)R_VP8VLD(c, 0x110);
	vp8_cur_advance(c, i14);

	if (key == 0) {
		int cs, clamp;

		cs = vp8_vld_read_literal(c, 1);
		clamp = vp8_vld_read_literal(c, 1);
		memcpy(h + 0x948, vp8_default_probs + 0x427, 0x26);
		memcpy(h + 0x528, vp8_default_probs + 7, 0x420);
		h[0x521] = 0x70;
		h[0x522] = 0x56;
		h[0x523] = 0x8c;
		h[0x524] = 0x25;
		h[0x525] = 0xa2;
		h[0x526] = 0x65;
		h[0x527] = 0xcc;
		memset(h + 0x9c, 0, 8);
		memset(h + 0xa7, 0, 8);
		h[0xc0] = 0;
		h[0xc1] = 0;
		fl &= ~((1U << 4) | (1U << 5) | (1U << 9) |
			(1U << 12) | (1U << 13));
		if (cs)
			fl |= 1U << 4;
		if (clamp)
			fl |= 1U << 5;
		if (cs)
			return -EOPNOTSUPP;
		fl |= (1U << 12) | (1U << 13);
	}

	/* segmentation */
	i = vp8_vld_read_literal(c, 1);
	fl &= ~(1U << 6);
	if (i) {
		int update_map = vp8_vld_read_literal(c, 1);
		int update_data;

		fl &= ~((1U << 6) | (1U << 7) | (1U << 8));
		fl |= 1U << 6;
		if (update_map)
			fl |= 1U << 7;
		update_data = vp8_vld_read_literal(c, 1);
		if (!update_data) {
			fl &= ~(1U << 9);
			if ((h[0x99] >> 1) & 1)
				fl |= 1U << 9;
		} else {
			int abs_en = vp8_vld_read_literal(c, 1);

			for (j = 0; j < 2; j++) {
				int bits = j ? 6 : 7;

				for (i = 0; i < 4; i++) {
					u8 *pb = &h[0x9c + j * 4 + i];

					*pb = 0;
					if (vp8_vld_read_literal(c, 1)) {
						int v = vp8_vld_read_literal(c,
									    bits);
						int sign = vp8_vld_read_literal(c,
									       1);

						if (sign)
							v = -v;
						*pb = (u8)(s8)v;
					}
				}
			}
			fl &= ~(1U << 9);
			if (abs_en)
				fl |= 1U << 9;
			fl |= 1U << 8;
		}
		if (fl & (1U << 7)) {
			for (j = 0; j < 3; j++) {
				h[0xa4 + j] = 0xff;
				if (vp8_vld_read_literal(c, 1))
					h[0xa4 + j] =
						(u8)vp8_vld_read_literal(c, 8);
			}
		}
		W_VP8VLD(c, 0x108, 0);
		W_VP8VLD(c, 0x10c,
			 h[0xa4] | ((u32)h[0xa5] << 8) |
			 ((u32)h[0xa6] << 16));
	}

	/* loop filter */
	s32h(c, 0xb4, vp8_vld_read_literal(c, 1));
	h[0xb8] = (u8)vp8_vld_read_literal(c, 6);
	h[0xb9] = (u8)vp8_vld_read_literal(c, 3);
	i = vp8_vld_read_literal(c, 1);
	fl &= ~((1U << 10) | (1U << 11));
	if (i) {
		int upd = vp8_vld_read_literal(c, 1);

		fl |= 1U << 11;
		if (upd) {
			fl |= 1U << 10;
			for (j = 0; j < 4; j++) {
				if (vp8_vld_read_literal(c, 1)) {
					int v = vp8_vld_read_literal(c, 6);
					int sign = vp8_vld_read_literal(c, 1);

					if (sign)
						v = -v;
					h[0xa7 + j] = (u8)(s8)v;
				}
			}
			for (j = 0; j < 4; j++) {
				if (vp8_vld_read_literal(c, 1)) {
					int v = vp8_vld_read_literal(c, 6);
					int sign = vp8_vld_read_literal(c, 1);

					if (sign)
						v = -v;
					h[0xab + j] = (u8)(s8)v;
				}
			}
		}
	}
	s32h(c, 0x94, fl);

	/* token partitions */
	vp8_cur_advance(c, h32(c, 0x2c));
	{
		int tries = 0;

		for (;;) {
			u32 nparts, sz;

			if (!vp8_init_barrel_shifter(c, 1)) {
				vp8_reset_vld(c, 1);
				if (++tries >= 10)
					return -EINVAL;
				continue;
			}
			h[0xbb] = (u8)vp8_vld_read_literal(c, 2);
			nparts = 1U << h[0xbb];
			h[0xba] = (u8)nparts;
			sz = ((u32)h[0xba] & 0xff) * 3 - 3;
			vp8_cur_advance(c, sz);
			W_VP8VLD(c, 0xc0, h32(c, 0x18));
			s32h(c, 0x30, h32(c, 0x30) - sz);
			if (nparts > 8)
				return -EINVAL;
			for (i = 0; i < (int)nparts; i++) {
				u32 reg = 0xe0 + 4 * i;

				if (i < (int)nparts - 1) {
					u32 psz = vp8_reverse_integer(
						vp8_vld_get_bits(c, 1, 24), 3);
					u32 start, end;

					W_VP8VLD(c, reg, psz);
					start = R_VP8VLD(c, reg - 0x20);
					end = start + psz;
					if (h32(c, 0x28) <= end)
						end = (end - h32(c, 0x28)) +
						      h32(c, 0x24);
					W_VP8VLD(c, reg - 0x1c, end);
					if (h32(c, 0x30) < psz)
						return -EINVAL;
					s32h(c, 0x30, h32(c, 0x30) - psz);
				} else {
					W_VP8VLD(c, reg, h32(c, 0x30));
				}
			}
			break;
		}
	}
	W_VP8VLD(c, 0x144, 0x100);
	W_VP8VLD(c, 0x144, 0);
	(void)R_VP8VLD(c, 0x144);
	(void)R_VP8VLD(c, 0x144);
	(void)R_VP8VLD(c, 0x144);
	(void)R_VP8VLD(c, 0x114);

	/* quantization */
	{
		u16 baseq = (u16)vp8_vld_read_literal(c, 7);
		u8 qmask[6] = { 0, 1, 1, 1, 1, 1 };

		su16h(c, 0xc2, baseq);
		for (j = 1; j < 6; j++) {
			int delta = 0;

			if (vp8_vld_read_literal(c, 1)) {
				int v = vp8_vld_read_literal(c, 4);
				int sign = vp8_vld_read_literal(c, 1);

				delta = sign ? -v : v;
			}
			s16h(c, 0xc2 + j * 2, (s16)delta);
		}
		vp8_init_deq(c, qmask);
		vp8_mb_init_dequantizer(c);
	}

	fl = h32(c, 0x94);
	if (key != 0) {
		int rg = vp8_vld_read_literal(c, 1);
		int ra = vp8_vld_read_literal(c, 1);

		h[0xc0] = 0;
		fl &= ~((1U << 12) | (1U << 13));
		if (rg)
			fl |= 1U << 12;
		if (ra)
			fl |= 1U << 13;
		if (!rg)
			h[0xc0] = (u8)vp8_vld_read_literal(c, 2);
		h[0xc1] = 0;
		if (!ra)
			h[0xc1] = (u8)vp8_vld_read_literal(c, 2);
		h[0xb1] = (u8)vp8_vld_read_literal(c, 1);
		h[0xb2] = (u8)vp8_vld_read_literal(c, 1);
		W_MV(c, 0x2d4, (u32)(s32)(s8)h[0xb1] +
		     2U * (u32)h[0xb2]);
	}
	i = vp8_vld_read_literal(c, 1);
	fl &= ~(1U << 15);
	if (i)
		fl |= 1U << 15;
	else
		memcpy(h + 0xd4, h + 0x521, 0x44d);
	if (key == 0) {
		fl |= 1U << 16;
	} else {
		int rl = vp8_vld_read_literal(c, 1);

		if (rl)
			fl |= 1U << 16;
		else
			fl &= ~(1U << 16);
	}
	vp8_flush_coef_probs(c, h + 0x521);
	ret = vp8_hw_acc_coef(c);
	if (ret)
		return ret;
	{
		u32 seg_en = (fl >> 6) & 1;
		int skip = vp8_vld_read_literal(c, 1);
		u32 val;

		val = ((fl & 0x3f) >> 5) | (seg_en << 4) |
		      ((seg_en & ((fl >> 7) & 1)) << 8) |
		      ((u32)(skip != 0) << 16) |
		      ((u32)(h[0xbb] & 3) << 12);
		W_VP8VLD(c, 0xac, val);
		if (key == 0) {
			if (skip) {
				h[0xbc] = (u8)vp8_vld_read_literal(c, 8);
				W_VP8VLD(c, 0xb0, h[0xbc]);
			}
		} else {
			h[0xbc] = 0;
			if (skip)
				h[0xbc] = (u8)vp8_vld_read_literal(c, 8);
			h[0xbd] = (u8)vp8_vld_read_literal(c, 8);
			h[0xbe] = (u8)vp8_vld_read_literal(c, 8);
			h[0xbf] = (u8)vp8_vld_read_literal(c, 8);
			W_VP8VLD(c, 0xb0,
				 h[0xbc] | ((u32)h[0xbd] << 8) |
				 ((u32)h[0xbe] << 16) |
				 ((u32)h[0xbf] << 24));
			if (vp8_vld_read_literal(c, 1)) {
				for (j = 0; j < 4; j++)
					h[0x521 + j] =
						(u8)vp8_vld_read_literal(c, 8);
			}
			if (vp8_vld_read_literal(c, 1)) {
				for (j = 0; j < 3; j++)
					h[0x525 + j] =
						(u8)vp8_vld_read_literal(c, 8);
			}
			vp8_flush_ctx_probs(c, h + 0x521, 1);
			ret = vp8_hw_acc_mv(c);
			if (ret)
				return ret;
		}
		fl = (fl & ~(1U << 17)) | ((u32)(skip != 0) << 17);
		s32h(c, 0x94, fl);
	}
	return 0;
}

/* ------------------------------------------------------------------ */
/* Decode / buffer status                                              */
/* ------------------------------------------------------------------ */
static void vp8_set_buf_status(struct mtk_vcu_vp8_ctx *c, u64 cur_y_iova)
{
	u32 y = (u32)cur_y_iova;
	u32 c_off = c->bw * c->bh;
	int i;

	s32h(c, 0x54, y);
	s32h(c, 0x58, y);
	s32h(c, 0x5c, y + c_off);
	s32h(c, 0x60, y + c_off);

	s32h(c, 0x6c, 0);
	s32h(c, 0x70, (u32)c->w0.iova);
	s32h(c, 0x84, 0);
	s32h(c, 0x88, (u32)c->w1.iova);
	s32h(c, 0x8c, 0);
	s32h(c, 0x90, (u32)c->w2.iova);

	for (i = 0; i < 3; i++) {
		u32 off = (i == VP8_REF_GOLD) ? 0x3c :
			  (i == VP8_REF_ALT) ? 0x44 : 0x4c;
		u32 iv = c->ref_valid[i] ? (u32)c->ref_iova[i] : 0;

		s32h(c, off, iv);
		s32h(c, off + 4, iv);
	}
}

static int vp8_dec_start(struct mtk_vcu_vp8_ctx *c)
{
	u32 fl = h32(c, 0x94);
	u32 w = h32(c, 4), hh = h32(c, 8);
	u32 v;
	int i;

	W_MC(c, 0x208, (w + 0xf) & 0xfff0);
	W_MC(c, 0x20c, (hh + 0xf) & 0xfff0);
	(void)R_VLD(c, 0x120);
	W_MC(c, 0x980, ((w + 0xf) & 0x3fff) >> 4);
	v = R_MC(c, 0x97c);
	W_MC(c, 0x97c, ((v & 1) + (((fl & 4) << 2) |
				    (0x100 & (fl << 5)))) ^ 0x10);

	if ((h32(c, 0x5c) - h32(c, 0x54)) & 0x7f)
		return -EINVAL;
	if (h32(c, 0x3c) & 0x1ff)
		return -EINVAL;
	if (h32(c, 0x44) & 0x1ff)
		return -EINVAL;
	if (h32(c, 0x4c) & 0x1ff)
		return -EINVAL;

	W_MC(c, 0x934, h32(c, 0x5c) - h32(c, 0x54));
	v = h32(c, 0x50);
	if (!v)
		v = h32(c, 0x58);
	W_MC(c, 0x3e0, v);
	v = h32(c, 0x40);
	if (!v)
		v = h32(c, 0x58);
	W_MC(c, 0x3e4, v);
	v = h32(c, 0x48);
	if (!v)
		v = h32(c, 0x58);
	W_MC(c, 0x3e8, v);
	W_MC(c, 0x220, 1);
	W_MC(c, 0x250, 1);
	W_MC(c, 0x224, h32(c, 0x58) >> 9);
	W_MC(c, 0x228, h32(c, 0x60) >> 8);
	W_MC(c, 0x22c, (w + 0xf) >> 4);
	W_MC(c, 0x260, ((w + 0xf) >> 4) - 1);
	W_MC(c, 0x264, ((hh + 0xf) >> 4) - 1);
	W_MC(c, 0x57c, 0);

	vp8_set_seg_id_addr(c, h32(c, 0x70));
	W_MC(c, 0xa20, h32(c, 0x88));
	W_MC(c, 0xa24, h32(c, 0x90));
	v = R_MISC(c, 0xf0);
	W_MISC(c, 0xf0, v | 1);

	if ((s8)c->hdr[0xb8] > 0) {
		u32 lvl = h32(c, 0xb4) ? 2 : 3;

		W_MC(c, 0x238, lvl);
		W_PP(c, 0x20,
		     ((fl >> 3) & 0x100) |
		     ((h32(c, 0xb4) & 1) << 4) |
		     ((c->hdr[0] & 1) << 12) |
		     ((c->hdr[0xb9] & 7) << 16) | 1);
		v = 0;
		for (i = 0; i < 4; i++) {
			int val;

			if (!(fl & (1U << 6))) {
				val = (s8)c->hdr[0xb8];
			} else if (!(fl & (1U << 9))) {
				val = vp8_clamp((s32)(s8)c->hdr[0xb8] +
						(s8)c->hdr[0xa0 + i], 0, 63);
			} else {
				val = (s8)c->hdr[0xa0 + i];
			}
			v |= ((u32)(val & 0xff)) << (i * 8);
		}
		W_PP(c, 0x24, v);
		W_PP(c, 0x28, h32(c, 0xa7));
		W_PP(c, 0x2c, h32(c, 0xab));
	}
	W_MC(c, 0x850, (h32(c, 0x58) +
			((c->bh * c->bw * 3) >> 1)) >> 4);
	W_MC(c, 0x854, h32(c, 0x58) >> 4);
	W_MC(c, 0x858, 1);
	v = R_VLDTOP(c, 0x5c);
	W_VLDTOP(c, 0x5c, (v & 0x9fffffff) | 0x20000000);
	v = R_MISC(c, 4);
	if (!(v & 1))
		return -EIO;
	W_MISC(c, 4, ((R_MC(c, 0x220) & 1) << 1) | 1);
	s32h(c, 0x98, fl);
	usleep_range(1000, 2000);
	W_VP8VLD(c, 0xb8, 1);
	udelay(10);
	W_VP8VLD(c, 0xb8, 0);
	return 0;
}

static void vp8_dec_finish(struct mtk_vcu_vp8_ctx *c)
{
	u8 *h = c->hdr;

	if (h32(c, 0x94) & (1U << 15)) {
		vp8_load_coef_probs(c, h + 0x521);
		if (h[0] == 1)
			vp8_load_ctx_probs(c, h + 0x521);
	} else {
		memcpy(h + 0x521, h + 0xd4, 0x44d);
	}
}

static void vp8_update_buf_status(struct mtk_vcu_vp8_ctx *c)
{
	u32 fl = h32(c, 0x94);

	if (c->hdr[0xc1] == 2) {
		c->ref_slot[VP8_REF_ALT] = c->ref_slot[VP8_REF_GOLD];
		c->ref_iova[VP8_REF_ALT] = c->ref_iova[VP8_REF_GOLD];
		c->ref_valid[VP8_REF_ALT] = c->ref_valid[VP8_REF_GOLD];
	} else if (c->hdr[0xc1] == 1) {
		c->ref_slot[VP8_REF_ALT] = c->ref_slot[VP8_REF_LAST];
		c->ref_iova[VP8_REF_ALT] = c->ref_iova[VP8_REF_LAST];
		c->ref_valid[VP8_REF_ALT] = c->ref_valid[VP8_REF_LAST];
	}
	if (c->hdr[0xc0] == 2) {
		c->ref_slot[VP8_REF_GOLD] = c->ref_slot[VP8_REF_ALT];
		c->ref_iova[VP8_REF_GOLD] = c->ref_iova[VP8_REF_ALT];
		c->ref_valid[VP8_REF_GOLD] = c->ref_valid[VP8_REF_ALT];
	} else if (c->hdr[0xc0] == 1) {
		c->ref_slot[VP8_REF_GOLD] = c->ref_slot[VP8_REF_LAST];
		c->ref_iova[VP8_REF_GOLD] = c->ref_iova[VP8_REF_LAST];
		c->ref_valid[VP8_REF_GOLD] = c->ref_valid[VP8_REF_LAST];
	}
	if (fl & (1U << 12)) {
		c->ref_slot[VP8_REF_GOLD] = c->cur_slot;
		c->ref_iova[VP8_REF_GOLD] = c->cur_y_iova;
		c->ref_valid[VP8_REF_GOLD] = true;
	}
	if (fl & (1U << 13)) {
		c->ref_slot[VP8_REF_ALT] = c->cur_slot;
		c->ref_iova[VP8_REF_ALT] = c->cur_y_iova;
		c->ref_valid[VP8_REF_ALT] = true;
	}
	if (fl & (1U << 16)) {
		c->ref_slot[VP8_REF_LAST] = c->cur_slot;
		c->ref_iova[VP8_REF_LAST] = c->cur_y_iova;
		c->ref_valid[VP8_REF_LAST] = true;
	}
}

/* ------------------------------------------------------------------ */
/* Initialization / public API                                         */
/* ------------------------------------------------------------------ */
static void vp8_init_state(struct mtk_vcu_vp8_ctx *c)
{
	u8 qmask[6] = { 1, 1, 1, 1, 1, 1 };
	int i;

	memset(c->hdr, 0, VP8_HDR_SIZE);
	memset(c->internal, 0, sizeof(c->internal));

	/* VP8_DecInit */
	vp8_init_deq(c, qmask);
	memcpy(c->hdr + 0x948, vp8_default_probs + 0x427, 0x26);
	memcpy(c->hdr + 0x528, vp8_default_probs + 7, 0x420);
	c->hdr[0x521] = 0x70;
	c->hdr[0x522] = 0x56;
	c->hdr[0x523] = 0x8c;
	c->hdr[0x524] = 0x25;
	c->hdr[0x525] = 0xa2;
	c->hdr[0x526] = 0x65;
	c->hdr[0x527] = 0xcc;
	memcpy(c->hdr + 0xd4, c->hdr + 0x521, 0x44d);
	c->hdr[0xa4] = 0xff;
	c->hdr[0xa5] = 0xff;
	c->hdr[0xa6] = 0xff;
	s32h(c, 0x94, 0x28000);
	/* initial dequant tables use base q 0 / deltas 0 */
	vp8_init_deq(c, qmask);

	c->vis_w = 0;
	c->vis_h = 0;
	c->bw = 0;
	c->bh = 0;
	c->have_dims = false;
	c->parse_valid = false;
	for (i = 0; i < 3; i++) {
		c->ref_slot[i] = 0;
		c->ref_iova[i] = 0;
		c->ref_valid[i] = false;
	}
}

int mtk_vcu_vp8_ctx_parse(struct mtk_vcu_vp8_ctx *c, const u8 *data,
			  size_t len, u64 in_iova, struct vp8_pic_info *info)
{
	u32 base, imax;
	int ret;

	if (!c || !len || len > VP8_BS_SIZE - 0x400)
		return -EINVAL;
	if (len > 0xffffffffU)
		return -EINVAL;

	mutex_lock(&c->lock);
	if (in_iova) {
		base = lower_32_bits(in_iova);
	} else {
		if (!data)
			goto out_einval;
		memcpy(c->bs.vaddr, data, len);
		memset(c->bs.vaddr + len, 0, 0x400);
		vp8_dcache_clean((unsigned long)c->bs.vaddr,
				 (unsigned long)c->bs.vaddr + len + 0x400);
		dma_sync_sgtable_for_device(c->dma_dev, &c->bs.sgt,
					    DMA_BIDIRECTIONAL);
		base = (u32)c->bs.iova;
	}
	imax = base + (u32)len;
	s32h(c, 0x14, base);
	s32h(c, 0x18, base);
	s32h(c, 0x1c, base);
	s32h(c, 0x24, base);
	s32h(c, 0x20, imax + 0x400);
	s32h(c, 0x28, imax + 0x400);
	s32h(c, 0x34, imax + 0x400);
	s32h(c, 0x38, imax + 0x400);
	s32h(c, 0x30, (u32)len);

	ret = mtk_vcu_kensure_power(c->vcu);
	if (ret)
		goto out;

	ret = vp8_write_internal_sram(c);
	if (ret)
		goto out;
	ret = vp8_dec_reset(c, 0);
	if (ret)
		goto out;
	ret = vp8_parse_frame_header(c);
	if (ret)
		goto out;
	c->parse_valid = true;
	if (info) {
		info->width = c->vis_w;
		info->height = c->vis_h;
		info->bw = c->bw;
		info->bh = c->bh;
		info->key = (c->hdr[0] == 0);
	}
out:
	mutex_unlock(&c->lock);
	return ret;
out_einval:
	ret = -EINVAL;
	goto out;
}
EXPORT_SYMBOL_GPL(mtk_vcu_vp8_ctx_parse);

int mtk_vcu_vp8_ctx_decode(struct mtk_vcu_vp8_ctx *c, u64 cur_y_iova,
			   u32 slot, struct vp8_frame_result *res)
{
	int ret;

	if (!c || !c->parse_valid)
		return -EINVAL;
	if (!c->have_dims)
		return -EINVAL;
	mutex_lock(&c->lock);
	c->cur_slot = slot;
	c->cur_y_iova = cur_y_iova;
	vp8_set_buf_status(c, cur_y_iova);

	ret = mtk_vcu_kensure_power(c->vcu);
	if (ret)
		goto out;
	mtk_vcu_kclear_irq(c->vcu);
	ret = vp8_dec_start(c);
	if (ret)
		goto out;
	ret = mtk_vcu_kwait_irq(c->vcu);
	if (ret)
		goto out;
	vp8_dec_finish(c);
	vp8_read_internal_sram(c);
	vp8_update_buf_status(c);
	c->parse_valid = false;
	if (res)
		res->key = (c->hdr[0] == 0);
out:
	mutex_unlock(&c->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_vcu_vp8_ctx_decode);

struct mtk_vcu_vp8_ctx *mtk_vcu_vp8_ctx_create(struct mtk_vcu *vcu,
					       struct device *dma_dev)
{
	struct mtk_vcu_vp8_ctx *c;
	int ret;

	c = kzalloc(sizeof(*c), GFP_KERNEL);
	if (!c)
		return NULL;
	c->vcu = vcu;
	c->dma_dev = dma_dev;
	mutex_init(&c->lock);
	c->regs = ioremap(VP8_VDEC_BASE, VP8_VDEC_SIZE);
	if (!c->regs) {
		kfree(c);
		return NULL;
	}
	c->hdr = kzalloc(VP8_HDR_SIZE, GFP_KERNEL);
	if (!c->hdr) {
		iounmap(c->regs);
		kfree(c);
		return NULL;
	}
	ret = vp8_buf_alloc(dma_dev, &c->bs, VP8_BS_SIZE);
	if (ret)
		goto err;
	ret = vp8_buf_alloc(dma_dev, &c->w0, VP8_W0_SIZE);
	if (ret)
		goto err;
	ret = vp8_buf_alloc(dma_dev, &c->w1, VP8_W1_SIZE);
	if (ret)
		goto err;
	ret = vp8_buf_alloc(dma_dev, &c->w2, VP8_W2_SIZE);
	if (ret)
		goto err;
	vp8_init_state(c);
	return c;
err:
	vp8_buf_free(dma_dev, &c->w2);
	vp8_buf_free(dma_dev, &c->w1);
	vp8_buf_free(dma_dev, &c->w0);
	vp8_buf_free(dma_dev, &c->bs);
	kfree(c->hdr);
	iounmap(c->regs);
	kfree(c);
	return NULL;
}
EXPORT_SYMBOL_GPL(mtk_vcu_vp8_ctx_create);

void mtk_vcu_vp8_ctx_reset(struct mtk_vcu_vp8_ctx *c)
{
	if (!c)
		return;
	mutex_lock(&c->lock);
	vp8_init_state(c);
	mutex_unlock(&c->lock);
}
EXPORT_SYMBOL_GPL(mtk_vcu_vp8_ctx_reset);

void mtk_vcu_vp8_ctx_destroy(struct mtk_vcu_vp8_ctx *c)
{
	if (!c)
		return;
	vp8_buf_free(c->dma_dev, &c->w2);
	vp8_buf_free(c->dma_dev, &c->w1);
	vp8_buf_free(c->dma_dev, &c->w0);
	vp8_buf_free(c->dma_dev, &c->bs);
	if (c->regs)
		iounmap(c->regs);
	kfree(c->hdr);
	mutex_destroy(&c->lock);
	kfree(c);
}
EXPORT_SYMBOL_GPL(mtk_vcu_vp8_ctx_destroy);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek MT6789 direct in-kernel VP8 decoder");
