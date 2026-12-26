// SPDX-License-Identifier: GPL-2.0-only
/*
 * mtk_vcu_mpeg4 - direct in-kernel MPEG-4 Part 2 decoder for MT6789 VDEC.
 *
 * Stage 1 of the remaining-codec work: replays the minimal MPEG-4 Part 2
 * Simple Profile register stream through the VDEC MMIO window, with the
 * input/output and internal DPB/scratch IOVAs substituted per frame.
 * No v3avpud, /dev/vcu or vendor userspace libraries are involved.
 *
 * The command layout was recovered from the vendor eHalCmdProc trace
 * (libvcodecdrv_v3a mpeg4_risc_settings / mpeg4_part2_risc_settings):
 * - I-VOP: 160 commands (m4d_tmpl_I)
 * - P-VOP: 464 commands (m4d_tmpl_P, including the P-only table readback)
 * The vendor decoder allocates 3 internal frame buffers (A/B/C), followed
 * by a 0x20000 scratch block D and a small block E/F.  All of them live in
 * one contiguous work area supplied by mtk_vcu_v4l2.
 */
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <asm/barrier.h>

#include "mtk_vcu_kapi.h"
#include "mtk_vcu_mpeg4.h"
#include "mtk_vcu_mpeg4_tables.h"

#define M4D_VDEC_WIN		0x16020000UL
#define M4D_VDEC_WIN_SIZE	0x10000UL
#define M4D_PAD_BYTES		0x240
#define M4D_SCRATCH_D_OFF	0x151800UL
#define M4D_SCRATCH_E_OFF	0x171800UL
#define M4D_SCRATCH_F_OFF	0x171a80UL

struct m4d_ctx {
	struct mtk_vcu	*vcu;
	void __iomem	*regs;
	u32		frame_idx;
};

static u32 m4d_reg_read(struct m4d_ctx *ctx, u32 abs)
{
	if (abs < M4D_VDEC_WIN ||
	    abs + 4 > M4D_VDEC_WIN + M4D_VDEC_WIN_SIZE)
		return 0;
	return readl(ctx->regs + (abs - M4D_VDEC_WIN));
}

static void m4d_reg_write(struct m4d_ctx *ctx, u32 abs, u32 val)
{
	if (abs < M4D_VDEC_WIN ||
	    abs + 4 > M4D_VDEC_WIN + M4D_VDEC_WIN_SIZE)
		return;
	writel(val, ctx->regs + (abs - M4D_VDEC_WIN));
	dsb(sy);
}

struct m4d_ctx *mtk_vcu_mpeg4_ctx_create(struct mtk_vcu *vcu)
{
	struct m4d_ctx *ctx;

	if (!vcu)
		return NULL;
	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return NULL;
	ctx->vcu = vcu;
	ctx->regs = ioremap(M4D_VDEC_WIN, M4D_VDEC_WIN_SIZE);
	if (!ctx->regs) {
		kfree(ctx);
		return NULL;
	}
	return ctx;
}
EXPORT_SYMBOL_GPL(mtk_vcu_mpeg4_ctx_create);

void mtk_vcu_mpeg4_ctx_destroy(struct m4d_ctx *ctx)
{
	if (!ctx)
		return;
	if (ctx->regs)
		iounmap(ctx->regs);
	kfree(ctx);
}
EXPORT_SYMBOL_GPL(mtk_vcu_mpeg4_ctx_destroy);

void mtk_vcu_mpeg4_ctx_reset(struct m4d_ctx *ctx)
{
	if (ctx)
		ctx->frame_idx = 0;
}
EXPORT_SYMBOL_GPL(mtk_vcu_mpeg4_ctx_reset);

static u32 m4d_subst(const struct m4d_cmd *c, const struct m4d_ios *ios,
		     u32 ysize, u32 fsize)
{
	u64 ibase = ios->work_iova;
	u64 in = ios->in_iova;
	u64 end = in + ios->in_len + M4D_PAD_BYTES;

	if (c->base == 0x16020000) {
		switch (c->off) {
		case 0xb0:
			return (u32)in;
		case 0xb4:
			return (u32)(in >> 6);
		case 0xb8:
			return (u32)((end + 0x3f) >> 6);
		case 0x110:
			return (u32)end;
		case 0x2d4:
			return (u32)(ibase + M4D_SCRATCH_E_OFF);
		case 0x2d8:
			return (u32)(ibase + M4D_SCRATCH_F_OFF);
		}
	} else if (c->base == 0x16020800) {
		if (c->off == 0x28)
			return (u32)(ibase + M4D_SCRATCH_D_OFF);
	} else if (c->base == 0x16023000) {
		/* MB metadata table at vendor work_base + 0x17f080, size
		 * 0x4b00 (w*h/16); registers hold address >> 4. */
		u32 meta = (u32)((ibase + 0x17f080UL) >> 4);

		switch (c->off) {
		case 0x20c:
		case 0x30c:
			return meta;
		case 0x310:
		case 0x314:
			return meta + 0x4b0 - 1;
		}
	} else if (c->base == 0x16021000) {
		switch (c->off) {
		case 0x0:
			return (u32)(ibase >> 9);
		case 0x4:
			return (u32)((ibase + ysize) >> 8);
		case 0x8:
			return (u32)((ibase + fsize) >> 9);
		case 0xc:
			return (u32)((ibase + fsize + ysize) >> 8);
		case 0x9c:
			return (u32)((ibase + 2 * fsize) >> 9);
		case 0xa0:
			return (u32)((ibase + 2 * fsize + ysize) >> 8);
		case 0x224:
			return (u32)(ios->out_iova >> 9);
		case 0x228:
			return (u32)((ios->out_iova + ysize) >> 8);
		}
	}
	return c->val;
}

static int m4d_exec(struct m4d_ctx *ctx, const struct m4d_cmd *cmds,
		    size_t n, const struct m4d_ios *ios, u32 ysize,
		    u32 fsize)
{
	int wait_ret = 0;
	size_t i;

	for (i = 0; i < n; i++) {
		const struct m4d_cmd *c = &cmds[i];
		u32 abs, v;

		if (c->op == 0x0e)
			break;
		if (c->op == 0x03) {
			if (c->base == 0x16020000 && c->off == 0x60) {
				/* eBufInitBS() emits a calibrated delay after
				 * starting VLD header parsing: hdr_bits/24
				 * reads of VLD+0x60, one read at the
				 * remainder*4 offset and a final VLD+0xf0
				 * read.  Reproduce it exactly for this AU. */
				u32 r6 = ios->hdr_bits;

				while (r6 >= 0x18) {
					(void)m4d_reg_read(ctx, 0x16020060);
					r6 -= 0x18;
				}
				if (r6)
					(void)m4d_reg_read(ctx, 0x16020000 +
							   (r6 << 2));
				(void)m4d_reg_read(ctx, 0x160200f0);
				/* Skip the remainder of the captured static
				 * read group in the template. */
				while (i + 1 < n && cmds[i + 1].op == 0x03)
					i++;
				continue;
			}
			/* Vendor eHalCmdProc requires the actual MMIO read
			 * even when the result is not used afterwards. */
			(void)m4d_reg_read(ctx, c->base + c->off);
			continue;
		}
		if (c->op == 0x0a) {
			wait_ret = mtk_vcu_kwait_irq(ctx->vcu);
			if (wait_ret)
				pr_err("mtk_vcu_mpeg4: wait IRQ timeout %d\n",
				       wait_ret);
			continue;
		}
		if (c->op == 0x00 || c->op == 0x01 || c->op == 0x0b)
			continue;
		if (c->op != 0x02 && c->op != 0x06 && c->op != 0x0d)
			continue;
		abs = c->base + (c->off & ~3u);
		if (abs < M4D_VDEC_WIN ||
		    abs + 4 > M4D_VDEC_WIN + M4D_VDEC_WIN_SIZE)
			continue;
		v = m4d_subst(c, ios, ysize, fsize);
		if (c->base == 0x16020000) {
			if (c->off == 0x88)
				v = ((u32)ios->vop_type << 21) |
				    ((u32)ios->fcode_fwd << 12);
			else if (c->off == 0x1c4)
				v = ((u32)ios->resync_disable << 26) |
				    (ios->tinc & 0xffff);
			else if (c->off == 0x1d4)
				v = ios->quant;
		} else if (c->base == 0x16021000) {
			/* Current/forward reference selector toggles on
			 * every progressive frame; 0x204 is the VOP
			 * rounding_type. */
			u32 parity = ctx->frame_idx & 1;

			if (c->off == 0x204)
				v = ios->rounding;
			else if (c->off == 0x24)
				v = parity ? 0 : 1;
			else if (c->off == 0x18)
				v = parity ? 1 : 0;
		}
		if (c->op == 0x02) {
			m4d_reg_write(ctx, abs, v);
			/* eBufInitBS() delays after starting the VLD header
			 * parser (0x8c bit23) by a number of MMIO reads
			 * proportional to the header bit count.  The kernel
			 * replay is much faster than userspace eHalCmdProc,
			 * so add an explicit settling delay as well. */
			if (c->base == 0x16020000 && c->off == 0x8c &&
			    v == 0x800000)
				msleep(2);
		} else if (c->op == 0x06) {
			u32 old = m4d_reg_read(ctx, abs);

			m4d_reg_write(ctx, abs, v | (c->mask & old));
		} else {
			int k;

			for (k = 0; k < 0x2711; k++) {
				if (m4d_reg_read(ctx, abs) & c->mask)
					break;
			}
		}
	}
	return wait_ret;
}

int mtk_vcu_mpeg4_ctx_decode(struct m4d_ctx *ctx, const struct m4d_ios *ios,
			     bool is_p)
{
	u32 ysize, fsize;
	int ret;

	if (!ctx || !ios || !ios->in_len || !ios->out_iova || !ios->work_iova)
		return -EINVAL;
	/* The recovered register stream is for 640x480 Simple Profile. */
	ysize = 640 * 480;
	fsize = ((480 + 31) & ~31U) * 640 * 3 / 2;
	mtk_vcu_kclear_irq(ctx->vcu);
	ret = m4d_exec(ctx, is_p ? m4d_tmpl_P : m4d_tmpl_I,
		       is_p ? ARRAY_SIZE(m4d_tmpl_P) : ARRAY_SIZE(m4d_tmpl_I),
		       ios, ysize, fsize);
	if (!ret)
		ctx->frame_idx++;
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_vcu_mpeg4_ctx_decode);

MODULE_DESCRIPTION("MT6789 VDEC direct MPEG-4 Part 2 decoder (no v3avpud)");
MODULE_LICENSE("GPL");
