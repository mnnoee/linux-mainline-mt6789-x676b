/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Kernel-internal API of the MT6789 direct MPEG-4 Part 2 decoder.
 */
#ifndef _MTK_VCU_MPEG4_H
#define _MTK_VCU_MPEG4_H

#include <linux/types.h>

struct mtk_vcu;
struct m4d_ctx;
#define M4D_PAD_BYTES 0x240

struct m4d_cmd {
	u8 op;
	u32 base;
	u32 off;
	u32 val;
	u32 mask;
};

struct m4d_ios {
	u64 in_iova;
	u32 in_len;
	u64 out_iova;
	u64 work_iova;		/* contiguous internal working area */
	u8 vop_type;		/* 0=I, 1=P */
	u8 rounding;
	u8 fcode_fwd;
	u8 quant;
	u8 resync_disable;
	u32 tinc;
	u32 hdr_bits;		/* bits from AU start to first macroblock */
};

struct m4d_ctx *mtk_vcu_mpeg4_ctx_create(struct mtk_vcu *vcu);
void mtk_vcu_mpeg4_ctx_destroy(struct m4d_ctx *ctx);
void mtk_vcu_mpeg4_ctx_reset(struct m4d_ctx *ctx);
int mtk_vcu_mpeg4_ctx_decode(struct m4d_ctx *ctx, const struct m4d_ios *ios,
			     bool is_p);

#endif /* _MTK_VCU_MPEG4_H */
