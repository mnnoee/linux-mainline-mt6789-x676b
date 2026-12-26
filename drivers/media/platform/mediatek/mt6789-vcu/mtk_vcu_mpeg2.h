/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Kernel-internal API of the MT6789 direct MPEG-2 decoder (mtk_vcu_mpeg2).
 * Used by mtk_vcu_v4l2 to decode MPEG-2 pictures without v3avpud.
 */
#ifndef _MTK_VCU_MPEG2_H
#define _MTK_VCU_MPEG2_H

#include <linux/types.h>

struct mtk_vcu;
struct m2d_ctx;

struct m2d_info {
	u32 width;
	u32 height;
	u8 picture_coding_type;	/* 1=I, 2=P, 3=B */
	u8 progressive;
	u8 temporal_ref;
	u32 pic_offset;
};

struct m2d_ios {
	u64 in_iova;
	u32 in_len;
	u64 cur_iova;
	u64 fwd_iova;
	u64 bwd_iova;
};

struct m2d_ctx *mtk_vcu_mpeg2_ctx_create(struct mtk_vcu *vcu);
void mtk_vcu_mpeg2_ctx_destroy(struct m2d_ctx *ctx);
void mtk_vcu_mpeg2_ctx_reset(struct m2d_ctx *ctx);
int mtk_vcu_mpeg2_ctx_parse(struct m2d_ctx *ctx, const u8 *data, size_t len,
			    struct m2d_info *info);
int mtk_vcu_mpeg2_ctx_decode(struct m2d_ctx *ctx, const struct m2d_ios *ios);

#endif /* _MTK_VCU_MPEG2_H */
