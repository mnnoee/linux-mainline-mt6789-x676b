/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Kernel-internal API of the MT6789 direct in-kernel VP8 decoder.
 * Used by mtk_vcu_v4l2 to decode VP8 pictures without v3avpud.
 */
#ifndef _MTK_VCU_VP8_H
#define _MTK_VCU_VP8_H

#include <linux/types.h>

struct mtk_vcu;
struct mtk_vcu_vp8_ctx;
struct device;

struct vp8_pic_info {
	u32 width;
	u32 height;
	u32 bw;
	u32 bh;
	bool key;
};

struct vp8_frame_result {
	bool key;
};

struct mtk_vcu_vp8_ctx *mtk_vcu_vp8_ctx_create(struct mtk_vcu *vcu,
					       struct device *dma_dev);
void mtk_vcu_vp8_ctx_destroy(struct mtk_vcu_vp8_ctx *ctx);
void mtk_vcu_vp8_ctx_reset(struct mtk_vcu_vp8_ctx *ctx);
int mtk_vcu_vp8_ctx_parse(struct mtk_vcu_vp8_ctx *ctx,
			  const u8 *data, size_t len, u64 in_iova,
			  struct vp8_pic_info *info);
int mtk_vcu_vp8_ctx_decode(struct mtk_vcu_vp8_ctx *ctx,
			   u64 cur_y_iova, u32 slot,
			   struct vp8_frame_result *res);

#endif /* _MTK_VCU_VP8_H */
