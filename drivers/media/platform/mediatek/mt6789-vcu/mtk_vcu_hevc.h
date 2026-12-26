/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Kernel-internal API of the MT6789 direct in-kernel HEVC decoder.
 * Used by mtk_vcu_v4l2 to decode HEVC Main/Main10 pictures without
 * v3avpud.
 */
#ifndef _MTK_VCU_HEVC_H
#define _MTK_VCU_HEVC_H

#include <linux/types.h>

struct mtk_vcu;
struct mtk_vcu_hevc_ctx;
struct device;

struct hevc_pic_info {
	u32 width;
	u32 height;
	u32 bw;
	u32 bh;
	u32 bit_depth;
	bool no_slice;
};

struct hevc_frame_result {
	int poc;
	bool idr;
	bool irap;
	bool nal_ref;
};

struct mtk_vcu_hevc_ctx *mtk_vcu_hevc_ctx_create(struct mtk_vcu *vcu,
						 struct device *dma_dev);
void mtk_vcu_hevc_ctx_destroy(struct mtk_vcu_hevc_ctx *ctx);
void mtk_vcu_hevc_ctx_reset(struct mtk_vcu_hevc_ctx *ctx);
int mtk_vcu_hevc_ctx_parse(struct mtk_vcu_hevc_ctx *ctx,
			   const u8 *data, size_t len,
			   struct hevc_pic_info *info);
int mtk_vcu_hevc_ctx_decode(struct mtk_vcu_hevc_ctx *ctx,
			    u64 cur_y_iova, u32 slot,
			    struct hevc_frame_result *res);

#endif /* _MTK_VCU_HEVC_H */
