/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MTK_VCU_VENC_H264_H_
#define _MTK_VCU_VENC_H264_H_

#include <linux/types.h>

struct mtk_venc_h264_layout {
	u32 mb_w;
	u32 mb_h;
	u32 h16;
	u32 h32;
	u32 luma_size;
	u32 chroma_size;
	u32 mv_size;
	bool mode2;
};

struct mtk_venc_h264_frame {
	u32 width;
	u32 height;
	bool is_idr;
	u8 slot;		/* 0 or 1 ping-pong slot */
	u32 bitrate;		/* bps */
	u32 gop_size;
	u32 fps;
	u32 level_idc;		/* H.264 level_idc (e.g. 30, 31, 40) */
	dma_addr_t y_iova;
	dma_addr_t uv_iova;
	dma_addr_t bs_iova;
	u32 bs_size;
	dma_addr_t rec_y[2];
	dma_addr_t rec_c[2];
	dma_addr_t mv[2];
	dma_addr_t work1;
	dma_addr_t work2;
	u32 out_bytes;
};

int mtk_venc_h264_get_layout(u32 width, u32 height,
			     struct mtk_venc_h264_layout *out);
int mtk_venc_h264_build_headers(u32 width, u32 height, u32 level_idc,
				u8 *buf, u32 bufsz, u32 *out_len);
int mtk_venc_h264_encode_frame(void __iomem *base,
			       struct mtk_venc_h264_frame *f);

#endif /* _MTK_VCU_VENC_H264_H_ */
