// SPDX-License-Identifier: GPL-2.0-only
/*
 * mtk_vcu_venc_h264 - Direct in-kernel MT6789 H.264 encoder backend.
 *
 * Programs VENC_SYS (0x17020000) directly from the register sequence
 * validated on the X676B board (no v3avpud / no /dev/vcu).  The geometry
 * dependent register formulas and work-buffer sizes follow the v3a HAL
 * (H264_SeqLvlMMRSetting_EncInfo / H264_AllocWorkBuf).
 */
#include <asm/barrier.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/string.h>

#include "mtk_vcu_venc_h264.h"

#define VENC_CFG_START		0x000
#define VENC_PIC_SIZE		0x024
#define VENC_STRIDE		0x028
#define VENC_MB_COUNT		0x02c
#define VENC_TRIG		0x058
#define VENC_BS_ADDR		0x064
#define VENC_BS_SIZE		0x068
#define VENC_LUMA_ADDR		0x06c
#define VENC_CHROMA_ADDR	0x070
#define VENC_REC_Y_ADDR		0x074
#define VENC_REC_C_ADDR		0x078
#define VENC_REF_Y_ADDR		0x07c
#define VENC_REF_C_ADDR		0x080
#define VENC_MV_1_ADDR		0x084
#define VENC_MV_2_ADDR		0x088
#define VENC_WORK_1_ADDR	0x08c
#define VENC_WORK_2_ADDR	0x090
#define VENC_SUB_ADDR		0x094
#define VENC_BS_LEN_OUT		0x098
#define VENC_IRQ_ACK		0x0a4
#define VENC_SW_RST		0x0a8
#define VENC_ENC_CTRL		0x0ec

/* RCPU rate-control geometry constants from v3a (fields 0x438 / 0x43c). */
#define H264_GEOM_A		2331
#define H264_GEOM_B		777

/* Throughput mode 2 threshold (level 3.1 max frame size is 3600 MB). */
#define H264_MODE2_MB_THRESHOLD	3600

static inline void venc_wr(void __iomem *base, u32 off, u32 val)
{
	writel(val, base + off);
	dsb(sy);
}

static inline u32 venc_div_round_up(u32 a, u32 b)
{
	return (a + b - 1) / b;
}

int mtk_venc_h264_get_layout(u32 width, u32 height,
			     struct mtk_venc_h264_layout *out)
{
	u32 mb_w, mb_h, h32, low, high;
	u64 luma, chroma, mv;
	u32 mv_w;

	if (!out || !width || !height || width > 8192 || height > 8192)
		return -EINVAL;

	mb_w = venc_div_round_up(width, 16);
	mb_h = venc_div_round_up(height, 16);
	if (!mb_w || !mb_h)
		return -EINVAL;
	h32 = ALIGN(height, 32);

	low = (mb_w * H264_GEOM_A + 1023) >> 10;
	high = low + ((mb_w * H264_GEOM_B + 1023) >> 10);
	mv_w = ALIGN(mb_w, 8);

	luma = 640 + (u64)high * h32 * 8;
	chroma = (u64)mb_w * h32 * 8 + 128;
	mv = (u64)mv_w * h32 / 2 + 128;
	if (luma > U32_MAX || chroma > U32_MAX || mv > U32_MAX)
		return -ERANGE;

	out->mb_w = mb_w;
	out->mb_h = mb_h;
	out->h16 = ALIGN(height, 16);
	out->h32 = h32;
	out->luma_size = (u32)luma;
	out->chroma_size = (u32)chroma;
	out->mv_size = (u32)mv;
	out->mode2 = (mb_w * mb_h > H264_MODE2_MB_THRESHOLD);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_venc_h264_get_layout);

/* ------------------------------------------------------------------ */
/* Software SPS/PPS generation (matches v3a H264_EncodeSPS/PPS output) */
/* ------------------------------------------------------------------ */
struct venc_bw {
	u8 data[64];
	u32 bitpos;
};

static void bw_put_bits(struct venc_bw *bw, u32 val, u32 n)
{
	u32 i;

	for (i = 0; i < n; i++) {
		u32 bit = (val >> (n - 1 - i)) & 1;
		u32 pos = bw->bitpos++;

		if (bit)
			bw->data[pos >> 3] |= 1u << (7 - (pos & 7));
		else
			bw->data[pos >> 3] &= ~(1u << (7 - (pos & 7)));
	}
}

static void bw_put_ue(struct venc_bw *bw, u32 val)
{
	u32 code = val + 1;
	u32 len = 0;

	while ((code >> (len + 1)) != 0)
		len++;
	bw_put_bits(bw, 0, len);
	bw_put_bits(bw, code, len + 1);
}

/*
 * Build Annex-B SPS + PPS for Main profile:
 *   log2_max_frame_num_minus4 = 12, pic_order_cnt_type = 0,
 *   log2_max_pic_order_cnt_lsb_minus4 = 12, max_num_ref_frames = 1,
 *   CAVLC, deblocking control present, VUI matching the v3a stream.
 */
int mtk_venc_h264_build_headers(u32 width, u32 height, u32 level_idc,
				u8 *buf, u32 bufsz, u32 *out_len)
{
	struct venc_bw bw = {};
	u32 mb_w, mb_h, crop_right, crop_bottom;
	u32 raw_len, o = 0, i, zeros = 0;
	u8 *raw;
	u32 total;

	if (!buf || !out_len)
		return -EINVAL;
	if (!width || !height || (width & 1) || (height & 1))
		return -EINVAL;
	if (width > 8192 || height > 8192)
		return -EINVAL;
	if (!level_idc)
		level_idc = 40;

	mb_w = venc_div_round_up(width, 16);
	mb_h = venc_div_round_up(height, 16);
	crop_right = (mb_w * 16 - width) / 2;
	crop_bottom = (mb_h * 16 - height) / 2;
	if (crop_right > 0xff || crop_bottom > 0xff)
		return -EINVAL;

	bw_put_bits(&bw, 0x67, 8);		/* NAL type 7 */
	bw_put_bits(&bw, 77, 8);		/* Main profile_idc */
	bw_put_bits(&bw, 0, 8);			/* constraints/reserved */
	bw_put_bits(&bw, level_idc & 0xff, 8);
	bw_put_ue(&bw, 0);			/* seq_parameter_set_id */
	bw_put_ue(&bw, 12);			/* log2_max_frame_num_minus4 */
	bw_put_ue(&bw, 0);			/* pic_order_cnt_type */
	bw_put_ue(&bw, 12);			/* log2_max_pic_order_cnt_lsb_minus4 */
	bw_put_ue(&bw, 1);			/* max_num_ref_frames */
	bw_put_bits(&bw, 0, 1);			/* gaps_in_frame_num_value_allowed */
	bw_put_ue(&bw, mb_w - 1);
	bw_put_ue(&bw, mb_h - 1);
	bw_put_bits(&bw, 1, 1);			/* frame_mbs_only_flag */
	bw_put_bits(&bw, 1, 1);			/* direct_8x8_inference_flag */

	if (crop_right || crop_bottom) {
		bw_put_bits(&bw, 1, 1);		/* frame_cropping_flag */
		bw_put_ue(&bw, 0);		/* crop_left */
		bw_put_ue(&bw, crop_right);
		bw_put_ue(&bw, 0);		/* crop_top */
		bw_put_ue(&bw, crop_bottom);
	} else {
		bw_put_bits(&bw, 0, 1);
	}

	/* VUI */
	bw_put_bits(&bw, 1, 1);			/* vui_parameters_present_flag */
	bw_put_bits(&bw, 0, 1);			/* aspect_ratio_info_present */
	bw_put_bits(&bw, 0, 1);			/* overscan_info_present */
	bw_put_bits(&bw, 1, 1);			/* video_signal_type_present */
	bw_put_bits(&bw, 5, 3);			/* video_format */
	bw_put_bits(&bw, 0, 1);			/* video_full_range_flag */
	bw_put_bits(&bw, 1, 1);			/* colour_description_present */
	bw_put_bits(&bw, 1, 8);			/* colour_primaries: BT.709 */
	bw_put_bits(&bw, 1, 8);			/* transfer_characteristics */
	bw_put_bits(&bw, 1, 8);			/* matrix_coefficients */
	bw_put_bits(&bw, 0, 1);			/* chroma_loc_info_present */
	bw_put_bits(&bw, 0, 1);			/* timing_info_present */
	bw_put_bits(&bw, 0, 1);			/* nal_hrd_parameters_present */
	bw_put_bits(&bw, 0, 1);			/* vcl_hrd_parameters_present */
	bw_put_bits(&bw, 0, 1);			/* pic_struct_present */
	bw_put_bits(&bw, 1, 1);			/* bitstream_restriction_flag */
	bw_put_bits(&bw, 1, 1);			/* motion_vectors_over_pic_boundaries */
	bw_put_ue(&bw, 0);			/* max_bytes_per_pic_denom */
	bw_put_ue(&bw, 0);			/* max_bits_per_mb_denom */
	bw_put_ue(&bw, 16);			/* log2_max_mv_length_horizontal */
	bw_put_ue(&bw, 16);			/* log2_max_mv_length_vertical */
	bw_put_ue(&bw, 0);			/* max_num_reorder_frames */
	bw_put_ue(&bw, 1);			/* max_dec_frame_buffering */
	bw_put_bits(&bw, 1, 1);			/* rbsp_stop_one_bit */
	while (bw.bitpos & 7)
		bw_put_bits(&bw, 0, 1);

	raw_len = (bw.bitpos + 7) / 8;
	raw = bw.data;

	/* Annex-B start code + emulation-prevention insertion. */
	total = 4 + raw_len + 4 + 4;
	if (total > bufsz)
		return -ENOSPC;

	buf[o++] = 0x00;
	buf[o++] = 0x00;
	buf[o++] = 0x00;
	buf[o++] = 0x01;
	for (i = 0; i < raw_len; i++) {
		u8 b = raw[i];

		if (zeros >= 2 && b <= 3) {
			if (o >= bufsz)
				return -ENOSPC;
			buf[o++] = 0x03;
			zeros = 0;
		}
		if (o >= bufsz)
			return -ENOSPC;
		buf[o++] = b;
		if (b == 0)
			zeros++;
		else
			zeros = 0;
	}

	/* PPS (constant Main/CAVLC/deblocking, matches v3a 68 ca 43 c8). */
	buf[o++] = 0x00;
	buf[o++] = 0x00;
	buf[o++] = 0x00;
	buf[o++] = 0x01;
	buf[o++] = 0x68;
	buf[o++] = 0xca;
	buf[o++] = 0x43;
	buf[o++] = 0xc8;

	*out_len = o;
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_venc_h264_build_headers);

static void venc_program_frame(void __iomem *base,
			       struct mtk_venc_h264_frame *f,
			       const struct mtk_venc_h264_layout *l)
{
	u32 low = (l->mb_w * H264_GEOM_A + 1023) >> 10;
	u32 high = low + ((l->mb_w * H264_GEOM_B + 1023) >> 10);
	u32 reg1c4 = (high << 16) | low;
	u32 reg028 = (l->h16 - f->height) + (l->mb_w << 11) + (l->mb_w << 20);
	u32 reg0c = l->mode2 ? 0x104f8000 : 0x102f8000;
	u32 reg10 = (l->mode2 ? 0x03100000 : 0x03300000) |
		    (f->is_idr ? 0x0002b406 : 0x00028500);
	u32 period = f->gop_size ? f->gop_size : 30;
	u32 per_hi = period < 31 ? period : 0;
	u32 per_lo = period < 1024 ? period : 0;
	u32 bitrate_kbps = f->bitrate ? f->bitrate / 1000 : 4000;
	u32 fps = f->fps ? f->fps : 30;
	u32 level_idc = f->level_idc ? f->level_idc : (l->mode2 ? 40 : 31);
	u32 rec = f->slot & 1;
	u32 ref = rec ^ 1;

	if (bitrate_kbps > 0x3ffff)
		bitrate_kbps = 0x3ffff;
	if (fps > 255)
		fps = 255;

	/* Reset VENC_SYS core */
	venc_wr(base, VENC_SW_RST, 0x0);
	(void)readl(base + VENC_SW_RST);
	venc_wr(base, VENC_SW_RST, 0x1);
	(void)readl(base + VENC_SW_RST);
	usleep_range(1000, 2000);

	/* Sequence-level configuration */
	venc_wr(base, 0x004, 0x58000000 | (per_hi << 14) | per_lo);
	venc_wr(base, 0x008, 0x626e5faf);
	venc_wr(base, 0x00c, reg0c);
	venc_wr(base, VENC_PIC_SIZE, (l->mb_h << 16) | l->mb_w);
	venc_wr(base, VENC_STRIDE, reg028);
	venc_wr(base, VENC_MB_COUNT, l->mb_w * l->mb_h);
	venc_wr(base, 0x030, 0x20000000 | (level_idc << 22));
	venc_wr(base, 0x048, 0x40000 + bitrate_kbps);
	venc_wr(base, 0x04c, (fps << 16) | 0x0503);
	venc_wr(base, 0x050, 0x03003300);
	venc_wr(base, 0x11c8, 0x00000006);
	venc_wr(base, 0x054, 0x00000808);
	venc_wr(base, 0x12c, 0x00000200);
	venc_wr(base, 0x1c0, 0x00000011);
	venc_wr(base, 0x1c4, reg1c4);
	venc_wr(base, 0x1204, 0x00000000);
	venc_wr(base, 0x1268, 0x00000000);

	/* Frame-level configuration */
	venc_wr(base, 0x010, reg10);
	venc_wr(base, 0x16c, 0x00000000);
	venc_wr(base, 0x014, 0x00000000);
	venc_wr(base, 0x018, 0x00000000);
	venc_wr(base, 0x01c, 0x00000000);
	venc_wr(base, 0x020, 0x000000ff);
	venc_wr(base, 0x124, 0x00000000);
	venc_wr(base, 0x128, 0x00000000);

	/* Work, bitstream, input and reconstruction/reference buffers */
	venc_wr(base, VENC_WORK_1_ADDR, lower_32_bits(f->work1 >> 4));
	venc_wr(base, VENC_WORK_2_ADDR, lower_32_bits(f->work2 >> 4));
	venc_wr(base, VENC_BS_SIZE, f->bs_size >> 7);
	venc_wr(base, VENC_BS_ADDR, lower_32_bits(f->bs_iova >> 4));
	venc_wr(base, VENC_LUMA_ADDR, lower_32_bits(f->y_iova >> 4));
	venc_wr(base, VENC_CHROMA_ADDR, lower_32_bits(f->uv_iova >> 4));
	venc_wr(base, VENC_SUB_ADDR, 0x00000000);
	/* v3a HAL naming: 0x74/0x78 = REF Y/C, 0x7c/0x80 = REC Y/C. */
	venc_wr(base, VENC_REC_Y_ADDR, lower_32_bits(f->rec_y[rec] >> 4));
	venc_wr(base, VENC_REC_C_ADDR, lower_32_bits(f->rec_c[rec] >> 4));
	venc_wr(base, VENC_REF_Y_ADDR, lower_32_bits(f->rec_y[ref] >> 4));
	venc_wr(base, VENC_REF_C_ADDR, lower_32_bits(f->rec_c[ref] >> 4));
	venc_wr(base, VENC_MV_1_ADDR, lower_32_bits(f->mv[rec] >> 4));
	venc_wr(base, VENC_MV_2_ADDR, lower_32_bits(f->mv[ref] >> 4));

	/* Trigger hardware encode */
	venc_wr(base, VENC_IRQ_ACK, 0x0000003f);
	venc_wr(base, VENC_CFG_START, 0x0f60bf70);
	venc_wr(base, VENC_ENC_CTRL, 0x00000001);
	venc_wr(base, VENC_TRIG, 0x00000004);
}

int mtk_venc_h264_encode_frame(void __iomem *base,
			       struct mtk_venc_h264_frame *f)
{
	struct mtk_venc_h264_layout l;
	u32 len = 0, done = 0;
	int i, ret;

	if (!base || !f || !f->bs_iova || !f->bs_size)
		return -EINVAL;
	ret = mtk_venc_h264_get_layout(f->width, f->height, &l);
	if (ret)
		return ret;

	venc_program_frame(base, f, &l);

	/* Wait for frame IRQ status (0x5c bit2) and bitstream length */
	for (i = 0; i < 2000; i++) {
		done = readl(base + 0x5c);
		len = readl(base + VENC_BS_LEN_OUT);
		if (len && (done & 0x4))
			break;
		usleep_range(500, 1000);
	}
	pr_debug("mtk_venc_h264: %ux%u idr=%d out=%u done=%#x it=%d\n",
		 f->width, f->height, f->is_idr, len, done, i);
	f->out_bytes = len;
	if (len && (done & 0x4))
		return 0;
	pr_err("mtk_venc_h264: timeout %ux%u idr=%d out=%u done=%#x\n",
	       f->width, f->height, f->is_idr, len, done);
	return -ETIMEDOUT;
}
EXPORT_SYMBOL_GPL(mtk_venc_h264_encode_frame);

MODULE_DESCRIPTION("MT6789 direct in-kernel H.264 encoder backend");
MODULE_LICENSE("GPL");
