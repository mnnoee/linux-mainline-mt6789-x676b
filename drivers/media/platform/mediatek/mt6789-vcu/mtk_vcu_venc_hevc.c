// SPDX-License-Identifier: GPL-2.0-only
/*
 * mtk_vcu_venc_hevc - Direct in-kernel MT6789 HEVC encoder backend.
 *
 * Programs VENC_SYS (0x17020000) directly from the register sequence
 * validated on the X676B board (no v3avpud / no /dev/vcu).  The sequence
 * level configuration follows HEVC_SeqLvlMMRSetting() and the frame level
 * configuration follows HEVC_FrmLvlMMRSetting() from libvcodecdrv_v3a.so.
 * VPS/SPS/PPS are generated in software matching HEVC_EncodeVPS/SPS/PPS.
 */
#include <asm/barrier.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/string.h>

#include "mtk_vcu_venc_hevc.h"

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
#define VENC_FRRC_ADDR		0x1170

/* RCPU rate-control geometry constants from v3a (fields 0x438 / 0x43c). */
#define HEVC_GEOM_A		2331
#define HEVC_GEOM_B		777

static inline void venc_wr(void __iomem *base, u32 off, u32 val)
{
	writel(val, base + off);
	dsb(sy);
}

static inline u32 venc_div_round_up(u32 a, u32 b)
{
	return (a + b - 1) / b;
}

u32 mtk_venc_hevc_auto_level_idc(u32 width, u32 height)
{
	u32 coded_h = ALIGN(height, 16);
	u64 ps = (u64)width * coded_h;

	if (ps <= 552960ULL)		/* 640x480: level 3.0 */
		return 90;
	if (ps <= 983040ULL)		/* 1280x720: level 3.1 */
		return 93;
	if (ps <= 2228224ULL)		/* 1600x900 / 1920x1080: level 4.0 */
		return 120;
	if (ps <= 8912896ULL)		/* level 5.0 */
		return 150;
	if (ps <= 35651584ULL)		/* level 6.0 */
		return 180;
	return 186;
}
EXPORT_SYMBOL_GPL(mtk_venc_hevc_auto_level_idc);

int mtk_venc_hevc_get_layout(u32 width, u32 height,
			     struct mtk_venc_hevc_layout *out)
{
	u32 mb_w, mb_h, h32, low, high, mv_w;
	u64 luma, chroma, mv;

	if (!out || !width || !height || width > 8192 || height > 8192)
		return -EINVAL;

	mb_w = venc_div_round_up(width, 16);
	mb_h = venc_div_round_up(height, 16);
	if (!mb_w || !mb_h)
		return -EINVAL;
	h32 = ALIGN(height, 32);

	low = (mb_w * HEVC_GEOM_A + 1023) >> 10;
	high = low + ((mb_w * HEVC_GEOM_B + 1023) >> 10);
	mv_w = ALIGN(mb_w, 8);

	luma = 640 + (u64)high * h32 * 8;
	chroma = (u64)mb_w * h32 * 8 + 128;
	/* HEVC MV buffer is half the H.264 one: mvw * h32 / 4 + 128. */
	mv = (u64)mv_w * h32 / 4 + 128;
	if (luma > U32_MAX || chroma > U32_MAX || mv > U32_MAX)
		return -ERANGE;

	out->mb_w = mb_w;
	out->mb_h = mb_h;
	out->h16 = ALIGN(height, 16);
	out->h32 = h32;
	out->luma_size = (u32)luma;
	out->chroma_size = (u32)chroma;
	out->mv_size = (u32)mv;
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_venc_hevc_get_layout);

/* ------------------------------------------------------------------ */
/* Software VPS/SPS/PPS generation (matches v3a HEVC_Encode* output)  */
/* ------------------------------------------------------------------ */
struct hevc_bw {
	u8 data[128];
	u32 bitpos;
};

static void hevc_put_bits(struct hevc_bw *bw, u32 val, u32 n)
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

static void hevc_put_ue(struct hevc_bw *bw, u32 val)
{
	u32 code = val + 1;
	u32 len = 0;

	while ((code >> (len + 1)) != 0)
		len++;
	hevc_put_bits(bw, 0, len);
	hevc_put_bits(bw, code, len + 1);
}

static void hevc_put_se(struct hevc_bw *bw, s32 val)
{
	u32 code = val > 0 ? 2 * val - 1 : -2 * val;

	hevc_put_ue(bw, code);
}

static void hevc_bw_stop(struct hevc_bw *bw)
{
	hevc_put_bits(bw, 1, 1);
	while (bw->bitpos & 7)
		hevc_put_bits(bw, 0, 1);
}

static void hevc_put_ptl(struct hevc_bw *bw, u32 level_idc, bool vps)
{
	hevc_put_bits(bw, 0, 2);		/* general_profile_space */
	hevc_put_bits(bw, 0, 1);		/* general_tier_flag */
	hevc_put_bits(bw, 1, 5);		/* Main profile */
	hevc_put_bits(bw, 0x60000000, 32);	/* compatibility [1],[2] */
	if (vps) {
		hevc_put_bits(bw, 1, 1);	/* progressive_source */
		hevc_put_bits(bw, 0, 1);	/* interlaced_source */
		hevc_put_bits(bw, 1, 1);	/* non_packed_constraint */
		hevc_put_bits(bw, 1, 1);	/* frame_only_constraint */
	} else {
		hevc_put_bits(bw, 0, 4);
	}
	hevc_put_bits(bw, 0, 32);		/* 44 constraint/reserved bits */
	hevc_put_bits(bw, 0, 12);
	hevc_put_bits(bw, level_idc & 0xff, 8);
}

static int hevc_append_nal(u8 *buf, u32 bufsz, u32 *o,
			   u8 nal0, u8 nal1, const struct hevc_bw *bw)
{
	u32 len = (bw->bitpos + 7) / 8;
	u32 i, zeros = 0;

	if (len > sizeof(bw->data))
		return -ENOSPC;
	/* Worst-case EPB insertion doubles the payload. */
	if (*o + 4 + 2 + len * 2 > bufsz)
		return -ENOSPC;

	buf[(*o)++] = 0x00;
	buf[(*o)++] = 0x00;
	buf[(*o)++] = 0x00;
	buf[(*o)++] = 0x01;
	buf[(*o)++] = nal0;
	buf[(*o)++] = nal1;
	for (i = 0; i < len; i++) {
		u8 b = bw->data[i];

		if (zeros >= 2 && b <= 3) {
			buf[(*o)++] = 0x03;
			zeros = 0;
		}
		buf[(*o)++] = b;
		if (b == 0)
			zeros++;
		else
			zeros = 0;
	}
	return 0;
}

/*
 * Build Annex-B VPS + SPS + PPS for HEVC Main profile:
 *   chroma 4:2:0, 8-bit, log2_max_pic_order_cnt_lsb_minus4 = 4,
 *   one short-term RPS with one negative picture, SAO/temporal MVP/
 *   strong intra smoothing enabled, VUI BT.709, CTU 32 / min CB 16.
 */
int mtk_venc_hevc_build_headers(u32 width, u32 height, u32 level_idc,
				u8 *buf, u32 bufsz, u32 *out_len)
{
	struct hevc_bw bw;
	u32 coded_h, o = 0, crop_bottom;
	int ret;

	if (!buf || !out_len)
		return -EINVAL;
	if (!width || !height || (width & 1) || (height & 1))
		return -EINVAL;
	if (width > 8192 || height > 8192)
		return -EINVAL;

	if (!level_idc)
		level_idc = mtk_venc_hevc_auto_level_idc(width, height);
	coded_h = ALIGN(height, 16);
	crop_bottom = (coded_h - height) / 2;

	/* VPS */
	memset(&bw, 0, sizeof(bw));
	hevc_put_bits(&bw, 0, 4);		/* vps_video_parameter_set_id */
	hevc_put_bits(&bw, 1, 1);		/* base_layer_internal_flag */
	hevc_put_bits(&bw, 1, 1);		/* base_layer_available_flag */
	hevc_put_bits(&bw, 0, 6);		/* max_layers_minus1 */
	hevc_put_bits(&bw, 0, 3);		/* max_sub_layers_minus1 */
	hevc_put_bits(&bw, 1, 1);		/* temporal_id_nesting_flag */
	hevc_put_bits(&bw, 0xffff, 16);		/* reserved_0xffff */
	hevc_put_ptl(&bw, level_idc, true);
	hevc_put_bits(&bw, 1, 1);		/* ordering_info_present */
	hevc_put_ue(&bw, 1);			/* max_dec_pic_buffering_minus1 */
	hevc_put_ue(&bw, 0);			/* max_num_reorder_pics */
	hevc_put_ue(&bw, 0);			/* max_latency_increase_plus1 */
	hevc_put_bits(&bw, 0, 6);		/* max_layer_id */
	hevc_put_ue(&bw, 0);			/* num_layer_sets_minus1 */
	hevc_put_bits(&bw, 0, 1);		/* timing_info_present */
	hevc_put_bits(&bw, 0, 1);		/* extension_flag */
	hevc_bw_stop(&bw);
	ret = hevc_append_nal(buf, bufsz, &o, 0x40, 0x01, &bw);
	if (ret)
		return ret;

	/* SPS */
	memset(&bw, 0, sizeof(bw));
	hevc_put_bits(&bw, 0, 4);		/* sps_video_parameter_set_id */
	hevc_put_bits(&bw, 0, 3);		/* sps_max_sub_layers_minus1 */
	hevc_put_bits(&bw, 1, 1);		/* temporal_id_nesting_flag */
	hevc_put_ptl(&bw, level_idc, false);
	hevc_put_ue(&bw, 0);			/* sps_seq_parameter_set_id */
	hevc_put_ue(&bw, 1);			/* chroma_format_idc = 4:2:0 */
	hevc_put_ue(&bw, width);		/* pic_width_in_luma_samples */
	hevc_put_ue(&bw, coded_h);		/* pic_height_in_luma_samples */
	hevc_put_bits(&bw, 1, 1);		/* conformance_window_flag */
	hevc_put_ue(&bw, 0);			/* conf_win_left_offset */
	hevc_put_ue(&bw, 0);			/* conf_win_right_offset */
	hevc_put_ue(&bw, 0);			/* conf_win_top_offset */
	hevc_put_ue(&bw, crop_bottom);		/* conf_win_bottom_offset */
	hevc_put_ue(&bw, 0);			/* bit_depth_luma_minus8 */
	hevc_put_ue(&bw, 0);			/* bit_depth_chroma_minus8 */
	hevc_put_ue(&bw, 4);			/* log2_max_poc_lsb_minus4 */
	hevc_put_bits(&bw, 1, 1);		/* ordering_info_present */
	hevc_put_ue(&bw, 1);			/* max_dec_pic_buffering_minus1 */
	hevc_put_ue(&bw, 0);			/* max_num_reorder_pics */
	hevc_put_ue(&bw, 0);			/* max_latency_increase_plus1 */
	hevc_put_ue(&bw, 1);			/* log2_min_cb_minus3 */
	hevc_put_ue(&bw, 1);			/* log2_diff_max_min_cb */
	hevc_put_ue(&bw, 1);			/* log2_min_tb_minus2 */
	hevc_put_ue(&bw, 1);			/* log2_diff_max_min_tb */
	hevc_put_ue(&bw, 1);			/* max_transform_hierarchy_inter */
	hevc_put_ue(&bw, 0);			/* max_transform_hierarchy_intra */
	hevc_put_bits(&bw, 0, 1);		/* scaling_list_enabled */
	hevc_put_bits(&bw, 0, 1);		/* amp_enabled */
	hevc_put_bits(&bw, 1, 1);		/* sample_adaptive_offset */
	hevc_put_bits(&bw, 0, 1);		/* pcm_enabled */
	hevc_put_ue(&bw, 1);			/* num_short_term_ref_pic_sets */
	hevc_put_ue(&bw, 1);			/* num_negative_pics */
	hevc_put_ue(&bw, 0);			/* num_positive_pics */
	hevc_put_ue(&bw, 0);			/* delta_poc_s0_minus1[0] */
	hevc_put_bits(&bw, 1, 1);		/* used_by_curr_pic_s0_flag[0] */
	hevc_put_bits(&bw, 0, 1);		/* long_term_ref_pics_present */
	hevc_put_bits(&bw, 1, 1);		/* sps_temporal_mvp_enabled */
	hevc_put_bits(&bw, 1, 1);		/* strong_intra_smoothing */
	hevc_put_bits(&bw, 1, 1);		/* vui_parameters_present */
	hevc_put_bits(&bw, 1, 1);		/* aspect_ratio_info_present */
	hevc_put_bits(&bw, 0, 8);		/* aspect_ratio_idc */
	hevc_put_bits(&bw, 0, 1);		/* overscan_info_present */
	hevc_put_bits(&bw, 1, 1);		/* video_signal_type_present */
	hevc_put_bits(&bw, 5, 3);		/* video_format */
	hevc_put_bits(&bw, 0, 1);		/* video_full_range_flag */
	hevc_put_bits(&bw, 1, 1);		/* colour_description_present */
	hevc_put_bits(&bw, 5, 8);		/* colour_primaries BT.709 */
	hevc_put_bits(&bw, 6, 8);		/* transfer_characteristics */
	hevc_put_bits(&bw, 5, 8);		/* matrix_coefficients */
	hevc_put_bits(&bw, 0, 1);		/* chroma_loc_info_present */
	hevc_put_bits(&bw, 0, 1);		/* neutral_chroma_indication */
	hevc_put_bits(&bw, 0, 1);		/* field_seq_flag */
	hevc_put_bits(&bw, 0, 1);		/* frame_field_info_present */
	hevc_put_bits(&bw, 0, 1);		/* default_display_window */
	hevc_put_bits(&bw, 0, 1);		/* vui_timing_info_present */
	hevc_put_bits(&bw, 0, 1);		/* bitstream_restriction */
	hevc_put_bits(&bw, 0, 1);		/* sps_extension_present */
	hevc_bw_stop(&bw);
	ret = hevc_append_nal(buf, bufsz, &o, 0x42, 0x01, &bw);
	if (ret)
		return ret;

	/* PPS */
	memset(&bw, 0, sizeof(bw));
	hevc_put_ue(&bw, 0);			/* pps_pic_parameter_set_id */
	hevc_put_ue(&bw, 0);			/* pps_seq_parameter_set_id */
	hevc_put_bits(&bw, 0, 1);		/* dependent_slice_segments */
	hevc_put_bits(&bw, 0, 1);		/* output_flag_present */
	hevc_put_bits(&bw, 0, 3);		/* num_extra_slice_header_bits */
	hevc_put_bits(&bw, 1, 1);		/* sign_data_hiding_enabled */
	hevc_put_bits(&bw, 0, 1);		/* cabac_init_present */
	hevc_put_ue(&bw, 0);			/* num_ref_idx_l0_default_active */
	hevc_put_ue(&bw, 0);			/* num_ref_idx_l1_default_active */
	hevc_put_se(&bw, 0);			/* init_qp_minus26 */
	hevc_put_bits(&bw, 0, 1);		/* constrained_intra_pred */
	hevc_put_bits(&bw, 0, 1);		/* transform_skip_enabled */
	hevc_put_bits(&bw, 1, 1);		/* cu_qp_delta_enabled */
	hevc_put_ue(&bw, 0);			/* diff_cu_qp_delta_depth */
	hevc_put_se(&bw, 0);			/* pps_cb_qp_offset */
	hevc_put_se(&bw, 0);			/* pps_cr_qp_offset */
	hevc_put_bits(&bw, 0, 1);		/* slice_chroma_qp_offsets */
	hevc_put_bits(&bw, 0, 1);		/* weighted_pred_flag */
	hevc_put_bits(&bw, 0, 1);		/* weighted_bipred_flag */
	hevc_put_bits(&bw, 0, 1);		/* transquant_bypass_enabled */
	hevc_put_bits(&bw, 0, 1);		/* tiles_enabled_flag */
	hevc_put_bits(&bw, 0, 1);		/* entropy_coding_sync_enabled */
	hevc_put_bits(&bw, 1, 1);		/* loop_filter_across_slices */
	hevc_put_bits(&bw, 1, 1);		/* deblocking_filter_control */
	hevc_put_bits(&bw, 1, 1);		/* deblocking_filter_override */
	hevc_put_bits(&bw, 0, 1);		/* deblocking_filter_disabled */
	hevc_put_se(&bw, 0);			/* pps_beta_offset_div2 */
	hevc_put_se(&bw, 0);			/* pps_tc_offset_div2 */
	hevc_put_bits(&bw, 0, 1);		/* pps_scaling_list_data_present */
	hevc_put_bits(&bw, 0, 1);		/* lists_modification_present */
	hevc_put_ue(&bw, 3);			/* log2_parallel_merge_level_minus2 */
	hevc_put_bits(&bw, 0, 1);		/* slice_segment_header_ext */
	hevc_put_bits(&bw, 0, 1);		/* pps_extension_present */
	hevc_bw_stop(&bw);
	ret = hevc_append_nal(buf, bufsz, &o, 0x44, 0x01, &bw);
	if (ret)
		return ret;

	*out_len = o;
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_venc_hevc_build_headers);

static void venc_program_frame(void __iomem *base,
			       struct mtk_venc_hevc_frame *f,
			       const struct mtk_venc_hevc_layout *l)
{
	u32 low = (l->mb_w * HEVC_GEOM_A + 1023) >> 10;
	u32 high = low + ((l->mb_w * HEVC_GEOM_B + 1023) >> 10);
	u32 reg1c4 = (high << 16) | low;
	u32 pad16 = l->h16 - f->height;
	u32 wpad16 = ALIGN(f->width, 16) - f->width;
	u32 mb32 = ((f->height + 31) >> 5) * ((f->width + 31) >> 5);
	u32 reg024 = (l->mb_h << 16) | l->mb_w;
	u32 reg028 = pad16 + (l->mb_w << 11) + (l->mb_w << 20);
	/* HEVC_SeqLvlMMRSetting: 0x1b8=1, w/h crop padding + area/32 grid. */
	u32 reg02c = (wpad16 << 26) + 0x80000000u + (pad16 << 17) +
		     (pad16 << 21) + mb32;
	u64 area = (u64)f->width * f->height;
	u32 fps = f->fps ? f->fps : 30;
	u32 qmode = 0;
	u32 reg038_seq, reg038_frm;
	u32 gop = f->gop_size ? f->gop_size : 10;
	u32 bitrate_kbps = f->bitrate ? f->bitrate / 1000 : 2000;
	u32 rec = f->slot & 1;
	u32 ref = rec ^ 1;

	/* HEVC_ThroughputSetting default: mode 2 for 1920x1080@30/60,
	 * mode 7 for larger pictures (up to 0x7d8c00 pixels).
	 */
	if ((fps == 30 || fps == 60) && area == 1920ULL * 1080ULL)
		qmode = 2;
	else if ((fps == 30 || fps == 60) && area > 1920ULL * 1080ULL &&
		 area <= 0x7d8c00ULL)
		qmode = 7;
	reg038_seq = 0x2123u | (qmode << 10);
	reg038_frm = 0x21bbu | (qmode << 10);

	if (gop > 0x3fff)
		gop = 0x3fff;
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
	venc_wr(base, 0x004, 0x70000000u | (gop << 14) | gop);
	venc_wr(base, 0x008, 0x000073a0);
	venc_wr(base, 0x00c, 0);
	venc_wr(base, 0x020, 0x200100ff);
	venc_wr(base, VENC_PIC_SIZE, reg024);
	venc_wr(base, VENC_STRIDE, reg028);
	venc_wr(base, 0x1154, (l->mb_w << 16) | l->mb_w);
	venc_wr(base, VENC_MB_COUNT, reg02c);
	venc_wr(base, 0x114c, reg024 << 4);
	venc_wr(base, 0x1150, 0);
	venc_wr(base, 0x115c, (l->mb_h << 12) | l->mb_w);
	venc_wr(base, 0x030, 0x07c00000);
	venc_wr(base, 0x038, reg038_seq);
	venc_wr(base, 0x128, 0);
	venc_wr(base, 0x048, 0x01060000u + bitrate_kbps);
	venc_wr(base, 0x04c, (fps << 16) | 0x0503);
	venc_wr(base, 0x050, 0x02003300);
	venc_wr(base, 0x054, 0x00000808);
	venc_wr(base, 0x1c0, 0x00000011);
	venc_wr(base, 0x1c4, reg1c4);
	venc_wr(base, 0x12b0, 0x000001ff);
	venc_wr(base, 0x12c, 0x00000600);
	venc_wr(base, 0x180, 0x80000040);
	venc_wr(base, 0x184, 0x00000001);
	venc_wr(base, 0x190, fps);
	venc_wr(base, 0x194, 0x00000001);
	venc_wr(base, 0x1240, 0);
	venc_wr(base, 0x008, 0x000073a0);
	venc_wr(base, 0x00c, 0);

	/* Frame-level configuration */
	/* v3a enables ComvSearchEn (bit 8) on P frames at distance >= 2
	 * from the last IDR; with it disabled quality collapses after the
	 * second P frame.  Only the first IDR uses 0x0f68fff5 at 0x000;
	 * later IDRs (periodic/forced) keep 0x0fa0fff5 like any P frame.
	 */
	venc_wr(base, 0x010, f->is_idr ? 0x0000800e :
		(f->comv_search ? 0x00008100 : 0x00008000));
	venc_wr(base, 0x014, f->frame_idx);
	venc_wr(base, 0x018, f->frame_idx);
	/* v3a keeps the latest IDR frame index here (u4IDRPicID). */
	venc_wr(base, 0x01c, f->idr_idx);
	venc_wr(base, 0x020, 0x200100ff);
	venc_wr(base, 0x038, reg038_frm);
	venc_wr(base, 0x048, 0x01040000u + bitrate_kbps);
	venc_wr(base, 0x04c, (fps << 16) | 0x0503);
	venc_wr(base, 0x050, 0x02003300);
	venc_wr(base, 0x054, 0x00000808);
	venc_wr(base, 0x0e4, 0);
	venc_wr(base, 0x11c8, 0);
	venc_wr(base, VENC_BS_SIZE, f->bs_size >> 7);
	venc_wr(base, VENC_BS_ADDR, lower_32_bits(f->bs_iova >> 4));
	venc_wr(base, VENC_LUMA_ADDR, lower_32_bits(f->y_iova >> 4));
	venc_wr(base, VENC_CHROMA_ADDR, lower_32_bits(f->uv_iova >> 4));
	venc_wr(base, VENC_SUB_ADDR, 0);
	venc_wr(base, VENC_REC_Y_ADDR, lower_32_bits(f->rec_y[rec] >> 4));
	venc_wr(base, VENC_REC_C_ADDR, lower_32_bits(f->rec_c[rec] >> 4));
	venc_wr(base, VENC_REF_Y_ADDR, lower_32_bits(f->rec_y[ref] >> 4));
	venc_wr(base, VENC_REF_C_ADDR, lower_32_bits(f->rec_c[ref] >> 4));
	venc_wr(base, VENC_MV_1_ADDR, lower_32_bits(f->mv[rec] >> 4));
	venc_wr(base, VENC_MV_2_ADDR, lower_32_bits(f->mv[ref] >> 4));
	venc_wr(base, VENC_WORK_1_ADDR, lower_32_bits(f->work1 >> 4));
	venc_wr(base, VENC_WORK_2_ADDR, lower_32_bits(f->work2 >> 4));
	venc_wr(base, VENC_FRRC_ADDR, lower_32_bits(f->work3 >> 4));
	venc_wr(base, VENC_IRQ_ACK, 0x000000bf);
	venc_wr(base, VENC_CFG_START,
		f->frame_idx == 0 ? 0x0f68fff5u : 0x0fa0fff5u);
	venc_wr(base, 0x1030, 0);
	venc_wr(base, VENC_ENC_CTRL, 0x00000001);
	venc_wr(base, VENC_TRIG, 0x00000004);
	venc_wr(base, 0x060, 0);
}

int mtk_venc_hevc_encode_frame(void __iomem *base,
			       struct mtk_venc_hevc_frame *f)
{
	struct mtk_venc_hevc_layout l;
	u32 len = 0, done = 0;
	int i, ret;

	if (!base || !f || !f->bs_iova || !f->bs_size)
		return -EINVAL;
	ret = mtk_venc_hevc_get_layout(f->width, f->height, &l);
	if (ret)
		return ret;

	venc_program_frame(base, f, &l);

	/* Wait for frame done bit (0x5c bit2) and bitstream length. */
	for (i = 0; i < 2000; i++) {
		done = readl(base + 0x5c);
		len = readl(base + VENC_BS_LEN_OUT);
		if (len && (done & 0x4))
			break;
		usleep_range(500, 1000);
	}

	/* Stop encoder core like v3a does after fill_vsi_info. */
	venc_wr(base, 0x038, 0x0);
	venc_wr(base, VENC_ENC_CTRL, 0x0);

	pr_debug("mtk_venc_hevc: %ux%u idr=%d idx=%u out=%u done=%#x it=%d\n",
		 f->width, f->height, f->is_idr, f->frame_idx, len, done, i);
	f->out_bytes = len;
	if (len && (done & 0x4))
		return 0;
	pr_err("mtk_venc_hevc: timeout %ux%u idr=%d idx=%u out=%u done=%#x\n",
	       f->width, f->height, f->is_idr, f->frame_idx, len, done);
	return -ETIMEDOUT;
}
EXPORT_SYMBOL_GPL(mtk_venc_hevc_encode_frame);

MODULE_DESCRIPTION("MT6789 direct in-kernel HEVC encoder backend");
MODULE_LICENSE("GPL");
