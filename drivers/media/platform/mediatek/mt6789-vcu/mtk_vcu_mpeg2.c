// SPDX-License-Identifier: GPL-2.0-only
/*
 * mtk_vcu_mpeg2 - direct in-kernel MPEG-2 decoder for MT6789 VDEC.
 *
 * Stage 3 of the MT6789 VDEC port: parses the MPEG-2 sequence/picture
 * headers, generates the VDEC command stream for I and P pictures and
 * drives the hardware through the mtk_vcu kernel API without v3avpud,
 * /dev/vcu or the vendor userspace libraries.
 *
 * The command templates were derived from the eHalCmdProc trace of the
 * vendor stack for the 640x480 Main@Main test stream (test30.m2v) and are
 * parameterised by the parsed headers (f_code, picture type, dimensions,
 * IOVA addresses, frame parity).  The output DPB ring keeps the M21S
 * reference slots; frames are untiled to NV12 for read().
 *
 * Supported: progressive MPEG-2 I/P pictures up to 512 KiB M21S slots.
 * B pictures and arbitrary quantiser matrices are rejected.
 */
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/ioctl.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mm.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <asm/barrier.h>

#include "mtk_vcu_kapi.h"
#include "mtk_vcu_mpeg2.h"

#define M2D_VDEC_WIN		0x16020000UL
#define M2D_VDEC_WIN_SIZE	0x10000UL
#define M2D_IN_SIZE		(2U * 1024 * 1024)
#define M2D_SLOT_SIZE		(512U * 1024)
#define M2D_OUT_MAX		(8U * 1024 * 1024)
#define M2D_RING		4
#define M2D_PAD_BYTES		0x240

struct m2d_buf {
	struct sg_table	sgt;
	struct page	**pages;
	int		npages;
	dma_addr_t	iova;
	void		*vaddr;
	u32		size;
};

enum m2d_kind {
	K_RAW = 0,
	K_READ,
	K_SKIP,
	K_POLL,
	K_IN_B0,
	K_IN_B4,
	K_IN_B8,
	K_IN_END,
	K_VLD88,
	K_VLD90,
	K_VLD2_70,
	K_MC_980,
	K_MC_W,
	K_MC_H,
	K_MC_850,
	K_MC_854,
	K_CUR_0,
	K_CUR_4,
	K_FWD_0,
	K_FWD_4,
	K_BWD_0,
	K_BWD_4,
};


struct m2d_cmd {
	u32 op;
	enum m2d_kind kind;
	u32 base;
	u32 off;
	u32 val;
	u32 mask;
};

static const struct m2d_cmd m2d_tmpl_I0[] = {
	{ 0x02, K_RAW, 0x16025000, 0x0f4, 0x00000000, 0x00000000 }, /* 0 */
	{ 0x02, K_RAW, 0x16020000, 0x108, 0x00000101, 0x00000000 }, /* 1 */
	{ 0x02, K_RAW, 0x16025000, 0x0c8, 0x0000fffe, 0x00000000 }, /* 2 */
	{ 0x02, K_RAW, 0x16025000, 0x0cc, 0x7f6a11df, 0x00000000 }, /* 3 */
	{ 0x02, K_RAW, 0x16025000, 0x178, 0xfffffffb, 0x00000000 }, /* 4 */
	{ 0x02, K_RAW, 0x16025000, 0x084, 0x00000001, 0x00000000 }, /* 5 */
	{ 0x02, K_RAW, 0x16020000, 0x108, 0x00000000, 0x00000000 }, /* 6 */
	{ 0x02, K_RAW, 0x1602f000, 0x018, 0x00000001, 0x00000000 }, /* 7 */
	{ 0x02, K_RAW, 0x16025000, 0x0ec, 0x00000001, 0x00000000 }, /* 8 */
	{ 0x02, K_RAW, 0x16025000, 0x004, 0x00000001, 0x00000000 }, /* 9 */
	{ 0x03, K_READ, 0x16020000, 0x0f4, 0x00000000, 0x00000000 }, /* 10 */
	{ 0x02, K_IN_B4, 0x16020000, 0x0b4, 0x03ff0000, 0x00000000 }, /* 11 */
	{ 0x02, K_IN_B8, 0x16020000, 0x0b8, 0x03ff018c, 0x00000000 }, /* 12 */
	{ 0x02, K_IN_B0, 0x16020000, 0x0b0, 0xffc00000, 0x00000000 }, /* 13 */
	{ 0x02, K_IN_END, 0x16020000, 0x110, 0xffc062e7, 0x00000000 }, /* 14 */
	{ 0x02, K_RAW, 0x16020000, 0x108, 0x00000100, 0x00000000 }, /* 15 */
	{ 0x02, K_RAW, 0x16020000, 0x108, 0x00000000, 0x00000000 }, /* 16 */
	{ 0x02, K_RAW, 0x16020000, 0x09c, 0x00030fff, 0x00000000 }, /* 17 */
	{ 0x06, K_RAW, 0x16020000, 0x0ec, 0x10000000, 0xffffffff }, /* 18 */
	{ 0x02, K_RAW, 0x16020000, 0x08c, 0x00100000, 0x00000000 }, /* 19 */
	{ 0x0d, K_POLL, 0x16020000, 0x0e8, 0x00000000, 0x00000001 }, /* 20 */
	{ 0x02, K_RAW, 0x16020000, 0x08c, 0x00800000, 0x00000000 }, /* 21 */
	{ 0x03, K_READ, 0x16020000, 0x0f0, 0x00000000, 0x00000000 }, /* 22 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 23 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 24 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 25 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 26 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 27 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 28 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 29 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 30 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 31 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 32 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 33 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 34 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 35 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 36 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 37 */
	{ 0x03, K_READ, 0x16020000, 0x040, 0x00000000, 0x00000000 }, /* 38 */
	{ 0x03, K_READ, 0x16020000, 0x0f0, 0x00000000, 0x00000000 }, /* 39 */
	{ 0x02, K_VLD88, 0x16020000, 0x088, 0xe020ffff, 0x00000000 }, /* 40 */
	{ 0x02, K_VLD90, 0x16020000, 0x090, 0x41e001ff, 0x00000000 }, /* 41 */
	{ 0x02, K_VLD2_70, 0x16020800, 0x070, 0x01e00280, 0x00000000 }, /* 42 */
	{ 0x02, K_MC_980, 0x16021000, 0x980, 0x00000028, 0x00000000 }, /* 43 */
	{ 0x02, K_RAW, 0x16020000, 0x104, 0x00000000, 0x00000000 }, /* 44 */
	{ 0x02, K_RAW, 0x16020000, 0x104, 0x00000400, 0x00000000 }, /* 45 */
	{ 0x02, K_RAW, 0x16020000, 0x094, 0x000001ff, 0x00000000 }, /* 46 */
	{ 0x02, K_RAW, 0x16020000, 0x098, 0x000003ff, 0x00000000 }, /* 47 */
	{ 0x02, K_RAW, 0x16021000, 0x220, 0x00000000, 0x00000000 }, /* 48 */
	{ 0x02, K_RAW, 0x16021000, 0xa60, 0x00000000, 0x00000000 }, /* 49 */
	{ 0x02, K_CUR_0, 0x16021000, 0x000, 0x007d2c00, 0x00000000 }, /* 50 */
	{ 0x02, K_CUR_4, 0x16021000, 0x004, 0x00fa5cb0, 0x00000000 }, /* 51 */
	{ 0x02, K_CUR_0, 0x16021000, 0x008, 0x007d2c00, 0x00000000 }, /* 52 */
	{ 0x02, K_CUR_4, 0x16021000, 0x00c, 0x00fa5cb0, 0x00000000 }, /* 53 */
	{ 0x02, K_CUR_0, 0x16021000, 0x000, 0x007d2c00, 0x00000000 }, /* 54 */
	{ 0x02, K_CUR_4, 0x16021000, 0x004, 0x00fa5cb0, 0x00000000 }, /* 55 */
	{ 0x02, K_RAW, 0x16021000, 0x920, 0x01000000, 0xfeffffff }, /* 56 */
	{ 0x02, K_RAW, 0x16024000, 0x03c, 0x10000000, 0xefffffff }, /* 57 */
	{ 0x02, K_MC_850, 0x16021000, 0x850, 0x0fa5cb00, 0x00000000 }, /* 58 */
	{ 0x02, K_MC_854, 0x16021000, 0x854, 0x0fa58000, 0x00000000 }, /* 59 */
	{ 0x02, K_RAW, 0x16021000, 0x858, 0x00000001, 0x00000000 }, /* 60 */
	{ 0x02, K_RAW, 0x16021000, 0x020, 0x00000000, 0x00000000 }, /* 61 */
	{ 0x02, K_RAW, 0x16021000, 0x024, 0x00000000, 0x00000000 }, /* 62 */
	{ 0x02, K_MC_W, 0x16021000, 0x208, 0x00000280, 0x00000000 }, /* 63 */
	{ 0x02, K_MC_H, 0x16021000, 0x20c, 0x000001e0, 0x00000000 }, /* 64 */
	{ 0x02, K_RAW, 0x16020000, 0x08c, 0x004000ff, 0x00000000 }, /* 65 */
	{ 0x0b, K_SKIP, 0x00000000, 0x000, 0x00000000, 0x00000000 }, /* 66 */
	{ 0x0a, K_RAW, 0x16025000, 0x0a4, 0x00000000, 0x00000000 }, /* 67 */
	{ 0x02, K_RAW, 0x16025000, 0x0c8, 0x0000fffe, 0x00000000 }, /* 68 */
	{ 0x02, K_RAW, 0x16025000, 0x0cc, 0x7f6a11df, 0x00000000 }, /* 69 */
	{ 0x02, K_RAW, 0x16025000, 0x178, 0xfffffffb, 0x00000000 }, /* 70 */
	{ 0x02, K_RAW, 0x1602f000, 0x000, 0x00000001, 0x00000000 }, /* 71 */
	{ 0x03, K_READ, 0x16025000, 0x008, 0x00000000, 0x00000000 }, /* 72 */
	{ 0x03, K_READ, 0x16025000, 0x00c, 0x00000000, 0x00000000 }, /* 73 */
	{ 0x03, K_READ, 0x16025000, 0x010, 0x00000000, 0x00000000 }, /* 74 */
	{ 0x03, K_READ, 0x16025000, 0x014, 0x00000000, 0x00000000 }, /* 75 */
	{ 0x03, K_READ, 0x16025000, 0x018, 0x00000000, 0x00000000 }, /* 76 */
	{ 0x03, K_READ, 0x16025000, 0x01c, 0x00000000, 0x00000000 }, /* 77 */
	{ 0x03, K_READ, 0x16025000, 0x020, 0x00000000, 0x00000000 }, /* 78 */
	{ 0x03, K_READ, 0x16025000, 0x024, 0x00000000, 0x00000000 }, /* 79 */
	{ 0x03, K_READ, 0x16021000, 0x028, 0x00000000, 0x00000000 }, /* 80 */
	{ 0x03, K_READ, 0x16021000, 0x02c, 0x00000000, 0x00000000 }, /* 81 */
	{ 0x03, K_READ, 0x16020000, 0x0fc, 0x00000000, 0x00000000 }, /* 82 */
	{ 0x03, K_READ, 0x16020000, 0x0ec, 0x00000000, 0x00000000 }, /* 83 */
	{ 0x06, K_RAW, 0x16020000, 0x0ec, 0x10000000, 0xffffffff }, /* 84 */
	{ 0x03, K_READ, 0x16020000, 0x114, 0x00000000, 0x00000000 }, /* 85 */
	{ 0x03, K_READ, 0x16020000, 0x23c, 0x00000000, 0x00000000 }, /* 86 */
	{ 0x01, K_SKIP, 0x00000000, 0x000, 0x00000000, 0x00000000 }, /* 87 */
	{ 0x0e, K_SKIP, 0x00000000, 0x000, 0x00000000, 0x00000000 }, /* 88 */
};

static const struct m2d_cmd m2d_tmpl_I[] = {
	{ 0x02, K_RAW, 0x16025000, 0x0f4, 0x00000000, 0x00000000 }, /* 0 */
	{ 0x02, K_RAW, 0x16020000, 0x108, 0x00000101, 0x00000000 }, /* 1 */
	{ 0x02, K_RAW, 0x16025000, 0x0c8, 0x0000fffe, 0x00000000 }, /* 2 */
	{ 0x02, K_RAW, 0x16025000, 0x0cc, 0x7f6a11df, 0x00000000 }, /* 3 */
	{ 0x02, K_RAW, 0x16025000, 0x178, 0xfffffffb, 0x00000000 }, /* 4 */
	{ 0x02, K_RAW, 0x16025000, 0x084, 0x00000001, 0x00000000 }, /* 5 */
	{ 0x02, K_RAW, 0x16020000, 0x108, 0x00000000, 0x00000000 }, /* 6 */
	{ 0x02, K_RAW, 0x1602f000, 0x018, 0x00000001, 0x00000000 }, /* 7 */
	{ 0x02, K_RAW, 0x16025000, 0x0ec, 0x00000001, 0x00000000 }, /* 8 */
	{ 0x02, K_RAW, 0x16025000, 0x004, 0x00000001, 0x00000000 }, /* 9 */
	{ 0x03, K_READ, 0x16020000, 0x0f4, 0x00000000, 0x00000000 }, /* 10 */
	{ 0x02, K_IN_B4, 0x16020000, 0x0b4, 0x03f50000, 0x00000000 }, /* 11 */
	{ 0x02, K_IN_B8, 0x16020000, 0x0b8, 0x03f5022f, 0x00000000 }, /* 12 */
	{ 0x02, K_IN_B0, 0x16020000, 0x0b0, 0xfd400000, 0x00000000 }, /* 13 */
	{ 0x02, K_IN_END, 0x16020000, 0x110, 0xfd408b91, 0x00000000 }, /* 14 */
	{ 0x02, K_RAW, 0x16020000, 0x108, 0x00000100, 0x00000000 }, /* 15 */
	{ 0x02, K_RAW, 0x16020000, 0x108, 0x00000000, 0x00000000 }, /* 16 */
	{ 0x02, K_RAW, 0x16020000, 0x09c, 0x00030fff, 0x00000000 }, /* 17 */
	{ 0x06, K_RAW, 0x16020000, 0x0ec, 0x10000000, 0xffffffff }, /* 18 */
	{ 0x02, K_RAW, 0x16020000, 0x08c, 0x00100000, 0x00000000 }, /* 19 */
	{ 0x0d, K_POLL, 0x16020000, 0x0e8, 0x00000000, 0x00000001 }, /* 20 */
	{ 0x02, K_RAW, 0x16020000, 0x08c, 0x00800000, 0x00000000 }, /* 21 */
	{ 0x03, K_READ, 0x16020000, 0x0f0, 0x00000000, 0x00000000 }, /* 22 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 23 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 24 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 25 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 26 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 27 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 28 */
	{ 0x03, K_READ, 0x16020000, 0x0f0, 0x00000000, 0x00000000 }, /* 29 */
	{ 0x02, K_VLD88, 0x16020000, 0x088, 0xe020ffff, 0x00000000 }, /* 30 */
	{ 0x02, K_VLD90, 0x16020000, 0x090, 0x41e001ff, 0x00000000 }, /* 31 */
	{ 0x02, K_VLD2_70, 0x16020800, 0x070, 0x01e00280, 0x00000000 }, /* 32 */
	{ 0x02, K_MC_980, 0x16021000, 0x980, 0x00000028, 0x00000000 }, /* 33 */
	{ 0x02, K_RAW, 0x16020000, 0x104, 0x00000000, 0x00000000 }, /* 34 */
	{ 0x02, K_RAW, 0x16020000, 0x104, 0x00000400, 0x00000000 }, /* 35 */
	{ 0x02, K_RAW, 0x16020000, 0x094, 0x000001ff, 0x00000000 }, /* 36 */
	{ 0x02, K_RAW, 0x16020000, 0x098, 0x000003ff, 0x00000000 }, /* 37 */
	{ 0x02, K_RAW, 0x16021000, 0x220, 0x00000000, 0x00000000 }, /* 38 */
	{ 0x02, K_RAW, 0x16021000, 0xa60, 0x00000000, 0x00000000 }, /* 39 */
	{ 0x02, K_CUR_0, 0x16021000, 0x000, 0x007cec00, 0x00000000 }, /* 40 */
	{ 0x02, K_CUR_4, 0x16021000, 0x004, 0x00f9dcb0, 0x00000000 }, /* 41 */
	{ 0x02, K_CUR_0, 0x16021000, 0x008, 0x007cec00, 0x00000000 }, /* 42 */
	{ 0x02, K_CUR_4, 0x16021000, 0x00c, 0x00f9dcb0, 0x00000000 }, /* 43 */
	{ 0x02, K_CUR_0, 0x16021000, 0x000, 0x007cec00, 0x00000000 }, /* 44 */
	{ 0x02, K_CUR_4, 0x16021000, 0x004, 0x00f9dcb0, 0x00000000 }, /* 45 */
	{ 0x02, K_RAW, 0x16021000, 0x920, 0x01000000, 0xfeffffff }, /* 46 */
	{ 0x02, K_RAW, 0x16024000, 0x03c, 0x10000000, 0xefffffff }, /* 47 */
	{ 0x02, K_MC_850, 0x16021000, 0x850, 0x0f9dcb00, 0x00000000 }, /* 48 */
	{ 0x02, K_MC_854, 0x16021000, 0x854, 0x0f9d8000, 0x00000000 }, /* 49 */
	{ 0x02, K_RAW, 0x16021000, 0x858, 0x00000001, 0x00000000 }, /* 50 */
	{ 0x02, K_RAW, 0x16021000, 0x020, 0x00000000, 0x00000000 }, /* 51 */
	{ 0x02, K_RAW, 0x16021000, 0x024, 0x00000000, 0x00000000 }, /* 52 */
	{ 0x02, K_MC_W, 0x16021000, 0x208, 0x00000280, 0x00000000 }, /* 53 */
	{ 0x02, K_MC_H, 0x16021000, 0x20c, 0x000001e0, 0x00000000 }, /* 54 */
	{ 0x02, K_RAW, 0x16020000, 0x08c, 0x004000ff, 0x00000000 }, /* 55 */
	{ 0x0b, K_SKIP, 0x00000000, 0x000, 0x00000000, 0x00000000 }, /* 56 */
	{ 0x0a, K_RAW, 0x16025000, 0x0a4, 0x00000000, 0x00000000 }, /* 57 */
	{ 0x02, K_RAW, 0x16025000, 0x0c8, 0x0000fffe, 0x00000000 }, /* 58 */
	{ 0x02, K_RAW, 0x16025000, 0x0cc, 0x7f6a11df, 0x00000000 }, /* 59 */
	{ 0x02, K_RAW, 0x16025000, 0x178, 0xfffffffb, 0x00000000 }, /* 60 */
	{ 0x02, K_RAW, 0x1602f000, 0x000, 0x00000001, 0x00000000 }, /* 61 */
	{ 0x03, K_READ, 0x16025000, 0x008, 0x00000000, 0x00000000 }, /* 62 */
	{ 0x03, K_READ, 0x16025000, 0x00c, 0x00000000, 0x00000000 }, /* 63 */
	{ 0x03, K_READ, 0x16025000, 0x010, 0x00000000, 0x00000000 }, /* 64 */
	{ 0x03, K_READ, 0x16025000, 0x014, 0x00000000, 0x00000000 }, /* 65 */
	{ 0x03, K_READ, 0x16025000, 0x018, 0x00000000, 0x00000000 }, /* 66 */
	{ 0x03, K_READ, 0x16025000, 0x01c, 0x00000000, 0x00000000 }, /* 67 */
	{ 0x03, K_READ, 0x16025000, 0x020, 0x00000000, 0x00000000 }, /* 68 */
	{ 0x03, K_READ, 0x16025000, 0x024, 0x00000000, 0x00000000 }, /* 69 */
	{ 0x03, K_READ, 0x16021000, 0x028, 0x00000000, 0x00000000 }, /* 70 */
	{ 0x03, K_READ, 0x16021000, 0x02c, 0x00000000, 0x00000000 }, /* 71 */
	{ 0x03, K_READ, 0x16020000, 0x0fc, 0x00000000, 0x00000000 }, /* 72 */
	{ 0x03, K_READ, 0x16020000, 0x0ec, 0x00000000, 0x00000000 }, /* 73 */
	{ 0x06, K_RAW, 0x16020000, 0x0ec, 0x10000000, 0xffffffff }, /* 74 */
	{ 0x03, K_READ, 0x16020000, 0x114, 0x00000000, 0x00000000 }, /* 75 */
	{ 0x03, K_READ, 0x16020000, 0x23c, 0x00000000, 0x00000000 }, /* 76 */
	{ 0x01, K_SKIP, 0x00000000, 0x000, 0x00000000, 0x00000000 }, /* 77 */
	{ 0x0e, K_SKIP, 0x00000000, 0x000, 0x00000000, 0x00000000 }, /* 78 */
};

static const struct m2d_cmd m2d_tmpl_P_odd[] = {
	{ 0x02, K_RAW, 0x16025000, 0x0f4, 0x00000000, 0x00000000 }, /* 0 */
	{ 0x02, K_RAW, 0x16020000, 0x108, 0x00000101, 0x00000000 }, /* 1 */
	{ 0x02, K_RAW, 0x16025000, 0x0c8, 0x0000fffe, 0x00000000 }, /* 2 */
	{ 0x02, K_RAW, 0x16025000, 0x0cc, 0x7f6a11df, 0x00000000 }, /* 3 */
	{ 0x02, K_RAW, 0x16025000, 0x178, 0xfffffffb, 0x00000000 }, /* 4 */
	{ 0x02, K_RAW, 0x16025000, 0x084, 0x00000001, 0x00000000 }, /* 5 */
	{ 0x02, K_RAW, 0x16020000, 0x108, 0x00000000, 0x00000000 }, /* 6 */
	{ 0x02, K_RAW, 0x1602f000, 0x018, 0x00000001, 0x00000000 }, /* 7 */
	{ 0x02, K_RAW, 0x16025000, 0x0ec, 0x00000001, 0x00000000 }, /* 8 */
	{ 0x02, K_RAW, 0x16025000, 0x004, 0x00000001, 0x00000000 }, /* 9 */
	{ 0x03, K_READ, 0x16020000, 0x0f4, 0x00000000, 0x00000000 }, /* 10 */
	{ 0x02, K_IN_B4, 0x16020000, 0x0b4, 0x03fe0000, 0x00000000 }, /* 11 */
	{ 0x02, K_IN_B8, 0x16020000, 0x0b8, 0x03fe01ec, 0x00000000 }, /* 12 */
	{ 0x02, K_IN_B0, 0x16020000, 0x0b0, 0xff800000, 0x00000000 }, /* 13 */
	{ 0x02, K_IN_END, 0x16020000, 0x110, 0xff807af2, 0x00000000 }, /* 14 */
	{ 0x02, K_RAW, 0x16020000, 0x108, 0x00000100, 0x00000000 }, /* 15 */
	{ 0x02, K_RAW, 0x16020000, 0x108, 0x00000000, 0x00000000 }, /* 16 */
	{ 0x02, K_RAW, 0x16020000, 0x09c, 0x00030fff, 0x00000000 }, /* 17 */
	{ 0x06, K_RAW, 0x16020000, 0x0ec, 0x10000000, 0xffffffff }, /* 18 */
	{ 0x02, K_RAW, 0x16020000, 0x08c, 0x00100000, 0x00000000 }, /* 19 */
	{ 0x0d, K_POLL, 0x16020000, 0x0e8, 0x00000000, 0x00000001 }, /* 20 */
	{ 0x02, K_RAW, 0x16020000, 0x08c, 0x00800000, 0x00000000 }, /* 21 */
	{ 0x03, K_READ, 0x16020000, 0x0f0, 0x00000000, 0x00000000 }, /* 22 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 23 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 24 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 25 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 26 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 27 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 28 */
	{ 0x03, K_READ, 0x16020000, 0x0f0, 0x00000000, 0x00000000 }, /* 29 */
	{ 0x02, K_VLD88, 0x16020000, 0x088, 0xe04044ff, 0x00000000 }, /* 30 */
	{ 0x02, K_VLD90, 0x16020000, 0x090, 0x41e001ff, 0x00000000 }, /* 31 */
	{ 0x02, K_VLD2_70, 0x16020800, 0x070, 0x01e00280, 0x00000000 }, /* 32 */
	{ 0x02, K_MC_980, 0x16021000, 0x980, 0x00000028, 0x00000000 }, /* 33 */
	{ 0x02, K_RAW, 0x16020000, 0x104, 0x00000000, 0x00000000 }, /* 34 */
	{ 0x02, K_RAW, 0x16020000, 0x104, 0x00000400, 0x00000000 }, /* 35 */
	{ 0x02, K_RAW, 0x16020000, 0x094, 0x000001ff, 0x00000000 }, /* 36 */
	{ 0x02, K_RAW, 0x16020000, 0x098, 0x000003ff, 0x00000000 }, /* 37 */
	{ 0x02, K_RAW, 0x16021000, 0x220, 0x00000000, 0x00000000 }, /* 38 */
	{ 0x02, K_RAW, 0x16021000, 0xa60, 0x00000000, 0x00000000 }, /* 39 */
	{ 0x02, K_CUR_0, 0x16021000, 0x000, 0x007d2800, 0x00000000 }, /* 40 */
	{ 0x02, K_CUR_4, 0x16021000, 0x004, 0x00fa54b0, 0x00000000 }, /* 41 */
	{ 0x02, K_CUR_0, 0x16021000, 0x008, 0x007d2800, 0x00000000 }, /* 42 */
	{ 0x02, K_CUR_4, 0x16021000, 0x00c, 0x00fa54b0, 0x00000000 }, /* 43 */
	{ 0x02, K_FWD_0, 0x16021000, 0x000, 0x007d2c00, 0x00000000 }, /* 44 */
	{ 0x02, K_FWD_4, 0x16021000, 0x004, 0x00fa5cb0, 0x00000000 }, /* 45 */
	{ 0x02, K_CUR_0, 0x16021000, 0x008, 0x007d2800, 0x00000000 }, /* 46 */
	{ 0x02, K_CUR_4, 0x16021000, 0x00c, 0x00fa54b0, 0x00000000 }, /* 47 */
	{ 0x02, K_RAW, 0x16021000, 0x018, 0x00000000, 0x00000000 }, /* 48 */
	{ 0x02, K_RAW, 0x16021000, 0x920, 0x01000000, 0xfeffffff }, /* 49 */
	{ 0x02, K_RAW, 0x16024000, 0x03c, 0x10000000, 0xefffffff }, /* 50 */
	{ 0x02, K_MC_850, 0x16021000, 0x850, 0x0fa54b00, 0x00000000 }, /* 51 */
	{ 0x02, K_MC_854, 0x16021000, 0x854, 0x0fa50000, 0x00000000 }, /* 52 */
	{ 0x02, K_RAW, 0x16021000, 0x858, 0x00000001, 0x00000000 }, /* 53 */
	{ 0x02, K_RAW, 0x16021000, 0x020, 0x00000000, 0x00000000 }, /* 54 */
	{ 0x02, K_RAW, 0x16021000, 0x024, 0x00000001, 0x00000000 }, /* 55 */
	{ 0x02, K_MC_W, 0x16021000, 0x208, 0x00000280, 0x00000000 }, /* 56 */
	{ 0x02, K_MC_H, 0x16021000, 0x20c, 0x000001e0, 0x00000000 }, /* 57 */
	{ 0x02, K_RAW, 0x16020000, 0x08c, 0x004000ff, 0x00000000 }, /* 58 */
	{ 0x0b, K_SKIP, 0x00000000, 0x000, 0x00000000, 0x00000000 }, /* 59 */
	{ 0x0a, K_RAW, 0x16025000, 0x0a4, 0x00000000, 0x00000000 }, /* 60 */
	{ 0x02, K_RAW, 0x16025000, 0x0c8, 0x0000fffe, 0x00000000 }, /* 61 */
	{ 0x02, K_RAW, 0x16025000, 0x0cc, 0x7f6a11df, 0x00000000 }, /* 62 */
	{ 0x02, K_RAW, 0x16025000, 0x178, 0xfffffffb, 0x00000000 }, /* 63 */
	{ 0x02, K_RAW, 0x1602f000, 0x000, 0x00000001, 0x00000000 }, /* 64 */
	{ 0x03, K_READ, 0x16025000, 0x008, 0x00000000, 0x00000000 }, /* 65 */
	{ 0x03, K_READ, 0x16025000, 0x00c, 0x00000000, 0x00000000 }, /* 66 */
	{ 0x03, K_READ, 0x16025000, 0x010, 0x00000000, 0x00000000 }, /* 67 */
	{ 0x03, K_READ, 0x16025000, 0x014, 0x00000000, 0x00000000 }, /* 68 */
	{ 0x03, K_READ, 0x16025000, 0x018, 0x00000000, 0x00000000 }, /* 69 */
	{ 0x03, K_READ, 0x16025000, 0x01c, 0x00000000, 0x00000000 }, /* 70 */
	{ 0x03, K_READ, 0x16025000, 0x020, 0x00000000, 0x00000000 }, /* 71 */
	{ 0x03, K_READ, 0x16025000, 0x024, 0x00000000, 0x00000000 }, /* 72 */
	{ 0x03, K_READ, 0x16021000, 0x028, 0x00000000, 0x00000000 }, /* 73 */
	{ 0x03, K_READ, 0x16021000, 0x02c, 0x00000000, 0x00000000 }, /* 74 */
	{ 0x03, K_READ, 0x16020000, 0x0fc, 0x00000000, 0x00000000 }, /* 75 */
	{ 0x03, K_READ, 0x16020000, 0x0ec, 0x00000000, 0x00000000 }, /* 76 */
	{ 0x06, K_RAW, 0x16020000, 0x0ec, 0x10000000, 0xffffffff }, /* 77 */
	{ 0x03, K_READ, 0x16020000, 0x114, 0x00000000, 0x00000000 }, /* 78 */
	{ 0x03, K_READ, 0x16020000, 0x23c, 0x00000000, 0x00000000 }, /* 79 */
	{ 0x01, K_SKIP, 0x00000000, 0x000, 0x00000000, 0x00000000 }, /* 80 */
	{ 0x0e, K_SKIP, 0x00000000, 0x000, 0x00000000, 0x00000000 }, /* 81 */
};

static const struct m2d_cmd m2d_tmpl_P_even[] = {
	{ 0x02, K_RAW, 0x16025000, 0x0f4, 0x00000000, 0x00000000 }, /* 0 */
	{ 0x02, K_RAW, 0x16020000, 0x108, 0x00000101, 0x00000000 }, /* 1 */
	{ 0x02, K_RAW, 0x16025000, 0x0c8, 0x0000fffe, 0x00000000 }, /* 2 */
	{ 0x02, K_RAW, 0x16025000, 0x0cc, 0x7f6a11df, 0x00000000 }, /* 3 */
	{ 0x02, K_RAW, 0x16025000, 0x178, 0xfffffffb, 0x00000000 }, /* 4 */
	{ 0x02, K_RAW, 0x16025000, 0x084, 0x00000001, 0x00000000 }, /* 5 */
	{ 0x02, K_RAW, 0x16020000, 0x108, 0x00000000, 0x00000000 }, /* 6 */
	{ 0x02, K_RAW, 0x1602f000, 0x018, 0x00000001, 0x00000000 }, /* 7 */
	{ 0x02, K_RAW, 0x16025000, 0x0ec, 0x00000001, 0x00000000 }, /* 8 */
	{ 0x02, K_RAW, 0x16025000, 0x004, 0x00000001, 0x00000000 }, /* 9 */
	{ 0x03, K_READ, 0x16020000, 0x0f4, 0x00000000, 0x00000000 }, /* 10 */
	{ 0x02, K_IN_B4, 0x16020000, 0x0b4, 0x03fb0000, 0x00000000 }, /* 11 */
	{ 0x02, K_IN_B8, 0x16020000, 0x0b8, 0x03fb01dc, 0x00000000 }, /* 12 */
	{ 0x02, K_IN_B0, 0x16020000, 0x0b0, 0xfec00000, 0x00000000 }, /* 13 */
	{ 0x02, K_IN_END, 0x16020000, 0x110, 0xfec076e7, 0x00000000 }, /* 14 */
	{ 0x02, K_RAW, 0x16020000, 0x108, 0x00000100, 0x00000000 }, /* 15 */
	{ 0x02, K_RAW, 0x16020000, 0x108, 0x00000000, 0x00000000 }, /* 16 */
	{ 0x02, K_RAW, 0x16020000, 0x09c, 0x00030fff, 0x00000000 }, /* 17 */
	{ 0x06, K_RAW, 0x16020000, 0x0ec, 0x10000000, 0xffffffff }, /* 18 */
	{ 0x02, K_RAW, 0x16020000, 0x08c, 0x00100000, 0x00000000 }, /* 19 */
	{ 0x0d, K_POLL, 0x16020000, 0x0e8, 0x00000000, 0x00000001 }, /* 20 */
	{ 0x02, K_RAW, 0x16020000, 0x08c, 0x00800000, 0x00000000 }, /* 21 */
	{ 0x03, K_READ, 0x16020000, 0x0f0, 0x00000000, 0x00000000 }, /* 22 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 23 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 24 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 25 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 26 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 27 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 28 */
	{ 0x03, K_READ, 0x16020000, 0x0f0, 0x00000000, 0x00000000 }, /* 29 */
	{ 0x02, K_VLD88, 0x16020000, 0x088, 0xe04044ff, 0x00000000 }, /* 30 */
	{ 0x02, K_VLD90, 0x16020000, 0x090, 0x41e001ff, 0x00000000 }, /* 31 */
	{ 0x02, K_VLD2_70, 0x16020800, 0x070, 0x01e00280, 0x00000000 }, /* 32 */
	{ 0x02, K_MC_980, 0x16021000, 0x980, 0x00000028, 0x00000000 }, /* 33 */
	{ 0x02, K_RAW, 0x16020000, 0x104, 0x00000000, 0x00000000 }, /* 34 */
	{ 0x02, K_RAW, 0x16020000, 0x104, 0x00000400, 0x00000000 }, /* 35 */
	{ 0x02, K_RAW, 0x16020000, 0x094, 0x000001ff, 0x00000000 }, /* 36 */
	{ 0x02, K_RAW, 0x16020000, 0x098, 0x000003ff, 0x00000000 }, /* 37 */
	{ 0x02, K_RAW, 0x16021000, 0x220, 0x00000000, 0x00000000 }, /* 38 */
	{ 0x02, K_RAW, 0x16021000, 0xa60, 0x00000000, 0x00000000 }, /* 39 */
	{ 0x02, K_CUR_0, 0x16021000, 0x000, 0x007d1c00, 0x00000000 }, /* 40 */
	{ 0x02, K_CUR_4, 0x16021000, 0x004, 0x00fa3cb0, 0x00000000 }, /* 41 */
	{ 0x02, K_CUR_0, 0x16021000, 0x008, 0x007d1c00, 0x00000000 }, /* 42 */
	{ 0x02, K_CUR_4, 0x16021000, 0x00c, 0x00fa3cb0, 0x00000000 }, /* 43 */
	{ 0x02, K_FWD_0, 0x16021000, 0x008, 0x007d2800, 0x00000000 }, /* 44 */
	{ 0x02, K_FWD_4, 0x16021000, 0x00c, 0x00fa54b0, 0x00000000 }, /* 45 */
	{ 0x02, K_CUR_0, 0x16021000, 0x000, 0x007d1c00, 0x00000000 }, /* 46 */
	{ 0x02, K_CUR_4, 0x16021000, 0x004, 0x00fa3cb0, 0x00000000 }, /* 47 */
	{ 0x02, K_RAW, 0x16021000, 0x018, 0x00000001, 0x00000000 }, /* 48 */
	{ 0x02, K_RAW, 0x16021000, 0x920, 0x01000000, 0xfeffffff }, /* 49 */
	{ 0x02, K_RAW, 0x16024000, 0x03c, 0x10000000, 0xefffffff }, /* 50 */
	{ 0x02, K_MC_850, 0x16021000, 0x850, 0x0fa3cb00, 0x00000000 }, /* 51 */
	{ 0x02, K_MC_854, 0x16021000, 0x854, 0x0fa38000, 0x00000000 }, /* 52 */
	{ 0x02, K_RAW, 0x16021000, 0x858, 0x00000001, 0x00000000 }, /* 53 */
	{ 0x02, K_RAW, 0x16021000, 0x020, 0x00000000, 0x00000000 }, /* 54 */
	{ 0x02, K_RAW, 0x16021000, 0x024, 0x00000000, 0x00000000 }, /* 55 */
	{ 0x02, K_MC_W, 0x16021000, 0x208, 0x00000280, 0x00000000 }, /* 56 */
	{ 0x02, K_MC_H, 0x16021000, 0x20c, 0x000001e0, 0x00000000 }, /* 57 */
	{ 0x02, K_RAW, 0x16020000, 0x08c, 0x004000ff, 0x00000000 }, /* 58 */
	{ 0x0b, K_SKIP, 0x00000000, 0x000, 0x00000000, 0x00000000 }, /* 59 */
	{ 0x0a, K_RAW, 0x16025000, 0x0a4, 0x00000000, 0x00000000 }, /* 60 */
	{ 0x02, K_RAW, 0x16025000, 0x0c8, 0x0000fffe, 0x00000000 }, /* 61 */
	{ 0x02, K_RAW, 0x16025000, 0x0cc, 0x7f6a11df, 0x00000000 }, /* 62 */
	{ 0x02, K_RAW, 0x16025000, 0x178, 0xfffffffb, 0x00000000 }, /* 63 */
	{ 0x02, K_RAW, 0x1602f000, 0x000, 0x00000001, 0x00000000 }, /* 64 */
	{ 0x03, K_READ, 0x16025000, 0x008, 0x00000000, 0x00000000 }, /* 65 */
	{ 0x03, K_READ, 0x16025000, 0x00c, 0x00000000, 0x00000000 }, /* 66 */
	{ 0x03, K_READ, 0x16025000, 0x010, 0x00000000, 0x00000000 }, /* 67 */
	{ 0x03, K_READ, 0x16025000, 0x014, 0x00000000, 0x00000000 }, /* 68 */
	{ 0x03, K_READ, 0x16025000, 0x018, 0x00000000, 0x00000000 }, /* 69 */
	{ 0x03, K_READ, 0x16025000, 0x01c, 0x00000000, 0x00000000 }, /* 70 */
	{ 0x03, K_READ, 0x16025000, 0x020, 0x00000000, 0x00000000 }, /* 71 */
	{ 0x03, K_READ, 0x16025000, 0x024, 0x00000000, 0x00000000 }, /* 72 */
	{ 0x03, K_READ, 0x16021000, 0x028, 0x00000000, 0x00000000 }, /* 73 */
	{ 0x03, K_READ, 0x16021000, 0x02c, 0x00000000, 0x00000000 }, /* 74 */
	{ 0x03, K_READ, 0x16020000, 0x0fc, 0x00000000, 0x00000000 }, /* 75 */
	{ 0x03, K_READ, 0x16020000, 0x0ec, 0x00000000, 0x00000000 }, /* 76 */
	{ 0x06, K_RAW, 0x16020000, 0x0ec, 0x10000000, 0xffffffff }, /* 77 */
	{ 0x03, K_READ, 0x16020000, 0x114, 0x00000000, 0x00000000 }, /* 78 */
	{ 0x03, K_READ, 0x16020000, 0x23c, 0x00000000, 0x00000000 }, /* 79 */
	{ 0x01, K_SKIP, 0x00000000, 0x000, 0x00000000, 0x00000000 }, /* 80 */
	{ 0x0e, K_SKIP, 0x00000000, 0x000, 0x00000000, 0x00000000 }, /* 81 */
};

static const struct m2d_cmd m2d_tmpl_B[] = {
	{ 0x02, K_RAW, 0x16025000, 0x0f4, 0x00000000, 0x00000000 }, /* 0 */
	{ 0x02, K_RAW, 0x16020000, 0x108, 0x00000101, 0x00000000 }, /* 1 */
	{ 0x02, K_RAW, 0x16025000, 0x0c8, 0x0000fffe, 0x00000000 }, /* 2 */
	{ 0x02, K_RAW, 0x16025000, 0x0cc, 0x7f6a11df, 0x00000000 }, /* 3 */
	{ 0x02, K_RAW, 0x16025000, 0x178, 0xfffffffb, 0x00000000 }, /* 4 */
	{ 0x02, K_RAW, 0x16025000, 0x084, 0x00000001, 0x00000000 }, /* 5 */
	{ 0x02, K_RAW, 0x16020000, 0x108, 0x00000000, 0x00000000 }, /* 6 */
	{ 0x02, K_RAW, 0x1602f000, 0x018, 0x00000001, 0x00000000 }, /* 7 */
	{ 0x02, K_RAW, 0x16025000, 0x0ec, 0x00000001, 0x00000000 }, /* 8 */
	{ 0x02, K_RAW, 0x16025000, 0x004, 0x00000001, 0x00000000 }, /* 9 */
	{ 0x03, K_READ, 0x16020000, 0x0f4, 0x00000000, 0x00000000 }, /* 10 */
	{ 0x02, K_IN_B4, 0x16020000, 0x0b4, 0x03fd0000, 0x00000000 }, /* 11 */
	{ 0x02, K_IN_B8, 0x16020000, 0x0b8, 0x03fd011f, 0x00000000 }, /* 12 */
	{ 0x02, K_IN_B0, 0x16020000, 0x0b0, 0xff400000, 0x00000000 }, /* 13 */
	{ 0x02, K_IN_END, 0x16020000, 0x110, 0xff4047bb, 0x00000000 }, /* 14 */
	{ 0x02, K_RAW, 0x16020000, 0x108, 0x00000100, 0x00000000 }, /* 15 */
	{ 0x02, K_RAW, 0x16020000, 0x108, 0x00000000, 0x00000000 }, /* 16 */
	{ 0x02, K_RAW, 0x16020000, 0x09c, 0x00030fff, 0x00000000 }, /* 17 */
	{ 0x06, K_RAW, 0x16020000, 0x0ec, 0x10000000, 0xffffffff }, /* 18 */
	{ 0x02, K_RAW, 0x16020000, 0x08c, 0x00100000, 0x00000000 }, /* 19 */
	{ 0x0d, K_POLL, 0x16020000, 0x0e8, 0x00000000, 0x00000001 }, /* 20 */
	{ 0x02, K_RAW, 0x16020000, 0x08c, 0x00800000, 0x00000000 }, /* 21 */
	{ 0x03, K_READ, 0x16020000, 0x0f0, 0x00000000, 0x00000000 }, /* 22 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 23 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 24 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 25 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 26 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 27 */
	{ 0x03, K_READ, 0x16020000, 0x060, 0x00000000, 0x00000000 }, /* 28 */
	{ 0x03, K_READ, 0x16020000, 0x0f0, 0x00000000, 0x00000000 }, /* 29 */
	{ 0x02, K_VLD88, 0x16020000, 0x088, 0xe0602233, 0x00000000 }, /* 30 */
	{ 0x02, K_VLD90, 0x16020000, 0x090, 0x41e001ff, 0x00000000 }, /* 31 */
	{ 0x02, K_VLD2_70, 0x16020800, 0x070, 0x01e00280, 0x00000000 }, /* 32 */
	{ 0x02, K_MC_980, 0x16021000, 0x980, 0x00000028, 0x00000000 }, /* 33 */
	{ 0x02, K_RAW, 0x16020000, 0x104, 0x00000000, 0x00000000 }, /* 34 */
	{ 0x02, K_RAW, 0x16020000, 0x104, 0x00000400, 0x00000000 }, /* 35 */
	{ 0x02, K_RAW, 0x16020000, 0x094, 0x000001ff, 0x00000000 }, /* 36 */
	{ 0x02, K_RAW, 0x16020000, 0x098, 0x000003ff, 0x00000000 }, /* 37 */
	{ 0x02, K_RAW, 0x16021000, 0x220, 0x00000000, 0x00000000 }, /* 38 */
	{ 0x02, K_RAW, 0x16021000, 0xa60, 0x00000000, 0x00000000 }, /* 39 */
	{ 0x02, K_CUR_0, 0x16021000, 0x000, 0x007d2400, 0x00000000 }, /* 40 */
	{ 0x02, K_CUR_4, 0x16021000, 0x004, 0x00fa4cb0, 0x00000000 }, /* 41 */
	{ 0x02, K_CUR_0, 0x16021000, 0x008, 0x007d2400, 0x00000000 }, /* 42 */
	{ 0x02, K_CUR_4, 0x16021000, 0x00c, 0x00fa4cb0, 0x00000000 }, /* 43 */
	{ 0x02, K_CUR_0, 0x16021000, 0x09c, 0x007d2400, 0x00000000 }, /* 44 */
	{ 0x02, K_CUR_4, 0x16021000, 0x0a0, 0x00fa4cb0, 0x00000000 }, /* 45 */
	{ 0x02, K_FWD_0, 0x16021000, 0x000, 0x007d2c00, 0x00000000 }, /* 46 */
	{ 0x02, K_FWD_4, 0x16021000, 0x004, 0x00fa5cb0, 0x00000000 }, /* 47 */
	{ 0x02, K_BWD_0, 0x16021000, 0x008, 0x007d2800, 0x00000000 }, /* 48 */
	{ 0x02, K_BWD_4, 0x16021000, 0x00c, 0x00fa54b0, 0x00000000 }, /* 49 */
	{ 0x02, K_RAW, 0x16021000, 0x018, 0x00000000, 0x00000000 }, /* 50 */
	{ 0x02, K_CUR_0, 0x16021000, 0x09c, 0x007d2400, 0x00000000 }, /* 51 */
	{ 0x02, K_CUR_4, 0x16021000, 0x0a0, 0x00fa4cb0, 0x00000000 }, /* 52 */
	{ 0x02, K_RAW, 0x16021000, 0x920, 0x01000000, 0xfeffffff }, /* 53 */
	{ 0x02, K_RAW, 0x16024000, 0x03c, 0x10000000, 0xefffffff }, /* 54 */
	{ 0x02, K_MC_850, 0x16021000, 0x850, 0x0fa4cb00, 0x00000000 }, /* 55 */
	{ 0x02, K_MC_854, 0x16021000, 0x854, 0x0fa48000, 0x00000000 }, /* 56 */
	{ 0x02, K_RAW, 0x16021000, 0x858, 0x00000001, 0x00000000 }, /* 57 */
	{ 0x02, K_RAW, 0x16021000, 0x020, 0x00000000, 0x00000000 }, /* 58 */
	{ 0x02, K_RAW, 0x16021000, 0x024, 0x00000004, 0x00000000 }, /* 59 */
	{ 0x02, K_MC_W, 0x16021000, 0x208, 0x00000280, 0x00000000 }, /* 60 */
	{ 0x02, K_MC_H, 0x16021000, 0x20c, 0x000001e0, 0x00000000 }, /* 61 */
	{ 0x02, K_RAW, 0x16020000, 0x08c, 0x004000ff, 0x00000000 }, /* 62 */
	{ 0x0b, K_SKIP, 0x00000000, 0x000, 0x00000000, 0x00000000 }, /* 63 */
	{ 0x0a, K_RAW, 0x16025000, 0x0a4, 0x00000000, 0x00000000 }, /* 64 */
	{ 0x02, K_RAW, 0x16025000, 0x0c8, 0x0000fffe, 0x00000000 }, /* 65 */
	{ 0x02, K_RAW, 0x16025000, 0x0cc, 0x7f6a11df, 0x00000000 }, /* 66 */
	{ 0x02, K_RAW, 0x16025000, 0x178, 0xfffffffb, 0x00000000 }, /* 67 */
	{ 0x02, K_RAW, 0x1602f000, 0x000, 0x00000001, 0x00000000 }, /* 68 */
	{ 0x03, K_READ, 0x16025000, 0x008, 0x00000000, 0x00000000 }, /* 69 */
	{ 0x03, K_READ, 0x16025000, 0x00c, 0x00000000, 0x00000000 }, /* 70 */
	{ 0x03, K_READ, 0x16025000, 0x010, 0x00000000, 0x00000000 }, /* 71 */
	{ 0x03, K_READ, 0x16025000, 0x014, 0x00000000, 0x00000000 }, /* 72 */
	{ 0x03, K_READ, 0x16025000, 0x018, 0x00000000, 0x00000000 }, /* 73 */
	{ 0x03, K_READ, 0x16025000, 0x01c, 0x00000000, 0x00000000 }, /* 74 */
	{ 0x03, K_READ, 0x16025000, 0x020, 0x00000000, 0x00000000 }, /* 75 */
	{ 0x03, K_READ, 0x16025000, 0x024, 0x00000000, 0x00000000 }, /* 76 */
	{ 0x03, K_READ, 0x16021000, 0x028, 0x00000000, 0x00000000 }, /* 77 */
	{ 0x03, K_READ, 0x16021000, 0x02c, 0x00000000, 0x00000000 }, /* 78 */
	{ 0x03, K_READ, 0x16020000, 0x0fc, 0x00000000, 0x00000000 }, /* 79 */
	{ 0x03, K_READ, 0x16020000, 0x0ec, 0x00000000, 0x00000000 }, /* 80 */
	{ 0x06, K_RAW, 0x16020000, 0x0ec, 0x10000000, 0xffffffff }, /* 81 */
	{ 0x03, K_READ, 0x16020000, 0x114, 0x00000000, 0x00000000 }, /* 82 */
	{ 0x03, K_READ, 0x16020000, 0x23c, 0x00000000, 0x00000000 }, /* 83 */
	{ 0x01, K_SKIP, 0x00000000, 0x000, 0x00000000, 0x00000000 }, /* 84 */
	{ 0x0e, K_SKIP, 0x00000000, 0x000, 0x00000000, 0x00000000 }, /* 85 */
};
struct m2d_seq {
	u32 width, height;
	u8 aspect, frame_rate;
	u8 progressive;
	u8 chroma;
	bool load_intra;
	bool load_non_intra;
	u8 intra_matrix[64];
	u8 non_intra_matrix[64];
	bool valid;
};

struct m2d_pic {
	u8 temporal_ref;
	u8 picture_coding_type;
	u8 f_code[4];
	u8 picture_structure;
	u8 frame_pred_frame_dct;
	u8 progressive_frame;
	bool valid;
};

struct m2d_br {
	const u8 *d;
	size_t len;
	size_t bitpos;
	int err;
};

/* ------------------------------------------------------------------ */
/* Shared decoder context (exported to mtk_vcu_v4l2)                  */
/* ------------------------------------------------------------------ */
struct m2d_ctx {
	struct mtk_vcu		*vcu;
	void __iomem		*regs;
	struct m2d_seq		seq;
	struct m2d_seq		next_seq;
	bool			has_next_seq;
	struct m2d_pic		pic;
	u32			pic_offset;
	bool			seq_before_pic;
	u32			frame_idx;
};

static u32 m2d_reg_read(struct m2d_ctx *ctx, u32 abs)
{
	return readl(ctx->regs + (abs - M2D_VDEC_WIN));
}

static void m2d_reg_write(struct m2d_ctx *ctx, u32 abs, u32 val)
{
	writel(val, ctx->regs + (abs - M2D_VDEC_WIN));
	dsb(sy);
}


static inline void m2d_dcache_clean(unsigned long start, unsigned long end)
{
	unsigned long a;

	asm volatile("dsb ishst" ::: "memory");
	for (a = start & ~63UL; a < end; a += 64)
		asm volatile("dc cvac, %0" :: "r"(a) : "memory");
	asm volatile("dsb ish" ::: "memory");
}

static inline void m2d_dcache_inval(unsigned long start, unsigned long end)
{
	unsigned long a;

	asm volatile("dsb ishst" ::: "memory");
	for (a = start & ~63UL; a < end; a += 64)
		asm volatile("dc ivac, %0" :: "r"(a) : "memory");
	asm volatile("dsb ish" ::: "memory");
}

static int m2d_alloc(struct device *dev, struct m2d_buf *b, u32 size)
{
	u32 i, off = 0;
	int ret;

	memset(b, 0, sizeof(*b));
	b->size = PAGE_ALIGN(size);
	b->npages = b->size >> PAGE_SHIFT;
	b->pages = kvmalloc_array(b->npages, sizeof(*b->pages),
				  GFP_KERNEL | __GFP_ZERO);
	if (!b->pages)
		return -ENOMEM;
	for (i = 0; i < b->npages; i++) {
		b->pages[i] = alloc_page(GFP_KERNEL | __GFP_DMA32);
		if (!b->pages[i])
			goto err_pages;
	}
	ret = sg_alloc_table(&b->sgt, b->npages, GFP_KERNEL);
	if (ret)
		goto err_pages;
	{
		struct scatterlist *sg;
		int j = 0;

		for_each_sg(b->sgt.sgl, sg, b->npages, j)
			sg_set_page(sg, b->pages[j], PAGE_SIZE, 0);
	}
	ret = dma_map_sgtable(dev, &b->sgt, DMA_BIDIRECTIONAL, 0);
	if (ret)
		goto err_sgt;
	b->iova = sg_dma_address(b->sgt.sgl);
	{
		struct scatterlist *sg;
		int j;

		for_each_sg(b->sgt.sgl, sg, b->sgt.nents, j) {
			if (sg_dma_address(sg) != b->iova + off) {
				ret = -EINVAL;
				goto err_unmap;
			}
			off += sg_dma_len(sg);
		}
	}
	if (off != b->size) {
		ret = -EIO;
		goto err_unmap;
	}
	b->vaddr = vmap(b->pages, b->npages, VM_MAP, PAGE_KERNEL);
	if (!b->vaddr) {
		ret = -ENOMEM;
		goto err_unmap;
	}
	memset(b->vaddr, 0, b->size);
	m2d_dcache_clean((unsigned long)b->vaddr,
			 (unsigned long)b->vaddr + b->size);
	return 0;
err_unmap:
	dma_unmap_sgtable(dev, &b->sgt, DMA_BIDIRECTIONAL, 0);
err_sgt:
	sg_free_table(&b->sgt);
err_pages:
	for (i = 0; i < b->npages; i++)
		if (b->pages[i])
			__free_page(b->pages[i]);
	kvfree(b->pages);
	b->pages = NULL;
	return ret;
}

static void m2d_free(struct device *dev, struct m2d_buf *b)
{
	u32 i;

	if (b->vaddr)
		vunmap(b->vaddr);
	if (b->pages) {
		dma_unmap_sgtable(dev, &b->sgt, DMA_BIDIRECTIONAL, 0);
		sg_free_table(&b->sgt);
		for (i = 0; i < b->npages; i++)
			__free_page(b->pages[i]);
		kvfree(b->pages);
	}
	memset(b, 0, sizeof(*b));
}

static void m2d_br_init(struct m2d_br *b, const u8 *d, size_t len)
{
	b->d = d;
	b->len = len;
	b->bitpos = 0;
	b->err = 0;
}

static u32 m2d_br_u(struct m2d_br *b, int n)
{
	u32 v = 0;
	int i;

	if (n <= 0)
		return 0;
	if (b->bitpos + (size_t)n > b->len * 8) {
		b->err = 1;
		return 0;
	}
	for (i = 0; i < n; i++) {
		size_t p = b->bitpos++;

		v = (v << 1) | ((b->d[p >> 3] >> (7 - (p & 7))) & 1);
	}
	return v;
}

static int m2d_parse_seq_header(struct m2d_br *b, struct m2d_seq *s)
{
	u32 w, h;
	int i;

	memset(s, 0, sizeof(*s));
	w = m2d_br_u(b, 12);
	h = m2d_br_u(b, 12);
	s->aspect = m2d_br_u(b, 4);
	s->frame_rate = m2d_br_u(b, 4);
	m2d_br_u(b, 18);	/* bit_rate_value */
	if (!m2d_br_u(b, 1))	/* marker bit */
		return -EINVAL;
	m2d_br_u(b, 10);	/* vbv_buffer_size_value */
	m2d_br_u(b, 1);		/* constrained_parameters_flag */
	s->load_intra = m2d_br_u(b, 1);
	if (s->load_intra) {
		if (!m2d_br_u(b, 1))
			return -EINVAL;
		for (i = 0; i < 64; i++)
			s->intra_matrix[i] = m2d_br_u(b, 8);
	}
	s->load_non_intra = m2d_br_u(b, 1);
	if (s->load_non_intra) {
		if (!m2d_br_u(b, 1))
			return -EINVAL;
		for (i = 0; i < 64; i++)
			s->non_intra_matrix[i] = m2d_br_u(b, 8);
	}
	if (b->err || !w || !h)
		return -EINVAL;
	s->width = w;
	s->height = h;
	s->chroma = 1;
	s->valid = true;
	return 0;
}

static int m2d_parse_seq_ext(struct m2d_br *b, struct m2d_seq *s)
{
	u32 id, prog, chroma, wext, hext;

	id = m2d_br_u(b, 4);
	if (id != 1)
		return -EINVAL;
	m2d_br_u(b, 8);		/* profile_and_level_indication */
	prog = m2d_br_u(b, 1);
	chroma = m2d_br_u(b, 2);
	wext = m2d_br_u(b, 2);
	hext = m2d_br_u(b, 2);
	if (b->err)
		return -EINVAL;
	s->progressive = prog;
	s->chroma = chroma;
	s->width += wext << 12;
	s->height += hext << 12;
	return 0;
}

static int m2d_parse_pic_header(struct m2d_br *b, struct m2d_pic *p)
{
	u32 tr, pt;

	tr = m2d_br_u(b, 10);
	pt = m2d_br_u(b, 3);
	m2d_br_u(b, 16);	/* vbv_delay */
	if (pt == 2 || pt == 3) {
		m2d_br_u(b, 1);	/* full_pel_forward_vector */
		m2d_br_u(b, 3);	/* forward_f_code */
	}
	if (pt == 3) {
		m2d_br_u(b, 1);	/* full_pel_backward_vector */
		m2d_br_u(b, 3);	/* backward_f_code */
	}
	while (m2d_br_u(b, 1))
		m2d_br_u(b, 8);	/* extra_information_picture */
	if (b->err || pt < 1 || pt > 3)
		return -EINVAL;
	p->temporal_ref = tr;
	p->picture_coding_type = pt;
	p->valid = true;
	return 0;
}

static int m2d_parse_pic_ext(struct m2d_br *b, struct m2d_pic *p)
{
	u32 id, i;

	id = m2d_br_u(b, 4);
	if (id != 8)
		return -EINVAL;
	for (i = 0; i < 4; i++)
		p->f_code[i] = m2d_br_u(b, 4);
	m2d_br_u(b, 2);		/* intra_dc_precision */
	p->picture_structure = m2d_br_u(b, 2);
	m2d_br_u(b, 1);		/* top_field_first */
	p->frame_pred_frame_dct = m2d_br_u(b, 1);
	m2d_br_u(b, 1);		/* concealment_motion_vectors */
	m2d_br_u(b, 1);		/* q_scale_type */
	m2d_br_u(b, 1);		/* intra_vlc_format */
	m2d_br_u(b, 1);		/* alternate_scan */
	m2d_br_u(b, 1);		/* repeat_first_field */
	m2d_br_u(b, 1);		/* chroma_420_type */
	p->progressive_frame = m2d_br_u(b, 1);
	if (b->err)
		return -EINVAL;
	return 0;
}

/*
 * Parse one access unit: scan the whole buffer for start codes.  A new
 * sequence header seen after the picture header belongs to the next AU
 * (MPEG-2 AU splitting places it at the tail of the previous buffer); it
 * is remembered in d->next_seq and used from the next decode onwards.
 */
static int m2d_parse_au(struct m2d_ctx *ctx, const u8 *data, size_t len)
{
	struct m2d_seq cur_seq = ctx->has_next_seq ? ctx->next_seq : ctx->seq;
	struct m2d_seq next_seq;
	struct m2d_seq *seq_target = &cur_seq;
	struct m2d_pic pic;
	size_t i = 0;
	bool pic_seen = false;
	bool pic_ext_seen = false;
	bool next_valid = false;
	bool seq_before = false;
	u32 pic_offset = 0;

	memset(&pic, 0, sizeof(pic));
	memset(&next_seq, 0, sizeof(next_seq));
	while (i + 4 <= len) {
		size_t j, end, k;
		u32 code;

		if (!(data[i] == 0 && data[i + 1] == 0 &&
		      data[i + 2] == 1)) {
			i++;
			continue;
		}
		code = data[i + 3];
		j = i + 4;
		end = len;
		for (k = j; k + 3 <= len; k++) {
			if (data[k] == 0 && data[k + 1] == 0 &&
			    data[k + 2] == 1) {
				end = k;
				break;
			}
		}
		if (code == 0xb3) {
			struct m2d_br br;

			seq_target = pic_seen ? &next_seq : &cur_seq;
			if (!pic_seen)
				seq_before = true;
			m2d_br_init(&br, data + j, end - j);
			if (m2d_parse_seq_header(&br, seq_target))
				return -EINVAL;
			if (pic_seen)
				next_valid = true;
		} else if (code == 0xb5) {
			struct m2d_br br;
			u32 id;

			m2d_br_init(&br, data + j, end - j);
			id = m2d_br_u(&br, 4);
			m2d_br_init(&br, data + j, end - j);
			if (id == 1) {
				if (m2d_parse_seq_ext(&br, seq_target))
					return -EINVAL;
			} else if (id == 8) {
				if (pic_seen) {
					if (m2d_parse_pic_ext(&br, &pic))
						return -EINVAL;
					pic_ext_seen = true;
				}
			}
		} else if (code == 0x00) {
			struct m2d_br br;

			if (pic_seen)
				return -EINVAL;	/* >1 picture per AU */
			pic_offset = i;
			m2d_br_init(&br, data + j, end - j);
			if (m2d_parse_pic_header(&br, &pic))
				return -EINVAL;
			pic_seen = true;
			seq_target = &cur_seq;
		}
		i = (end > j) ? end : j;
	}
	if (!cur_seq.valid || !pic_seen || !pic_ext_seen)
		return -EINVAL;
	ctx->seq = cur_seq;
	ctx->pic = pic;
	ctx->pic_offset = pic_offset;
	ctx->seq_before_pic = seq_before;
	ctx->has_next_seq = next_valid;
	if (next_valid)
		ctx->next_seq = next_seq;
	return 0;
}

struct m2d_ctx *mtk_vcu_mpeg2_ctx_create(struct mtk_vcu *vcu)
{
	struct m2d_ctx *ctx;

	if (!vcu)
		return NULL;
	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return NULL;
	ctx->vcu = vcu;
	ctx->regs = ioremap(M2D_VDEC_WIN, M2D_VDEC_WIN_SIZE);
	if (!ctx->regs) {
		kfree(ctx);
		return NULL;
	}
	return ctx;
}
EXPORT_SYMBOL_GPL(mtk_vcu_mpeg2_ctx_create);

void mtk_vcu_mpeg2_ctx_destroy(struct m2d_ctx *ctx)
{
	if (!ctx)
		return;
	iounmap(ctx->regs);
	kfree(ctx);
}
EXPORT_SYMBOL_GPL(mtk_vcu_mpeg2_ctx_destroy);

void mtk_vcu_mpeg2_ctx_reset(struct m2d_ctx *ctx)
{
	if (!ctx)
		return;
	memset(&ctx->seq, 0, sizeof(ctx->seq));
	memset(&ctx->next_seq, 0, sizeof(ctx->next_seq));
	memset(&ctx->pic, 0, sizeof(ctx->pic));
	ctx->has_next_seq = false;
	ctx->pic_offset = 0;
	ctx->seq_before_pic = false;
	ctx->frame_idx = 0;
}
EXPORT_SYMBOL_GPL(mtk_vcu_mpeg2_ctx_reset);

int mtk_vcu_mpeg2_ctx_parse(struct m2d_ctx *ctx, const u8 *data, size_t len,
			    struct m2d_info *info)
{
	int ret;

	if (!ctx || !data || !len || !info)
		return -EINVAL;
	ret = m2d_parse_au(ctx, data, len);
	if (ret)
		return ret;
	if (!ctx->seq.progressive || !ctx->seq.width || !ctx->seq.height ||
	    ctx->pic.picture_coding_type < 1 || ctx->pic.picture_coding_type > 3)
		return -EOPNOTSUPP;
	info->width = ctx->seq.width;
	info->height = ctx->seq.height;
	info->picture_coding_type = ctx->pic.picture_coding_type;
	info->progressive = ctx->seq.progressive;
	info->temporal_ref = ctx->pic.temporal_ref;
	/* The first AU keeps the sequence/GOP headers (I0 init template).
	 * Later AUs that start with a sequence header are reduced to the
	 * same picture-start boundary the vendor stack uses: the picture
	 * start code itself plus the preceding zero byte (pic_offset - 1). */
	if (ctx->frame_idx && ctx->seq_before_pic && ctx->pic_offset)
		info->pic_offset = ctx->pic_offset - 1;
	else
		info->pic_offset = 0;
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_vcu_mpeg2_ctx_parse);

static u32 m2d_fcode_bits(const struct m2d_pic *p)
{
	u32 f = p->f_code[3] | ((u32)p->f_code[2] << 4) |
		((u32)p->f_code[0] << 8) | ((u32)p->f_code[1] << 12);

	return f & 0xffff;
}

static u32 m2d_subst(struct m2d_ctx *ctx, const struct m2d_cmd *c,
		     const struct m2d_ios *ios, u32 yoff)
{
	u64 end = ios->in_iova + ios->in_len + M2D_PAD_BYTES;

	switch (c->kind) {
	case K_IN_B0:
		return (u32)ios->in_iova;
	case K_IN_B4:
		return (u32)(ios->in_iova >> 6);
	case K_IN_B8:
		return (u32)((end >> 6) + 1);
	case K_IN_END:
		return (u32)end;
	case K_VLD88:
		return ((u32)ctx->pic.picture_structure << 30) |
		       ((u32)(ctx->seq.progressive & 1) << 29) |
		       ((u32)ctx->pic.picture_coding_type << 21) |
		       m2d_fcode_bits(&ctx->pic);
	case K_VLD90:
		return 0x40000000U | ((ctx->seq.height & 0xfff) << 16) |
		       0x1ffU;
	case K_VLD2_70:
		return ((ctx->seq.height & 0xffff) << 16) |
		       (ctx->seq.width & 0xffff);
	case K_MC_980:
		return DIV_ROUND_UP(ctx->seq.width, 16);
	case K_MC_W:
		return ctx->seq.width;
	case K_MC_H:
		return ctx->seq.height;
	case K_MC_850:
		return (u32)((ios->cur_iova + yoff) >> 4);
	case K_MC_854:
		return (u32)(ios->cur_iova >> 4);
	case K_CUR_0:
		return (u32)(ios->cur_iova >> 9);
	case K_CUR_4:
		return (u32)((ios->cur_iova + yoff) >> 8);
	case K_FWD_0:
		return (u32)(ios->fwd_iova >> 9);
	case K_FWD_4:
		return (u32)((ios->fwd_iova + yoff) >> 8);
	case K_BWD_0:
		return (u32)(ios->bwd_iova >> 9);
	case K_BWD_4:
		return (u32)((ios->bwd_iova + yoff) >> 8);
	default:
		return c->val;
	}
}

static int m2d_exec_cmds(struct m2d_ctx *ctx, const struct m2d_cmd *cmds,
			 size_t n, const struct m2d_ios *ios)
{
	u32 yoff = ctx->seq.width * ALIGN(ctx->seq.height, 32);
	size_t i;
	int wait_ret = -EINVAL;

	for (i = 0; i < n; i++) {
		const struct m2d_cmd *c = &cmds[i];
		u32 abs, v;

		if (c->op == 0x0e)
			break;
		if (c->op == 0 || c->op == 1 || c->op == 4 ||
		    c->op == 5 || c->op == 11)
			continue;
		if (c->op == 0x03) {
			abs = c->base + c->off;
			if (abs >= M2D_VDEC_WIN &&
			    abs + 4 <= M2D_VDEC_WIN + M2D_VDEC_WIN_SIZE)
				(void)m2d_reg_read(ctx, abs);
			continue;
		}
		if (c->op == 0x0a) {
			ktime_t t0 = ktime_get();

			wait_ret = mtk_vcu_kwait_irq(ctx->vcu);
			pr_info("mtk_vcu_mpeg2: frame %u WAIT_ISR ret=%d dt=%lldus\n",
				ctx->frame_idx, wait_ret,
				ktime_to_us(ktime_sub(ktime_get(), t0)));
			continue;
		}
		if (c->op != 0x02 && c->op != 0x06 && c->op != 0x0d) {
			pr_warn("mtk_vcu_mpeg2: unknown op %#x\n", c->op);
			continue;
		}
		abs = c->base + c->off;
		if (abs < M2D_VDEC_WIN ||
		    abs + 4 > M2D_VDEC_WIN + M2D_VDEC_WIN_SIZE) {
			pr_warn("mtk_vcu_mpeg2: bad addr %#x\n", abs);
			continue;
		}
		v = m2d_subst(ctx, c, ios, yoff);
		if (c->op == 0x02) {
			m2d_reg_write(ctx, abs, v);
		} else if (c->op == 0x06) {
			u32 old = m2d_reg_read(ctx, abs);

			m2d_reg_write(ctx, abs, v | (c->mask & old));
		} else {
			int k;

			for (k = 0; k < 0x2711; k++) {
				if (m2d_reg_read(ctx, abs) & c->mask)
					break;
			}
			if (k == 0x2711)
				pr_warn("mtk_vcu_mpeg2: poll timeout addr=%#x mask=%#x\n",
					abs, c->mask);
		}
	}
	return wait_ret;
}

int mtk_vcu_mpeg2_ctx_decode(struct m2d_ctx *ctx, const struct m2d_ios *ios)
{
	const struct m2d_cmd *cmds;
	size_t n;
	u8 type;
	int ret;

	if (!ctx || !ios)
		return -EINVAL;
	type = ctx->pic.picture_coding_type;
	if (type == 1) {
		if (ctx->frame_idx == 0) {
			cmds = m2d_tmpl_I0;
			n = ARRAY_SIZE(m2d_tmpl_I0);
		} else {
			cmds = m2d_tmpl_I;
			n = ARRAY_SIZE(m2d_tmpl_I);
		}
	} else if (type == 2) {
		if (ctx->frame_idx == 0 || !ios->fwd_iova)
			return -EINVAL;
		if (ctx->frame_idx & 1) {
			cmds = m2d_tmpl_P_odd;
			n = ARRAY_SIZE(m2d_tmpl_P_odd);
		} else {
			cmds = m2d_tmpl_P_even;
			n = ARRAY_SIZE(m2d_tmpl_P_even);
		}
	} else if (type == 3) {
		if (ctx->frame_idx == 0 || !ios->fwd_iova || !ios->bwd_iova)
			return -EINVAL;
		cmds = m2d_tmpl_B;
		n = ARRAY_SIZE(m2d_tmpl_B);
	} else {
		return -EINVAL;
	}
	ret = mtk_vcu_kensure_power(ctx->vcu);
	if (ret)
		return ret;
	mtk_vcu_kclear_irq(ctx->vcu);
	ret = m2d_exec_cmds(ctx, cmds, n, ios);
	if (ret)
		return ret;
	ctx->frame_idx++;
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_vcu_mpeg2_ctx_decode);

/* ------------------------------------------------------------------ */
/* Direct /dev/mpeg2_direct device                                    */
/* ------------------------------------------------------------------ */
struct m2d_dev {
	struct device		*dma_dev;
	struct mtk_vcu		*vcu;
	struct m2d_ctx		*ctx;
	struct mutex		lock;
	struct m2d_buf		in;
	struct m2d_buf		ring[M2D_RING];
	u8			*out_nv12;
	u32			out_nv12_size;
	u32			in_len;
	u32			out_len;
	u32			frame_idx;
	u32			slot_cursor;
	int			last_slot;
	int			prev_anchor;
	int			last_anchor;
	struct miscdevice	misc;
};

static struct m2d_dev *m2d;

/* M21S (8-bit planar tiled) -> NV12 */
static void m2d_untile_nv12(const u8 *src, u32 bw, u32 bh, u32 cw, u32 ch,
			    u8 *dst)
{
	u32 ntw = bw / 16, nth = bh / 32;
	u8 *dy = dst;
	u8 *duv = dst + (size_t)cw * ch;
	const u8 *p = src;
	u32 ty, tx, r;

	for (ty = 0; ty < nth; ty++) {
		for (tx = 0; tx < ntw; tx++) {
			u32 x = tx * 16;
			u32 copylen = (x < cw) ? min(16U, cw - x) : 0;

			for (r = 0; r < 32; r++) {
				u32 y = ty * 32 + r;

				if (copylen && y < ch)
					memcpy(dy + (size_t)y * cw + x, p,
					       copylen);
				p += 16;
			}
		}
	}
	p = src + (size_t)bw * bh;
	for (ty = 0; ty < nth; ty++) {
		for (tx = 0; tx < ntw; tx++) {
			u32 x = tx * 16;
			u32 copylen = (x < cw) ? min(16U, cw - x) : 0;

			for (r = 0; r < 16; r++) {
				u32 y = ty * 16 + r;

				if (copylen && y < ch / 2)
					memcpy(duv + (size_t)y * cw + x, p,
					       copylen);
				p += 16;
			}
		}
	}
}

static void m2d_sync_slot(struct m2d_dev *d, int slot)
{
	if (slot < 0)
		return;
	m2d_dcache_clean((unsigned long)d->ring[slot].vaddr,
			 (unsigned long)d->ring[slot].vaddr +
			 d->ring[slot].size);
	dma_sync_sgtable_for_device(d->dma_dev, &d->ring[slot].sgt,
				    DMA_BIDIRECTIONAL);
}

static int m2d_decode(struct m2d_dev *d)
{
	struct m2d_info info;
	struct m2d_ios ios;
	u32 bw, bh, out_size, payload_len;
	u64 fwd = 0, bwd = 0;
	int slot = -1, i, ret;
	bool is_b;

	if (!d->in_len)
		return -EINVAL;
	ret = mtk_vcu_mpeg2_ctx_parse(d->ctx, d->in.vaddr, d->in_len, &info);
	if (ret) {
		dev_err(d->misc.this_device,
			"MPEG-2 header parse failed (len=%u)\n", d->in_len);
		return ret;
	}
	if (info.pic_offset > d->in_len)
		return -EINVAL;
	payload_len = d->in_len - info.pic_offset;
	if (payload_len && info.pic_offset)
		memmove(d->in.vaddr, d->in.vaddr + info.pic_offset,
			payload_len);
	memset(d->in.vaddr + payload_len, 0,
	       min_t(size_t, 0x400, d->in.size - payload_len));
	bw = ALIGN(info.width, 16);
	bh = ALIGN(info.height, 32);
	if (info.width < 16 || info.width > 4096 ||
	    info.height < 16 || info.height > 4096 ||
	    (u64)bw * bh * 3 / 2 > M2D_SLOT_SIZE)
		return -E2BIG;
	out_size = info.width * info.height * 3 / 2;
	if (out_size > d->out_nv12_size)
		return -E2BIG;
	is_b = info.picture_coding_type == 3;
	for (i = 0; i < M2D_RING; i++) {
		slot = d->slot_cursor;
		d->slot_cursor = (d->slot_cursor + 1) % M2D_RING;
		if (slot == d->last_anchor)
			continue;
		if (is_b && slot == d->prev_anchor)
			continue;
		break;
	}
	if (i == M2D_RING) {
		dev_err(d->misc.this_device, "no free DPB slot\n");
		return -EBUSY;
	}
	if (info.picture_coding_type == 2) {
		if (d->last_anchor < 0)
			return -EINVAL;
		fwd = d->ring[d->last_anchor].iova;
	} else if (info.picture_coding_type == 3) {
		if (d->last_anchor < 0 || d->prev_anchor < 0)
			return -EINVAL;
		fwd = d->ring[d->prev_anchor].iova;
		bwd = d->ring[d->last_anchor].iova;
	}
	m2d_dcache_clean((unsigned long)d->in.vaddr,
			 (unsigned long)d->in.vaddr +
			 min_t(size_t, payload_len + 0x400, d->in.size));
	dma_sync_sgtable_for_device(d->dma_dev, &d->in.sgt,
				    DMA_BIDIRECTIONAL);
	m2d_sync_slot(d, slot);
	if (info.picture_coding_type == 2)
		m2d_sync_slot(d, d->last_anchor);
	if (info.picture_coding_type == 3) {
		m2d_sync_slot(d, d->prev_anchor);
		m2d_sync_slot(d, d->last_anchor);
	}
	ios.in_iova = d->in.iova;
	ios.in_len = payload_len;
	ios.cur_iova = d->ring[slot].iova;
	ios.fwd_iova = fwd;
	ios.bwd_iova = bwd;
	ret = mtk_vcu_mpeg2_ctx_decode(d->ctx, &ios);
	if (ret) {
		dev_err(d->misc.this_device, "decode wait failed %d\n", ret);
		return ret;
	}
	dma_sync_sgtable_for_cpu(d->dma_dev, &d->ring[slot].sgt,
				 DMA_BIDIRECTIONAL);
	m2d_dcache_inval((unsigned long)d->ring[slot].vaddr,
			 (unsigned long)d->ring[slot].vaddr + d->ring[slot].size);
	m2d_untile_nv12(d->ring[slot].vaddr, bw, bh, info.width,
			info.height, d->out_nv12);
	d->out_len = out_size;
	d->last_slot = slot;
	if (info.picture_coding_type == 1 || info.picture_coding_type == 2) {
		d->prev_anchor = d->last_anchor;
		d->last_anchor = slot;
	}
	dev_info(d->misc.this_device,
		 "frame %u type=%u %ux%u cur=%#llx fwd=%#llx bwd=%#llx out=%u\n",
		 d->frame_idx, info.picture_coding_type, info.width,
		 info.height, (u64)d->ring[slot].iova, fwd, bwd, out_size);
	d->frame_idx++;
	return 0;
}

static ssize_t m2d_write(struct file *file, const char __user *ubuf,
			 size_t len, loff_t *ppos)
{
	if (!m2d->in.size)
		return -ENODEV;
	if (len > m2d->in.size)
		return -EINVAL;
	if (mutex_lock_interruptible(&m2d->lock))
		return -ERESTARTSYS;
	if (copy_from_user(m2d->in.vaddr, ubuf, len)) {
		mutex_unlock(&m2d->lock);
		return -EFAULT;
	}
	m2d->in_len = len;
	mutex_unlock(&m2d->lock);
	return len;
}

static ssize_t m2d_read(struct file *file, char __user *ubuf, size_t len,
			loff_t *ppos)
{
	size_t n;

	if (mutex_lock_interruptible(&m2d->lock))
		return -ERESTARTSYS;
	if (m2d->last_slot < 0 || !m2d->out_len || *ppos >= m2d->out_len) {
		mutex_unlock(&m2d->lock);
		return 0;
	}
	n = min_t(size_t, len, m2d->out_len - (size_t)*ppos);
	if (copy_to_user(ubuf, m2d->out_nv12 + *ppos, n)) {
		mutex_unlock(&m2d->lock);
		return -EFAULT;
	}
	*ppos += n;
	mutex_unlock(&m2d->lock);
	return n;
}

static long m2d_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	int ret;

	if (cmd != _IO('M', 1))
		return -ENOTTY;
	if (mutex_lock_interruptible(&m2d->lock))
		return -ERESTARTSYS;
	ret = m2d_decode(m2d);
	mutex_unlock(&m2d->lock);
	return ret;
}

static int m2d_open(struct inode *inode, struct file *file)
{
	mutex_lock(&m2d->lock);
	mtk_vcu_mpeg2_ctx_reset(m2d->ctx);
	m2d->in_len = 0;
	m2d->out_len = 0;
	m2d->frame_idx = 0;
	m2d->last_slot = -1;
	m2d->prev_anchor = -1;
	m2d->last_anchor = -1;
	m2d->slot_cursor = 0;
	mutex_unlock(&m2d->lock);
	return 0;
}

static const struct file_operations m2d_fops = {
	.owner		= THIS_MODULE,
	.open		= m2d_open,
	.write		= m2d_write,
	.read		= m2d_read,
	.unlocked_ioctl	= m2d_ioctl,
	.llseek		= default_llseek,
};

static int m2d_alloc_buffers(struct m2d_dev *d)
{
	int i, ret;

	ret = m2d_alloc(d->dma_dev, &d->in, M2D_IN_SIZE);
	if (ret)
		return ret;
	for (i = 0; i < M2D_RING; i++) {
		ret = m2d_alloc(d->dma_dev, &d->ring[i], M2D_SLOT_SIZE);
		if (ret)
			return ret;
	}
	d->out_nv12 = vzalloc(M2D_OUT_MAX);
	if (!d->out_nv12)
		return -ENOMEM;
	d->out_nv12_size = M2D_OUT_MAX;
	return 0;
}

static void m2d_free_buffers(struct m2d_dev *d)
{
	int i;

	vfree(d->out_nv12);
	d->out_nv12 = NULL;
	for (i = 0; i < M2D_RING; i++)
		if (d->ring[i].pages)
			m2d_free(d->dma_dev, &d->ring[i]);
	if (d->in.pages)
		m2d_free(d->dma_dev, &d->in);
}

static int __init m2d_init(void)
{
	struct platform_device *pdev;
	struct device_node *np;
	int ret;

	m2d = kzalloc(sizeof(*m2d), GFP_KERNEL);
	if (!m2d)
		return -ENOMEM;
	mutex_init(&m2d->lock);
	m2d->last_slot = -1;
	m2d->prev_anchor = -1;
	m2d->last_anchor = -1;
	m2d->vcu = mtk_vcu_kget();
	if (!m2d->vcu) {
		pr_err("mtk_vcu_mpeg2: mtk_vcu is not loaded\n");
		ret = -EPROBE_DEFER;
		goto err_free;
	}
	m2d->ctx = mtk_vcu_mpeg2_ctx_create(m2d->vcu);
	if (!m2d->ctx) {
		ret = -ENOMEM;
		goto err_free;
	}
	np = of_find_compatible_node(NULL, NULL, "x676b,vcu-dma");
	if (!np) {
		ret = -ENODEV;
		goto err_ctx;
	}
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev) {
		ret = -ENODEV;
		goto err_ctx;
	}
	m2d->dma_dev = &pdev->dev;
	ret = mtk_vcu_kensure_power(m2d->vcu);
	if (ret)
		goto err_ctx;
	ret = m2d_alloc_buffers(m2d);
	if (ret) {
		m2d_free_buffers(m2d);
		goto err_ctx;
	}
	m2d->misc.minor = MISC_DYNAMIC_MINOR;
	m2d->misc.name = "mpeg2_direct";
	m2d->misc.fops = &m2d_fops;
	ret = misc_register(&m2d->misc);
	if (ret)
		goto err_bufs;
	dev_info(m2d->misc.this_device,
		 "ready: in=%#llx ring=%d x %u slot0=%#llx out_nv12=%u\n",
		 (u64)m2d->in.iova, M2D_RING, M2D_SLOT_SIZE,
		 (u64)m2d->ring[0].iova, m2d->out_nv12_size);
	return 0;
err_bufs:
	m2d_free_buffers(m2d);
err_ctx:
	mtk_vcu_mpeg2_ctx_destroy(m2d->ctx);
err_free:
	kfree(m2d);
	m2d = NULL;
	return ret;
}

static void __exit m2d_exit(void)
{
	if (!m2d)
		return;
	misc_deregister(&m2d->misc);
	m2d_free_buffers(m2d);
	mtk_vcu_mpeg2_ctx_destroy(m2d->ctx);
	kfree(m2d);
	m2d = NULL;
}

module_init(m2d_init);
module_exit(m2d_exit);
MODULE_DESCRIPTION("MT6789 VDEC direct MPEG-2 decoder (no v3avpud)");
MODULE_LICENSE("GPL");
