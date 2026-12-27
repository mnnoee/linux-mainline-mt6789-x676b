// SPDX-License-Identifier: GPL-2.0
/*
 * X676B (MT6789) SENINF / MIPI CSI-2 RX / CAMSV programming.
 *
 * The sequences and values below come from a live register dump of the
 * same board running stock Android with the camera streaming, compared
 * against the idle state (see re_camera/SENINF_CAMSV_MT6789.md, section
 * "live diff").  The vendor kernel leaves the analog block statically
 * configured and only touches a few registers when a stream starts.
 */
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/kernel.h>

#include "x676b_cam.h"
#include "x676b_cam_regs.h"

/* Fixed MT6789 X676B hardware configuration defaults. */
#define XCAM_PHY_PORT_STRIDE	0x4000
#define XCAM_DPHY_PORTS		0x5	/* CSI0 and CSI2 use D-PHY */
#define XCAM_CAM_MUX_OUT	5	/* CAMSV2 (LARB13 port 6) */
#define XCAM_SENINF_D00		1
#define XCAM_CAMSV_MODULE_EN	0x40000015
#define XCAM_CAMSV_INT_EN	0x00011871
#define XCAM_CAMSV_TG_SEN_MODE	0x00012001
#define XCAM_CAMSV_REG2D0	0x000e0010
#define XCAM_CAMSV_DMA_CFG	0x61000000
#define XCAM_CAMSV_FH_EN	0x00000001
#define XCAM_CAMSV_FBC1		0x00008c00
#define XCAM_CAMSV_RCNT_INC	1

static inline void xwr(void __iomem *base, u32 ofs, u32 val)
{
	writel(val, base + ofs);
}

static inline u32 xrd(void __iomem *base, u32 ofs)
{
	return readl(base + ofs);
}

static inline void xset(void __iomem *base, u32 ofs, u32 val)
{
	xwr(base, ofs, xrd(base, ofs) | val);
}

static inline void xclr(void __iomem *base, u32 ofs, u32 val)
{
	xwr(base, ofs, xrd(base, ofs) & ~val);
}

static inline u32 xcam_nib_mask(unsigned int n)
{
	return 0xfu << (8 * (n & 3));
}

static inline u32 xcam_nib_val(unsigned int n, u32 v)
{
	return (v & 0xfu) << (8 * (n & 3));
}

static void xcam_field_wr(void __iomem *base, u32 ofs, u32 mask, u32 val)
{
	u32 v = xrd(base, ofs);

	v = (v & ~mask) | (val & mask);
	xwr(base, ofs, v);
}

static void __iomem *xcam_ana(struct xcam_dev *cam, struct xcam_port *port)
{
	return cam->mipi_rx + XCAM_PHY_PORT_STRIDE * port->csi_port;
}

/* ------------------------------------------------------------------------- */
/* clocks / power                                                            */
/* ------------------------------------------------------------------------- */

int xcam_hw_power_on(struct xcam_dev *cam)
{
	int ret;

	if (cam->powered)
		return 0;

	cam->use_dt_iommu = cam->has_dt_iommu &&
		iommu_get_domain_for_dev(cam->dev) != NULL;
	if (!cam->use_dt_iommu)
		return dev_err_probe(cam->dev, -ENODEV,
				     "iommus present but no IOMMU domain\n");

	ret = clk_bulk_prepare_enable(cam->num_clks, cam->clks);
	if (ret)
		return ret;

	/*
	 * LARB13 (CAMSV/MRAW).  With DT iommus the device is attached to
	 * 14016000.iommu (region 0 / bank 0) and CAMSV2 is LARB13 port 6,
	 * so its NON_SEC_CON must be 0x1 (F_MMU_EN, BANK_SEL=0).  All other
	 * camera ports are unused by this capture path and are routed to
	 * physical addressing (0).
	 */
	if (cam->larb13) {
		unsigned int i;

		/*
		 * OSTDL (outstanding-limit) per port from live vendor dump;
		 * port 6 (CAMSV2) is 0x303.
		 */
		static const u16 larb13_ostdl[12] = {
			0x0202, 0x0c0c, 0x0c0c, 0x0101, 0x0101, 0x0101,
			0x0303, 0x0606, 0x0606, 0x1212, 0x0606, 0x0101,
		};

		for (i = 0; i < 12; i++) {
			xwr(cam->larb13, 0x200 + 4 * i, larb13_ostdl[i]);
			xwr(cam->larb13, 0x380 + 4 * i, (i == 6) ? 0x1 : 0x0);
		}
		xwr(cam->larb13, 0x060, 0x00000fff);
		xwr(cam->larb13, 0x024, 0x00370256);
		xwr(cam->larb13, 0x040, 0x00000001);
		dev_dbg(cam->dev, "larb13 port6=%#x (want 0x1) port0=%#x\n",
			xrd(cam->larb13, 0x398), xrd(cam->larb13, 0x380));
	}
	if (cam->larb14) {
		unsigned int i;

		for (i = 0; i < 8; i++)
			xwr(cam->larb14, 0x380 + 4 * i, 0);
	}

	/*
	 * CAMSYS halt/urgent-FIFO release.  The vendor ISP_Config() writes
	 * 0x1 to all eight HALT registers ("Enable urgent FIFO (DRS)
	 * setting"); the bootloader leaves 0xffffffff/0x0 here, which keeps
	 * the ISP/CAMSV DMA paths halted.  With the halt asserted the TG
	 * still runs (SENINF clocks it) but every IMGO write is rejected with
	 * SV_IMGO_ERR, which is exactly what we see.
	 */
	if (cam->camsys) {
		xwr(cam->camsys, 0x350, 0x1);
		xwr(cam->camsys, 0x354, 0x1);
		xwr(cam->camsys, 0x358, 0x1);
		xwr(cam->camsys, 0x35c, 0x1);
		xwr(cam->camsys, 0x360, 0x1);
		xwr(cam->camsys, 0x364, 0x1);
		xwr(cam->camsys, 0x368, 0x1);
		xwr(cam->camsys, 0x36c, 0x1);
		/* The vendor CG_CON has bits 11 and 12 set; turn them on. */
		xwr(cam->camsys, 0x004, 0x00001800);
		dev_info(cam->dev, "camsys cg_con=%#x halt=%#x/%#x/%#x/%#x\n",
			 xrd(cam->camsys, 0x000), xrd(cam->camsys, 0x350),
			 xrd(cam->camsys, 0x354), xrd(cam->camsys, 0x358),
			 xrd(cam->camsys, 0x35c));
	}

	/*
	 * SMI common and sub-common initialisation.  The bootloader leaves
	 * these blocks with a different (partial) setup; the vendor values
	 * below are the ones the mt6789 SMI driver programs at runtime.
	 * Without them the LARB accepts the CAMSV requests but the common
	 * side rejects them -> SV_IMGO_ERR on the first frame.
	 */
	if (cam->smidisp) {
		xwr(cam->smidisp, 0x100, 0x0000000b);	/* L1LEN */
		xwr(cam->smidisp, 0x220, 0x00004514);	/* BUS_SEL */
		xwr(cam->smidisp, 0x234, 0x0e100e10);	/* M4U_TH */
		xwr(cam->smidisp, 0x238, 0x090a090a);	/* FIFO_TH1 */
		xwr(cam->smidisp, 0x23c, 0x0506090a);	/* FIFO_TH2 */
		xwr(cam->smidisp, 0x300, 0x000004f1);	/* DCM */
		xwr(cam->smidisp, 0x444, 0x00000001);	/* DUMMY */
		xwr(cam->smidisp, 0x100, 0x0000000a);	/* L1LEN */
	}
	if (cam->smicam0) {
		xwr(cam->smicam0, 0x100, 0x0000000a);
		xwr(cam->smicam0, 0x234, 0x00003efe);
		xwr(cam->smicam0, 0x244, 0x00002105);
		xwr(cam->smicam0, 0x300, 0x000004f1);
		xwr(cam->smicam0, 0x444, 0x00000001);
	}
	if (cam->smicam1) {
		xwr(cam->smicam1, 0x100, 0x0000000a);
		xwr(cam->smicam1, 0x234, 0x00003efe);
		xwr(cam->smicam1, 0x244, 0x00002105);
		xwr(cam->smicam1, 0x300, 0x000004f1);
		xwr(cam->smicam1, 0x444, 0x00000001);
	}

	cam->powered = true;
	return 0;
}

void xcam_hw_power_off(struct xcam_dev *cam)
{
	if (!cam->powered)
		return;
	clk_bulk_disable_unprepare(cam->num_clks, cam->clks);
	cam->powered = false;
}

/*
 * Full analog register image of a running port, copied from the live
 * Android dump (CSI1, S5KHM6SX streaming, 2000x1500).  Offsets are
 * relative to the port group base (0x11c80000 + 0x4000*port).
 */
static const u32 xcam_ana_image[][2] = {
	{ 0x0000, 0x00170013 },
	{ 0x0004, 0x00420844 },
	{ 0x0008, 0x44001111 },
	{ 0x000c, 0x02000303 },
	{ 0x0010, 0x00001717 },
	{ 0x0014, 0x00000047 },
	{ 0x0018, 0x04090909 },
	{ 0x001c, 0x04090909 },
	{ 0x0020, 0x203f423f },
	{ 0x0024, 0x30030000 },
	{ 0x0028, 0x00000000 },
	{ 0x002c, 0x00000000 },
	{ 0x0030, 0x00000000 },
	{ 0x0034, 0x00000000 },
	{ 0x0038, 0x00000000 },
	{ 0x003c, 0x00000000 },
	{ 0x0040, 0x03330000 },
	{ 0x0044, 0x00000000 },
	{ 0x0048, 0x00000333 },
	{ 0x004c, 0x00000000 },
	{ 0x0050, 0x00000000 },
	{ 0x0054, 0x00000111 },
	{ 0x0058, 0x00000000 },
	{ 0x005c, 0x00000000 },
	{ 0x0060, 0x00000000 },
	{ 0x0064, 0x00000000 },
	{ 0x0068, 0x00000000 },
	{ 0x006c, 0x00000000 },
	{ 0x0070, 0x00000000 },
	{ 0x0074, 0x00000000 },
	{ 0x0078, 0x00000000 },
	{ 0x007c, 0x00000000 },
	{ 0x0080, 0x00000000 },
	{ 0x0084, 0x00000000 },
	{ 0x0088, 0x00000000 },
	{ 0x008c, 0x00000000 },
	{ 0x0090, 0x00000000 },
	{ 0x0094, 0x00000000 },
	{ 0x0098, 0x00000000 },
	{ 0x009c, 0x00000000 },
	{ 0x00a0, 0x00000000 },
	{ 0x00a4, 0x00000000 },
	{ 0x00a8, 0x00000000 },
	{ 0x00ac, 0x00000000 },
	{ 0x00b0, 0x00000000 },
	{ 0x00b4, 0x00000000 },
	{ 0x00b8, 0x00000000 },
	{ 0x00bc, 0x00000000 },
	{ 0x00c0, 0x00000000 },
	{ 0x00c4, 0x00000000 },
	{ 0x00c8, 0x00000000 },
	{ 0x00cc, 0x00000000 },
	{ 0x00d0, 0x00000000 },
	{ 0x00d4, 0x00000000 },
	{ 0x00d8, 0x00000000 },
	{ 0x00dc, 0x00000000 },
	{ 0x00e0, 0x00000000 },
	{ 0x00e4, 0x00000000 },
	{ 0x00e8, 0x00000000 },
	{ 0x00ec, 0x00000000 },
	{ 0x00f0, 0x000200e2 },
	{ 0x00f4, 0x00000000 },
	{ 0x00f8, 0x00000000 },
	{ 0x00fc, 0x00000000 },
	{ 0x1000, 0x00170013 },
	{ 0x1004, 0x00420844 },
	{ 0x1008, 0x44000808 },
	{ 0x100c, 0x02001111 },
	{ 0x1010, 0x00001f1f },
	{ 0x1014, 0x00000047 },
	{ 0x1018, 0x04090909 },
	{ 0x101c, 0x04090909 },
	{ 0x1020, 0x203f611b },
	{ 0x1024, 0x30030000 },
	{ 0x1028, 0x00000000 },
	{ 0x102c, 0x00000000 },
	{ 0x1030, 0x00000000 },
	{ 0x1034, 0x00000000 },
	{ 0x1038, 0x00000000 },
	{ 0x103c, 0x00000000 },
	{ 0x1040, 0x00130000 },
	{ 0x1044, 0x00000000 },
	{ 0x1048, 0x00000013 },
	{ 0x104c, 0x00000000 },
	{ 0x1050, 0x00000000 },
	{ 0x1054, 0x00000111 },
	{ 0x1058, 0x00000000 },
	{ 0x105c, 0x00000000 },
	{ 0x1060, 0x00000000 },
	{ 0x1064, 0x00000000 },
	{ 0x1068, 0x00000000 },
	{ 0x106c, 0x00000000 },
	{ 0x1070, 0x00000000 },
	{ 0x1074, 0x00000000 },
	{ 0x1078, 0x00000000 },
	{ 0x107c, 0x00000000 },
	{ 0x1080, 0x00000000 },
	{ 0x1084, 0x00000000 },
	{ 0x1088, 0x00000000 },
	{ 0x108c, 0x00000000 },
	{ 0x1090, 0x00000000 },
	{ 0x1094, 0x00000000 },
	{ 0x1098, 0x00000000 },
	{ 0x109c, 0x00000000 },
	{ 0x10a0, 0x00000000 },
	{ 0x10a4, 0x00000000 },
	{ 0x10a8, 0x00000000 },
	{ 0x10ac, 0x00000000 },
	{ 0x10b0, 0x00000000 },
	{ 0x10b4, 0x00000000 },
	{ 0x10b8, 0x00000000 },
	{ 0x10bc, 0x00000000 },
	{ 0x10c0, 0x00000000 },
	{ 0x10c4, 0x00000000 },
	{ 0x10c8, 0x00000000 },
	{ 0x10cc, 0x00000000 },
	{ 0x10d0, 0x00000000 },
	{ 0x10d4, 0x00000000 },
	{ 0x10d8, 0x00000000 },
	{ 0x10dc, 0x00000000 },
	{ 0x10e0, 0x00000000 },
	{ 0x10e4, 0x00000000 },
	{ 0x10e8, 0x00000000 },
	{ 0x10ec, 0x00000000 },
	{ 0x10f0, 0x000200e2 },
	{ 0x10f4, 0x00000000 },
	{ 0x10f8, 0x00000000 },
	{ 0x10fc, 0x00000000 },
	{ 0x2000, 0x00000000 },
	{ 0x2004, 0x00000000 },
	{ 0x2008, 0x00000000 },
	{ 0x200c, 0x00000000 },
	{ 0x2010, 0x10000000 },
	{ 0x2014, 0x10000000 },
	{ 0x2018, 0x00000000 },
	{ 0x201c, 0x00000000 },
	{ 0x2020, 0x10181702 },
	{ 0x2024, 0x10181702 },
	{ 0x2028, 0x10181702 },
	{ 0x202c, 0x10181702 },
	{ 0x2030, 0x00000101 },
	{ 0x2034, 0x00000000 },
	{ 0x2038, 0x00000000 },
	{ 0x203c, 0x00000000 },
	{ 0x2040, 0x0000001d },
	{ 0x2044, 0x0000ffff },
	{ 0x2048, 0x000000f0 },
	{ 0x204c, 0x0000ff1d },
	{ 0x2050, 0x3f000404 },
	{ 0x2054, 0x00030000 },
	{ 0x2058, 0x020000e4 },
	{ 0x205c, 0x00000000 },
	{ 0x2060, 0x00700000 },
	{ 0x2064, 0x00700000 },
	{ 0x2068, 0x00700000 },
	{ 0x206c, 0x00700000 },
	{ 0x2070, 0x00000000 },
	{ 0x2074, 0x00000000 },
	{ 0x2078, 0x00000000 },
	{ 0x207c, 0x00000000 },
	{ 0x2080, 0x80000000 },
	{ 0x2084, 0x00000000 },
	{ 0x2088, 0x80000000 },
	{ 0x208c, 0x00000000 },
	{ 0x2090, 0x00000000 },
	{ 0x2094, 0x00000000 },
	{ 0x2098, 0x00000000 },
	{ 0x209c, 0x00000000 },
	{ 0x20a0, 0x00000000 },
	{ 0x20a4, 0x00000000 },
	{ 0x20a8, 0x00000000 },
	{ 0x20ac, 0x00000000 },
	{ 0x20b0, 0x00000000 },
	{ 0x20b4, 0x00000000 },
	{ 0x20b8, 0x00000000 },
	{ 0x20bc, 0x00000000 },
	{ 0x20c0, 0x00000000 },
	{ 0x20c4, 0x00000000 },
	{ 0x20c8, 0x00000000 },
	{ 0x20cc, 0x00000000 },
	{ 0x20d0, 0x00000000 },
	{ 0x20d4, 0x00000000 },
	{ 0x20d8, 0x00000000 },
	{ 0x20dc, 0x00000000 },
	{ 0x20e0, 0x00000000 },
	{ 0x20e4, 0x00000000 },
	{ 0x20e8, 0x00000000 },
	{ 0x20ec, 0x00000000 },
	{ 0x20f0, 0x000000f0 },
	{ 0x20f4, 0xffffffff },
	{ 0x20f8, 0x00000000 },
	{ 0x20fc, 0x00000000 },
	{ 0x3000, 0x00000007 },
	{ 0x3004, 0x00000000 },
	{ 0x3008, 0x44440012 },
	{ 0x300c, 0x00000000 },
	{ 0x3010, 0x0e492300 },
	{ 0x3014, 0x0e492301 },
	{ 0x3018, 0x12492410 },
	{ 0x301c, 0x00000000 },
	{ 0x3020, 0x00000000 },
	{ 0x3024, 0x02050000 },
	{ 0x3028, 0x00000000 },
	{ 0x302c, 0x00000000 },
	{ 0x3030, 0x00000000 },
	{ 0x3034, 0x02050000 },
	{ 0x3038, 0x00000000 },
	{ 0x303c, 0x00000000 },
	{ 0x3040, 0x00000000 },
	{ 0x3044, 0x02050000 },
	{ 0x3048, 0x00000000 },
	{ 0x304c, 0x00000000 },
	{ 0x3050, 0x00000000 },
	{ 0x3054, 0x09000000 },
	{ 0x3058, 0x00000000 },
	{ 0x305c, 0x00000000 },
	{ 0x3060, 0x00000000 },
	{ 0x3064, 0x00000000 },
	{ 0x3068, 0x00000000 },
	{ 0x306c, 0x00000000 },
	{ 0x3070, 0x00000000 },
	{ 0x3074, 0x00000000 },
	{ 0x3078, 0x00000000 },
	{ 0x307c, 0x00000000 },
	{ 0x3080, 0x0003ffff },
	{ 0x3084, 0x0003ffff },
	{ 0x3088, 0x0003ffff },
	{ 0x308c, 0x0003ffff },
	{ 0x3090, 0x00000000 },
	{ 0x3094, 0x00000000 },
	{ 0x3098, 0x00000000 },
	{ 0x309c, 0x00000000 },
	{ 0x30a0, 0x00000000 },
	{ 0x30a4, 0x00000000 },
	{ 0x30a8, 0x00000000 },
	{ 0x30ac, 0x00000000 },
	{ 0x30b0, 0x00000000 },
	{ 0x30b4, 0x00000000 },
	{ 0x30b8, 0x00000000 },
	{ 0x30bc, 0x00000000 },
	{ 0x30c0, 0x00000000 },
	{ 0x30c4, 0x00000000 },
	{ 0x30c8, 0x00000000 },
	{ 0x30cc, 0x00000000 },
	{ 0x30d0, 0x00000000 },
	{ 0x30d4, 0x00000000 },
	{ 0x30d8, 0x00000000 },
	{ 0x30dc, 0x00000000 },
	{ 0x30e0, 0x00000000 },
	{ 0x30e4, 0x00010101 },
	{ 0x30e8, 0x00000000 },
	{ 0x30ec, 0x00000000 },
	{ 0x30f0, 0x80000000 },
	{ 0x30f4, 0x00000000 },
	{ 0x30f8, 0x00000000 },
	{ 0x30fc, 0x00000000 },
};

/*
 * Analog image for a D-PHY port (GC02M1 on CSI2), captured from the vendor
 * stack in Android while it streamed in portrait mode.  This is the
 * hal_csirx_phyA_setting()/dphy_setting() result: 0x2000 = 0xf01,
 * 0x2004 = 0x80403102, lane enable bits 8..10 and 14 in the lane blocks,
 * and the C-PHY block left at zero.
 */
static const u32 xcam_ana_image_dphy[][2] = {
	{ 0x0000, 0x00074713 }, { 0x0004, 0x00420844 }, { 0x0008, 0x44001111 }, { 0x000c, 0x02000303 },
	{ 0x0010, 0x00001515 }, { 0x0014, 0x00000045 }, { 0x0018, 0x00090909 }, { 0x001c, 0x00090909 },
	{ 0x0020, 0x203f603f }, { 0x0024, 0x30030000 }, { 0x0040, 0x03330000 }, { 0x0054, 0x00000111 },
	{ 0x00f0, 0x000200e2 }, { 0x1000, 0x00070713 }, { 0x1004, 0x00420844 }, { 0x1008, 0x44001818 },
	{ 0x100c, 0x02001111 }, { 0x1010, 0x00001a1a }, { 0x1014, 0x00000045 }, { 0x1018, 0x00090909 },
	{ 0x101c, 0x00090909 }, { 0x1020, 0x203f601b }, { 0x1024, 0x30030000 }, { 0x1040, 0x00330000 },
	{ 0x1054, 0x00000111 }, { 0x10f0, 0x000200e2 }, { 0x2000, 0x00000f01 }, { 0x2004, 0x80403102 },
	{ 0x2010, 0x10000000 }, { 0x2014, 0x10000000 }, { 0x2020, 0x30201702 }, { 0x2024, 0x30201702 },
	{ 0x2028, 0x30201702 }, { 0x202c, 0x30201702 }, { 0x2030, 0x00000101 }, { 0x2034, 0x00000001 },
	{ 0x2040, 0x0000001d }, { 0x2044, 0x0000ffff }, { 0x2048, 0x000000f0 }, { 0x204c, 0x0000ff1d },
	{ 0x2050, 0x3f000404 }, { 0x2054, 0x00030000 }, { 0x2058, 0x020000e4 }, { 0x2060, 0x00700000 },
	{ 0x2064, 0x00700000 }, { 0x2068, 0x00700000 }, { 0x206c, 0x00700000 }, { 0x2080, 0x80000000 },
	{ 0x2088, 0x80000000 }, { 0x20f0, 0x000000f0 }, { 0x20f4, 0xffffffff }, { 0x2110, 0x00005f00 },
	{ 0x2114, 0x00040387 }, { 0x2118, 0x00000704 }, { 0x2120, 0x00007d00 }, { 0x2124, 0x00040387 },
	{ 0x2128, 0x00000704 }, { 0x2130, 0x0000af00 }, { 0x2134, 0x00040387 }, { 0x2138, 0x00000704 },
	{ 0x2140, 0x0000be00 }, { 0x2144, 0x00040387 }, { 0x2148, 0x00000704 }, { 0x2184, 0x00000001 },
	{ 0x2188, 0x01050701 }, { 0x2190, 0x00000002 }, { 0x2198, 0x0000ffff }, { 0x21a0, 0x00000002 },
	{ 0x21a8, 0x0000ffff }, { 0x21b0, 0x00000002 }, { 0x21b8, 0x0000ffff }, { 0x21c0, 0x00000002 },
	{ 0x21c8, 0x0000ffff }, { 0x21f0, 0x000000ff }, { 0x221c, 0xffff0000 }, { 0x2264, 0xffffffff },
	{ 0x2284, 0x0000ffff }, { 0x228c, 0x00005161 }, { 0x3008, 0x44440012 }, { 0x3010, 0x0e492300 },
	{ 0x3014, 0x0e492301 }, { 0x3018, 0x12492410 }, { 0x3080, 0x0003ffff }, { 0x3084, 0x0003ffff },
	{ 0x3088, 0x0003ffff }, { 0x308c, 0x0003ffff }, { 0x30f0, 0x80000000 }, { 0x3100, 0x10100000 },
	{ 0x3104, 0xffffffff }, { 0x3130, 0x0f0f0380 }, { 0x3134, 0x00005161 },
};

static void xcam_ana_apply(struct xcam_dev *cam, struct xcam_port *port)
{
	void __iomem *g = xcam_ana(cam, port);
	const u32 (*img)[2];
	unsigned int n, i;
	bool dphy = XCAM_DPHY_PORTS & BIT(port->csi_port);

	if (dphy) {
		img = xcam_ana_image_dphy;
		n = ARRAY_SIZE(xcam_ana_image_dphy);
	} else {
		img = xcam_ana_image;
		n = ARRAY_SIZE(xcam_ana_image);
	}

	/*
	 * Power the analog/PLL blocks (+0x0000 and +0x1000) first using the
	 * exact sequence from hal_csirx_phyA_power_on(); the 0x2000 digital
	 * block is only writable once phyA is powered.
	 */
	xclr(g, 0x0020, 0x003f0000);
	xclr(g, 0x1020, 0x003f0000);
	xclr(g, 0x0000, 0x3);
	xclr(g, 0x1000, 0x3);
	udelay(200);

	xset(g, 0x0000, 0x1);
	xset(g, 0x1000, 0x1);
	udelay(30);
	xset(g, 0x0000, 0x2);
	xset(g, 0x1000, 0x2);
	udelay(2);
	xset(g, 0x0020, 0x003f0000);
	xset(g, 0x1020, 0x003f0000);
	udelay(2);

	for (i = 0; i < n; i++) {
		u32 off = img[i][0];

		if (!img[i][1])
			continue;
		if (off == 0x0048 || off == 0x1048)
			continue;
		xwr(g, off, img[i][1]);
	}
	/* These two only latch once the rest of the port is up. */
	udelay(10);
	if (!dphy) {
		xwr(g, 0x0048, 0x00000333);
		xwr(g, 0x1048, 0x00000013);
	}
	if (dphy) {
		if (port->csi_port == 0) {
			/*
			 * HI1631Q (CSI0, D-PHY 4-lane) stock Android values
			 * (camera_logs_front.txt):
			 *   mipi port 4: ANA_0=0x74713, ANA_8=0x203f413f
			 *   mipi port 5: ANA_0=0x70713, ANA_8=0x203f601b
			 */
			xwr(g, 0x0000, 0x00074713);
			xwr(g, 0x0020, 0x203f413f);
			xwr(g, 0x1000, 0x00070713);
			xwr(g, 0x1020, 0x203f601b);
		}
		if (port->lanes > 1) {
			xwr(g, 0x0008, 0x44000707);
			xwr(g, 0x000c, 0x02001010);
			xwr(g, 0x0010, 0x00000000);
			xwr(g, 0x1008, 0x44000000);
			xwr(g, 0x100c, 0x02000000);
			xwr(g, 0x1010, 0x00000000);
			xwr(g, 0x2030, 0x00000110);
			xwr(g, 0x2034, 0x01010101);
		}
	}
	/* D-PHY: 0x2000/0x2004 already came from the captured image. */
	udelay(10);
}

/* ------------------------------------------------------------------------- */
/* port + SENINF bring-up                                                    */
/* ------------------------------------------------------------------------- */

/*
 * CSI-2 receiver configuration the vendor kernel writes on every stream
 * start (captured live, identical for the C-PHY main sensor and the D-PHY
 * macro sensor except for the lane-dependent bits handled below).
 */
static const u32 xcam_seninf_csi2_table[][2] = {
	{ 0x02f8, 0x00ff0000 }, { 0x0618, 0x00010030 },
	{ 0x061c, 0x87654321 },
	{ 0x0a20, 0x002b0011 }, { 0x0a28, 0x002b0111 },
	{ 0x0a80, 0x00010810 }, { 0x0a84, 0x10081818 },
	{ 0x0a90, 0x01800990 }, { 0x0a94, 0x11881998 },
	{ 0x0aa0, 0x02400a51 }, { 0x0aa4, 0x12481a59 },
	{ 0x0ab0, 0x03c00bd0 }, { 0x0ab4, 0x13c81bd8 },
	{ 0x0ac0, 0x80000000 },
	{ 0x0ad0, 0x000f0000 },
	{ 0x0af8, 0x00ff0000 }, { 0x0afc, 0x00070007 },
	{ 0x0b04, 0x2e2d2c2b }, { 0x0b08, 0x1f1d192f },
	{ 0x0b0c, 0x00002422 }, { 0x0b18, 0x12121212 },
	{ 0x0d10, 0x80000000 }, { 0x0da0, 0x40000000 },
	{ 0x0df0, 0x00ff0000 },
};

int xcam_hw_port_config(struct xcam_dev *cam, struct xcam_port *port)
{
	void __iomem *g = xcam_ana(cam, port);
	unsigned int inst = port->seninf_id;
	u32 lane_code, settle;
	u32 v;

	/*
	 * The vendor HAL encodes the receiver lane mask as
	 * 1 lane -> 0x3, 2 -> 0x7, 3 -> 0xf, 4 -> 0x1
	 * (hal_csirx_seninf_csi2_setting).  BIT(n)-1 works for 2 and 3
	 * lanes but is wrong for a single-lane sensor: it would leave the
	 * clock lane disabled.
	 */
	/*
	 * Empirically (vendor dump, 3 lanes): 0xa00 = 0x7, i.e. one bit
	 * per data lane.  The HAL's "3 -> 0xf" belongs to the analog lane
	 * block, not to this register.
	 */
	lane_code = BIT(clamp(port->lanes, 1u, 4u)) - 1;
	settle = port->lanes == 1 ? 2 : 4;

	/* Analog: replay the vendor image (lane enables, PLL, timing). */
	xcam_ana_apply(cam, port);

	/*
	 * The captured vendor image is a C-PHY stream (the main sensor uses
	 * three trios), so the per-port D-PHY lane control block is left
	 * untouched and the C-PHY block is enabled.  A plain D-PHY sensor
	 * will never be decoded in that state: apply the D-PHY sequence from
	 * SeninfDrvImp::hal_csirx_dphy_setting() and clear the C-PHY control
	 * block for the ports that need it.
	 */

	/* SENINF_TOP_CTRL: vendor running value 0x32100000. */
	xwr(cam->seninf_top, 0x0008, 0x32100000);

	/*
	 * SENINF TOP per-port PHY control (0x60 + 4*port):
	 *   bit0 = D-PHY enable, bit1 = C-PHY enable, bits[9:8] = C-PHY mode.
	 * The main sensor is C-PHY (vendor value 0x2); a D-PHY sensor must
	 * get 0x1 or its lanes are never decoded.
	 */
	xwr(cam->seninf_top, 0x0060 + 4 * port->csi_port,
	    (XCAM_DPHY_PORTS & BIT(port->csi_port)) ? 0x1 : 0x2);

	/* SENINF instance. */
	xwr(cam->seninf[inst], SENINF_CTRL, SENINF_CTRL_EN);
	xwr(cam->seninf[inst], 0x0210, 0x1);
	xwr(cam->seninf[inst], SENINF_CSI2_CTL, lane_code);
	/*
	 * D-PHY (port 2) does not use LNRD_TIMING at all: the vendor leaves
	 * 0xa08 zero and the settle lives in the analog 0x2000 block.
	 */
	if (!(XCAM_DPHY_PORTS & BIT(port->csi_port)))
		xwr(cam->seninf[inst], SENINF_CSI2_LNRD_TIMING,
		    0x0002 | (settle << 8));

	/* 0xa04 low byte: 0x36 for D-PHY (1/4 lanes), 0x37 for C-PHY (vendor). */
	v = xrd(cam->seninf[inst], 0x0a04) & ~0xffu;
	xwr(cam->seninf[inst], 0x0a04,
	    v | ((XCAM_DPHY_PORTS & BIT(port->csi_port)) ? 0x36 : 0x37));
	v = xrd(cam->seninf[inst], 0x0a10) & ~0xf00u;
	xwr(cam->seninf[inst], 0x0a10, v | 0x100);

	/* Per-lane timing; values measured from the vendor for 1, 3 and 4 lanes. */
	if (port->lanes <= 1 || (XCAM_DPHY_PORTS & BIT(port->csi_port))) {
		xwr(cam->seninf[inst], 0x0a60, 0x100);
		xwr(cam->seninf[inst], 0x0a64, 0x200);
		xwr(cam->seninf[inst], 0x0a68, 0x400);
		xwr(cam->seninf[inst], 0x0a6c, 0x800);
		xwr(cam->seninf[inst], 0x0ad4,
		    port->lanes <= 1 ? 0x00000001 : 0x0b54002b);
	} else {
		xwr(cam->seninf[inst], 0x0a60, 0x100);
		xwr(cam->seninf[inst], 0x0a64, 0x400);
		xwr(cam->seninf[inst], 0x0a68, 0);
		xwr(cam->seninf[inst], 0x0a6c, 0);
		xwr(cam->seninf[inst], 0x0ad4, 0x000f0101);
	}
	for (v = 0; v < ARRAY_SIZE(xcam_seninf_csi2_table); v++)
		xwr(cam->seninf[inst], xcam_seninf_csi2_table[v][0],
		    xcam_seninf_csi2_table[v][1]);
	/*
	 * CSI-2 clock enable: 0xae0 = 0x20000 while the vendor streams
	 * (0 when idle).  Without it the receiver never clocks, which is
	 * why SENINF+0xadc and the PHY PLL status stayed at zero.
	 */
	v = xrd(cam->seninf[inst], 0x0ae0);
	xwr(cam->seninf[inst], 0x0ae0, v | 0x20000);
	/*
	 * 0x0d00 bit 0 gates the mux output: with it cleared the CAMSV TG
	 * does not even see a VS, with it set the frame timing flows (the
	 * vendor dump reads 0 only because it was taken after stop).
	 */
	xwr(cam->seninf[inst], 0x0d00, XCAM_SENINF_D00);
	xwr(cam->seninf[inst], 0x0d04,
	    port->csi_port == 2 ? 0x001f0200 : 0x001f0208);

	/* TOP: mux <inst> is fed by SENINF instance <inst>. */
	xcam_field_wr(cam->seninf_top,
		      inst < 4 ? SENINF_TOP_MUX_CTRL0 : SENINF_TOP_MUX_CTRL1,
		      xcam_nib_mask(inst), xcam_nib_val(inst, inst));

	/*
	 * CAM_MUX block: start from the vendor's idle defaults so leftovers
	 * from earlier experiments (every output pointing at one SENINF)
	 * cannot confuse the routing, then route only XCAM_CAM_MUX_OUT.
	 */
	xwr(cam->seninf_top, 0x0400, 0x03020100);
	xwr(cam->seninf_top, 0x0404, 0x07060504);
	xwr(cam->seninf_top, 0x0408, 0x0b0a0908);
	xwr(cam->seninf_top, 0x040c, 0x0f0e0d0c);
	for (v = 0; v < 16; v++)
		xwr(cam->seninf_top, 0x0420 + 4 * v, 0);

	xcam_field_wr(cam->seninf_top, SENINF_CAM_MUX_CTRL(XCAM_CAM_MUX_OUT),
		      xcam_nib_mask(XCAM_CAM_MUX_OUT),
		      xcam_nib_val(XCAM_CAM_MUX_OUT, inst));
	xwr(cam->seninf_top, 0x0420 + 4 * XCAM_CAM_MUX_OUT, 0);

	/* Output checker: vendor mode 2 with the sensor geometry. */
	xwr(cam->seninf_top, SENINF_CAM_MUX_CHK_CTL0(XCAM_CAM_MUX_OUT),
	    0x00000002);
	xwr(cam->seninf_top, SENINF_CAM_MUX_CHK_CTL1(XCAM_CAM_MUX_OUT),
	    (port->height << 16) | port->width);
	xwr(cam->seninf_top, SENINF_CAM_MUX_CHK_RES(XCAM_CAM_MUX_OUT),
	    (port->height << 16) | port->width);
	xwr(cam->seninf_top, 0x0410, 0xe000 | BIT(XCAM_CAM_MUX_OUT));

	dev_dbg(cam->dev,
		"csi%u: inst=%u lanes=%u ana0=%#x csi2=%#x topmux=%#x\n",
		port->csi_port, inst, port->lanes, xrd(g, 0x00),
		xrd(cam->seninf[inst], SENINF_CSI2_CTL),
		xrd(cam->seninf_top, SENINF_TOP_MUX_CTRL0));
	return 0;
}

void xcam_hw_port_disable(struct xcam_dev *cam, struct xcam_port *port)
{
	void __iomem *g = xcam_ana(cam, port);
	unsigned int inst = port->seninf_id;

	xwr(cam->seninf[inst], SENINF_CSI2_CTL, 0);
	xwr(cam->seninf[inst], SENINF_CTRL, 0);
	xwr(cam->seninf[inst], 0x0210, 0);
	xwr(g, 0x0000, 0x00170010);
	xwr(g, 0x1000, 0x00170010);
}

/* ------------------------------------------------------------------------- */
/* CAMSV                                                                     */
/* ------------------------------------------------------------------------- */

#define CAMSV_IMGO_SIZE		0x1a8
#define CAMSV_IMGO_DIM		0x1ac

void xcam_hw_camsv_config(struct xcam_dev *cam, struct xcam_port *port,
			  dma_addr_t daddr, u32 stride, u32 height)
{
	void __iomem *sv = cam->camsv;
	unsigned int i;

	/*
	 * Vendor ISP_Reset() for CAMSV: trigger the IMGO soft reset, wait
	 * until the hardware reports it done (SW_CTL bits 0 and 1 set),
	 * then pulse SW_RST and drop the trigger.
	 */
	xwr(sv, 0x0020, 0x00000000);
	xwr(sv, 0x0020, 0x00000001);
	for (i = 0; i < 10000; i++) {
		if (xrd(sv, 0x0020) & 0x00000002)
			break;
		udelay(10);
	}
	xwr(sv, 0x0020, 0x00000004);
	xwr(sv, 0x0a00, 0x00000100);	/* FBC_RESET pulse */
	xwr(sv, 0x0020, 0x00000000);
	dev_dbg(cam->dev, "camsv reset: sw_ctl=%#x rst=%#x\n",
		xrd(sv, 0x0020), xrd(sv, 0x0400));

	xwr(sv, CAMSV_MODULE_EN, XCAM_CAMSV_MODULE_EN);
	xwr(sv, CAMSV_INT_EN, XCAM_CAMSV_INT_EN);
	xwr(sv, CAMSV_INT_STATUS, 0xffffffff);

	xwr(sv, CAMSV_TG_SEN_MODE, XCAM_CAMSV_TG_SEN_MODE);
	xwr(sv, CAMSV_TG_SEN_GRAB_PXL,
	    FIELD_PREP(CAMSV_TG_SEN_GRAB_PXL_E, port->width));
	xwr(sv, CAMSV_TG_SEN_GRAB_LIN,
	    FIELD_PREP(CAMSV_TG_SEN_GRAB_LIN_E, height));

	dev_dbg(cam->dev, "camsv: DT IOMMU iova=%pad\n", &daddr);
	xwr(sv, CAMSV_IMGO_BASE_ADDR, (u32)daddr);
	xwr(sv, CAMSV_IMGO_SIZE, stride * height);
	xwr(sv, CAMSV_IMGO_DIM, (port->width << 16) | height);

	/*
	 * Vendor CAMSV start-up registers (captured live from a working
	 * stream).  The real IMGO geometry lives at 0x42c/0x430/0x434/0x438;
	 * 0x1a8/0x1ac are read-only status.
	 */
	xwr(sv, 0x0014, 0x00000001);
	xwr(sv, 0x0030, 0x00008005);
	xwr(sv, 0x004c, 0x00000049);
	xwr(sv, 0x0194, 0x00000019);
	xwr(sv, 0x02d0, XCAM_CAMSV_REG2D0);
	xwr(sv, 0x0418, XCAM_CAMSV_DMA_CFG);
	xwr(sv, 0x003c, 0);
	xwr(sv, 0x0058, 0);
	xwr(sv, 0x005c, 0);
	xwr(sv, 0x042c, 0x00800080);
	xwr(sv, 0x0430, stride - 1);
	xwr(sv, 0x0434, height - 1);
	xwr(sv, 0x0438, 0x08070000 | stride);
	xwr(sv, 0x043c, 0x80000080);
	xwr(sv, 0x0440, 0x00400030);
	xwr(sv, 0x0444, 0x00200010);
	xwr(sv, 0x0738, 0);
	xwr(sv, 0x0800, XCAM_CAMSV_FH_EN);
	xwr(sv, 0x0804, (u32)daddr);

	/* Frame buffer counter: enabled, the vendor keeps it at 0x8c00. */
	xwr(sv, CAMSV_FBC_IMGO_CTL1, XCAM_CAMSV_FBC1);
	xwr(sv, CAMSV_FBC_IMGO_CTL2, 0x00010c0d);

	dev_dbg(cam->dev, "camsv: base=%#x size=%u dim=%#x\n", (u32)daddr,
		stride * height, (port->width << 16) | height);
}

void xcam_hw_camsv_set_addr(struct xcam_dev *cam, dma_addr_t daddr)
{
	xwr(cam->camsv, CAMSV_IMGO_BASE_ADDR, (u32)daddr);
}

void xcam_hw_camsv_fbc_reset(struct xcam_dev *cam)
{
	/* Nothing to do: the counter runs freely on this configuration. */
}

void xcam_hw_camsv_start(struct xcam_dev *cam)
{
	u32 v;

	xwr(cam->camsv, 0x002c, XCAM_CAMSV_RCNT_INC);	/* FBC RCNT_INC */
	v = xrd(cam->camsv, CAMSV_MODULE_EN);
	xwr(cam->camsv, CAMSV_MODULE_EN, v & ~BIT(30));
	xwr(cam->camsv, CAMSV_MODULE_EN, v | BIT(30));
	v = xrd(cam->camsv, 0x0144);
	xwr(cam->camsv, 0x0144, v | BIT(8));
	xwr(cam->camsv, 0x0144, v & ~BIT(8));
	xwr(cam->camsv, CAMSV_FBC_IMGO_CTL1, XCAM_CAMSV_FBC1 | BIT(9));
	xwr(cam->camsv, CAMSV_FBC_IMGO_CTL1, XCAM_CAMSV_FBC1);

	xset(cam->camsv, CAMSV_TG_VF_CON, CAMSV_TG_VF_CON_VFDATA_EN);
}

void xcam_hw_camsv_stop(struct xcam_dev *cam)
{
	xclr(cam->camsv, CAMSV_TG_VF_CON, CAMSV_TG_VF_CON_VFDATA_EN);
	xwr(cam->camsv, CAMSV_INT_EN, 0);
	xwr(cam->camsv, CAMSV_INT_STATUS, 0xffffffff);
}

/* ------------------------------------------------------------------------- */
/* diagnostics                                                               */
/* ------------------------------------------------------------------------- */

void xcam_hw_dump_error(struct xcam_dev *cam)
{
	void __iomem *sv = cam->camsv;
	u32 v[16];
	int i;

	/* Safe ranges only: CAMSV and LARB13 are in the CAM domain. */
	dev_err(cam->dev,
		"IMGO err ctx: module=%#x int_en=%#x int_st=%#x vf=%#x tg_mode=%#x\n",
		xrd(sv, 0x0010), xrd(sv, 0x0018), xrd(sv, 0x001c),
		xrd(sv, 0x0134), xrd(sv, 0x0130));
	dev_err(cam->dev,
		"IMGO err ctx: st0=%#x st1=%#x 400=%#x 404=%#x 408=%#x 40c=%#x\n",
		xrd(sv, 0x0000), xrd(sv, 0x0004), xrd(sv, 0x0400),
		xrd(sv, 0x0404), xrd(sv, 0x0408), xrd(sv, 0x040c));
	dev_err(cam->dev,
		"IMGO err ctx: base=%#x fh=%#x/%#x size=%#x dim=%#x xs=%#x ys=%#x str=%#x\n",
		xrd(sv, 0x0420), xrd(sv, 0x0800), xrd(sv, 0x0804),
		xrd(sv, 0x01a8), xrd(sv, 0x01ac), xrd(sv, 0x0430),
		xrd(sv, 0x0434), xrd(sv, 0x0438));
	dev_err(cam->dev,
		"IMGO err ctx: 418=%#x 42c=%#x 43c=%#x 440=%#x 444=%#x 144=%#x 2d0=%#x\n",
		xrd(sv, 0x0418), xrd(sv, 0x042c), xrd(sv, 0x043c),
		xrd(sv, 0x0440), xrd(sv, 0x0444), xrd(sv, 0x0144),
		xrd(sv, 0x02d0));
	dev_err(cam->dev, "IMGO err ctx: fbc1=%#x fbc2=%#x\n",
		xrd(sv, 0x0a00), xrd(sv, 0x0a04));

	for (i = 0; i < 16; i++)
		v[i] = xrd(sv, 0x0410 + 4 * i);
	dev_err(cam->dev,
		"IMGO err 410..44c: %#x %#x %#x %#x %#x %#x %#x %#x %#x %#x %#x %#x %#x %#x %#x %#x\n",
		v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7],
		v[8], v[9], v[10], v[11], v[12], v[13], v[14], v[15]);
	dev_err(cam->dev, "TG frmsize: 138=%#x 13c=%#x 110=%#x 144=%#x 130=%#x\n",
		xrd(sv, 0x0138), xrd(sv, 0x013c), xrd(sv, 0x0110),
		xrd(sv, 0x0144), xrd(sv, 0x0130));
	/* IMGO/UFO error-status block (ISP7 layout, MT6789 offsets unknown). */
	for (i = 0; i < 24; i++)
		v[i & 15] = xrd(sv, 0x0700 + 4 * i);
	dev_err(cam->dev,
		"IMGO err 700..75c: %#x %#x %#x %#x %#x %#x %#x %#x %#x %#x %#x %#x %#x %#x %#x %#x\n",
		v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7],
		v[8], v[9], v[10], v[11], v[12], v[13], v[14], v[15]);
	dev_err(cam->dev,
		"IMGO err 760..77c: %#x %#x %#x %#x %#x %#x %#x %#x\n",
		xrd(sv, 0x0760), xrd(sv, 0x0764), xrd(sv, 0x0768),
		xrd(sv, 0x076c), xrd(sv, 0x0770), xrd(sv, 0x0774),
		xrd(sv, 0x0778), xrd(sv, 0x077c));

	if (cam->larb13)
		dev_err(cam->dev,
			"LARB13 stat=%#x irqen=%#x irq=%#x bus=%#x fifo=%#x reqdet=%#x\n",
			xrd(cam->larb13, 0x000), xrd(cam->larb13, 0x004),
			xrd(cam->larb13, 0x008), xrd(cam->larb13, 0x0b4),
			xrd(cam->larb13, 0x0b0), xrd(cam->larb13, 0x0c4));
	if (cam->smicam0)
		dev_err(cam->dev,
			"SMICAM0 stat=%#x irq=%#x l1len=%#x bustat=%#x\n",
			xrd(cam->smicam0, 0x000), xrd(cam->smicam0, 0x008),
			xrd(cam->smicam0, 0x100), xrd(cam->smicam0, 0x0b4));
	if (cam->smicam1)
		dev_err(cam->dev,
			"SMICAM1 stat=%#x irq=%#x l1len=%#x bustat=%#x\n",
			xrd(cam->smicam1, 0x000), xrd(cam->smicam1, 0x008),
			xrd(cam->smicam1, 0x100), xrd(cam->smicam1, 0x0b4));
	if (cam->larb13)
		dev_err(cam->dev,
			"LARB13: p0=%#x p1=%#x p2=%#x p3=%#x p4=%#x p5=%#x p6=%#x p7=%#x p8=%#x p9=%#x p10=%#x p11=%#x irq=%#x\n",
			xrd(cam->larb13, 0x380), xrd(cam->larb13, 0x384),
			xrd(cam->larb13, 0x388), xrd(cam->larb13, 0x38c),
			xrd(cam->larb13, 0x390), xrd(cam->larb13, 0x394),
			xrd(cam->larb13, 0x398), xrd(cam->larb13, 0x39c),
			xrd(cam->larb13, 0x3a0), xrd(cam->larb13, 0x3a4),
			xrd(cam->larb13, 0x3a8), xrd(cam->larb13, 0x3ac),
			xrd(cam->larb13, 0x008));

}

void xcam_dump_regs(struct xcam_dev *cam, const char *tag)
{
	unsigned int i;

	dev_dbg(cam->dev, "--- %s: seninf top ---\n", tag);
	dev_dbg(cam->dev, " top_ctrl=%#x mux0=%#x mux1=%#x\n",
		xrd(cam->seninf_top, SENINF_TOP_CTRL),
		xrd(cam->seninf_top, SENINF_TOP_MUX_CTRL0),
		xrd(cam->seninf_top, SENINF_TOP_MUX_CTRL1));
	dev_dbg(cam->dev, " cam_mux=%#x %#x %#x\n",
		xrd(cam->seninf_top, SENINF_CAM_MUX_CTRL(0)),
		xrd(cam->seninf_top, SENINF_CAM_MUX_CTRL(4)),
		xrd(cam->seninf_top, SENINF_CAM_MUX_CTRL(8)));

	for (i = 0; i < XCAM_MAX_SENINF; i++) {
		void __iomem *si = cam->seninf[i];

		dev_dbg(cam->dev,
			" seninf%u ctrl=%#x csi2=%#x pkt=%#x irq=%#x mux=%#x\n",
			i, xrd(si, SENINF_CTRL), xrd(si, SENINF_CSI2_CTL),
			xrd(si, 0x0adc), xrd(si, 0x0ac8),
			xrd(si, SENINF_MUX_CTRL));
	}

	dev_dbg(cam->dev, "--- %s: camsv ---\n", tag);
	dev_dbg(cam->dev, " module_en=%#x int_en=%#x int_st=%#x vf_con=%#x\n",
		xrd(cam->camsv, CAMSV_MODULE_EN),
		xrd(cam->camsv, CAMSV_INT_EN),
		xrd(cam->camsv, CAMSV_INT_STATUS),
		xrd(cam->camsv, CAMSV_TG_VF_CON));
	dev_dbg(cam->dev, " grab=%#x/%#x base=%#x size=%#x dim=%#x\n",
		xrd(cam->camsv, CAMSV_TG_SEN_GRAB_PXL),
		xrd(cam->camsv, CAMSV_TG_SEN_GRAB_LIN),
		xrd(cam->camsv, CAMSV_IMGO_BASE_ADDR),
		xrd(cam->camsv, CAMSV_IMGO_SIZE),
		xrd(cam->camsv, CAMSV_IMGO_DIM));
}
