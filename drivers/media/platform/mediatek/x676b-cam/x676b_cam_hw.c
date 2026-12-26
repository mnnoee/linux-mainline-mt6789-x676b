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
#include <linux/io-pgtable.h>
#include <linux/iommu.h>
#include <linux/kernel.h>

#include "x676b_cam.h"
#include "x676b_cam_regs.h"

/* ------------------------------------------------------------------------- */
/* knobs for on-target experiments                                           */
/* ------------------------------------------------------------------------- */
static unsigned int phy_port_base;
module_param(phy_port_base, uint, 0644);
MODULE_PARM_DESC(phy_port_base, "MIPI RX PHY port 0 register offset");

static unsigned int phy_port_stride = 0x4000;
module_param(phy_port_stride, uint, 0644);
MODULE_PARM_DESC(phy_port_stride, "MIPI RX PHY per-port register stride");

static unsigned int ana_2000_ovr, ana_2004_ovr, ana_1000_ovr, ana_1004_ovr;
module_param(ana_2000_ovr, uint, 0644);
module_param(ana_2004_ovr, uint, 0644);
module_param(ana_1000_ovr, uint, 0644);
module_param(ana_1004_ovr, uint, 0644);
MODULE_PARM_DESC(ana_2000_ovr, "override ANA+0x2000 (D-PHY lane control)");
MODULE_PARM_DESC(ana_2004_ovr, "override ANA+0x2004 (D-PHY lane timing)");
MODULE_PARM_DESC(ana_1000_ovr, "override ANA+0x1000 (D-PHY second sub-block)");
MODULE_PARM_DESC(ana_1004_ovr, "override ANA+0x1004 (D-PHY second sub-block)");

static unsigned int xcam_dphy_ports = 0x5;
module_param(xcam_dphy_ports, uint, 0644);
MODULE_PARM_DESC(xcam_dphy_ports,
		 "bitmap of CSI ports that use D-PHY (default: ports 0 and 2)");

static unsigned int camsv_id = 2;
module_param(camsv_id, uint, 0644);
MODULE_PARM_DESC(camsv_id, "CAMSV instance fed by cam_mux_out (0..3)");

static unsigned int cam_mux_out = 5;
module_param(cam_mux_out, uint, 0644);
MODULE_PARM_DESC(cam_mux_out, "CAM_MUX output fed by the CSI port (0..15; 5 = CAMSV2)");

static unsigned int cam_clk_hz;
module_param(cam_clk_hz, uint, 0644);
MODULE_PARM_DESC(cam_clk_hz, "set the CAM/CAMSV clock rate (vendor: 286 MHz; 0 = leave the boot default)");

static unsigned int seninf_d00 = 1;
module_param(seninf_d00, uint, 0644);
MODULE_PARM_DESC(seninf_d00, "SENINF+0x0d00 value (1 = mux output gate on; vendor dump reads 0)");

static unsigned int seninf_camsv_style;
module_param(seninf_camsv_style, uint, 0644);
MODULE_PARM_DESC(seninf_camsv_style,
		 "use the vendor CAMSV-path SENINF mux config (2 FIFO entries, 0xad4=0xf0101) instead of the macro/ISP one");

static unsigned int seninf_pass_dt;
module_param(seninf_pass_dt, uint, 0644);
MODULE_PARM_DESC(seninf_pass_dt,
		 "leave SENINF CSI2 0xa20/0xa28 at zero (vendor macro/ISP path) instead of the 0x2b VC/DT table");

static unsigned int cam_mux_chk = 1;
module_param(cam_mux_chk, uint, 0644);
MODULE_PARM_DESC(cam_mux_chk, "program the CAM_MUX output size checker (vendor top dump shows it disabled)");

static unsigned int cam_mux_opt;
module_param(cam_mux_opt, uint, 0644);
MODULE_PARM_DESC(cam_mux_opt, "CAM_MUX VC/DT option value (0 = pass-through)");

static unsigned int camsv_dma_cfg = 0x61000000;
module_param(camsv_dma_cfg, uint, 0644);
MODULE_PARM_DESC(camsv_dma_cfg, "CAMSV+0x418 value (vendor running: 0x61000000)");

static unsigned int camsv_seq;
module_param(camsv_seq, uint, 0644);
MODULE_PARM_DESC(camsv_seq, "CAMSV frame sequence number written to 0x3c");

static unsigned int camsv_rcnt_inc = 1;
module_param(camsv_rcnt_inc, uint, 0644);
MODULE_PARM_DESC(camsv_rcnt_inc, "value written to the FBC RCNT increment register (0 = skip)");

static unsigned int tg_path_extra;
module_param(tg_path_extra, uint, 0644);
MODULE_PARM_DESC(tg_path_extra, "extra bits to OR into CAMSV 0x144 (TG path cfg)");

static unsigned int imgo_workaround;
module_param(imgo_workaround, uint, 0644);
MODULE_PARM_DESC(imgo_workaround,
		 "apply the vendor IMGO-error workaround: TG_FULL_SEL (0x144 bit15) and CMOS_RDY_SEL (0x130 bit14)");

static unsigned int fh_on_sof;
module_param(fh_on_sof, uint, 0644);
MODULE_PARM_DESC(fh_on_sof, "rewrite the FH base/control on every SOF (per-frame CQ update)");

static unsigned int db_on_sof;
module_param(db_on_sof, uint, 0644);
MODULE_PARM_DESC(db_on_sof, "toggle MODULE_EN.DB_EN on every SOF (per-frame double-buffer load)");

static unsigned int rcnt_on_sof;
module_param(rcnt_on_sof, uint, 0644);
MODULE_PARM_DESC(rcnt_on_sof, "increment the FBC read counter (0x2c) on every SOF interrupt");

static unsigned int camsv_grab_s;
module_param(camsv_grab_s, uint, 0644);
MODULE_PARM_DESC(camsv_grab_s, "TG_SEN_GRAB_LIN start line (skip leading dummy lines)");

static int camsv_xsize_add = -1;
module_param(camsv_xsize_add, int, 0644);
MODULE_PARM_DESC(camsv_xsize_add, "0x430 = packed stride + this (default -1)");

static int camsv_stride_add;
module_param(camsv_stride_add, int, 0644);
MODULE_PARM_DESC(camsv_stride_add, "0x438 low field = packed stride + this (default 0)");

static unsigned int camsv_height;
module_param(camsv_height, uint, 0644);
MODULE_PARM_DESC(camsv_height, "override the CAMSV TG line count (0 = use the v4l2 height)");

static unsigned int camsv_start_first = 1;
module_param(camsv_start_first, uint, 0644);
MODULE_PARM_DESC(camsv_start_first,
		 "enable the CAMSV TG/DMA before starting the sensor, so the first frame is not entered mid-line");

static unsigned int camsv_db_toggle = 1;
module_param(camsv_db_toggle, uint, 0644);
MODULE_PARM_DESC(camsv_db_toggle, "toggle DB_EN before enabling VF");

static unsigned int test_buf_mb;
module_param(test_buf_mb, uint, 0644);
MODULE_PARM_DESC(test_buf_mb,
		 "use a dma_alloc_coherent buffer of this many MiB for IMGO instead of the vb2 buffer");

static unsigned int camsv_reg2d0 = 0x000e0010;
module_param(camsv_reg2d0, uint, 0644);
MODULE_PARM_DESC(camsv_reg2d0, "CAMSV+0x2d0 (vendor 2000-wide stream: 0xe0010, idle default: 0xc0010)");

static unsigned int camsv_dma_special;
module_param(camsv_dma_special, uint, 0644);
MODULE_PARM_DESC(camsv_dma_special, "CAMSV+0x738 (DMA_SPECIAL_EN, FH_EN is bit4)");

static unsigned int camsv_fh_en = 0x00000001;
module_param(camsv_fh_en, uint, 0644);
MODULE_PARM_DESC(camsv_fh_en, "CAMSV+0x800 (frame-header DMA control; vendor running value 1)");

static unsigned int camsv_fh_sep;
module_param(camsv_fh_sep, uint, 0644);
MODULE_PARM_DESC(camsv_fh_sep, "give the frame-header DMA its own 4 KiB buffer (vendor does this)");

static unsigned int camsv_fbc1 = 0x00008c00;
module_param(camsv_fbc1, uint, 0644);
MODULE_PARM_DESC(camsv_fbc1, "CAMSV+0xa00 (FBC_IMGO_CTL1; vendor running value 0x8c00)");

static unsigned int larb13_bank = 2;
module_param(larb13_bank, uint, 0644);
MODULE_PARM_DESC(larb13_bank, "IOMMU bank selected for the CAMSV LARB13 ports (vendor: 2)");

static unsigned int larb13_phys;
module_param(larb13_phys, uint, 0644);
MODULE_PARM_DESC(larb13_phys,
		 "LARB13 NON_SEC_CON value for the CAMSV bank-2 ports when use_iommu=0");

static unsigned int use_iommu;
module_param(use_iommu, uint, 0644);
MODULE_PARM_DESC(use_iommu, "route the CAMSV DMA through disp_iommu bank2 (identity mapping)");
MODULE_PARM_DESC(cam_mux_out, "CAM_MUX output index feeding our CAMSV");

/* Vendor CAMSV values, measured while 2000x1500 was being captured. */
static unsigned int camsv_module_en = 0x40000015;
module_param(camsv_module_en, uint, 0644);
MODULE_PARM_DESC(camsv_module_en, "CAMSV MODULE_EN value");

static unsigned int camsv_int_en = 0x00011871;
module_param(camsv_int_en, uint, 0644);
MODULE_PARM_DESC(camsv_int_en, "CAMSV INT_EN value");

static unsigned int camsv_tg_sen_mode = 0x00012001;
module_param(camsv_tg_sen_mode, uint, 0644);
MODULE_PARM_DESC(camsv_tg_sen_mode, "CAMSV TG_SEN_MODE value");

static unsigned int camsv_irq_en = 1;
module_param(camsv_irq_en, uint, 0644);
MODULE_PARM_DESC(camsv_irq_en, "enable CAMSV frame interrupts");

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
	return cam->mipi_rx + phy_port_base +
	       phy_port_stride * port->csi_port;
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
	if (cam->has_dt_iommu && !cam->use_dt_iommu)
		return dev_err_probe(cam->dev, -ENODEV,
				     "iommus present but no IOMMU domain\n");

	if (cam_clk_hz) {
		unsigned int i;

		for (i = 0; i < cam->num_clks; i++) {
			struct clk *c = cam->clks[i].clk;

			if (!c)
				continue;
			if (!strcmp(cam->clks[i].id, "cam") ||
			    !strcmp(cam->clks[i].id, "camsv1") ||
			    !strcmp(cam->clks[i].id, "camsv2") ||
			    !strcmp(cam->clks[i].id, "camsv3"))
				clk_set_rate(c, cam_clk_hz);
		}
	}
	ret = clk_bulk_prepare_enable(cam->num_clks, cam->clks);
	if (ret)
		return ret;

	/*
	 * LARB13 (CAMSV/MRAW).  With DT iommus the device is attached to
	 * 14016000.iommu (region 0 / bank 0) and CAMSV2 is LARB13 port 6,
	 * so its NON_SEC_CON must be 0x1 (F_MMU_EN, BANK_SEL=0).  All other
	 * camera ports are unused by this capture path and are routed to
	 * physical addressing (0).  Without DT iommus keep the legacy
	 * manual/identity path (use_iommu / physical bypass).
	 */
	if (cam->larb13) {
		/*
		 * The vendor programs larb13 ports 0,1,2,6,7,8 with
		 * NON_SEC_CON = 0xaa01: MMU_EN plus BANK_SEL=2, while the
		 * other camera ports use bank 0.
		 */
		static const u8 bank2[12] = { 1, 1, 1, 0, 0, 0, 1, 1, 1, 0, 0, 0 };
		unsigned int i;

		/*
		 * OSTDL (outstanding-limit) per port and the QoS misc registers
		 * are left at 0x3f3f by the bootloader for every port.  The
		 * vendor running state uses much smaller per-port limits; port
		 * 6 (CAMSV2) is 0x303 there.  Values below are the live vendor
		 * dump (temp/camera/android/dumps/preview/larb13.txt).
		 */
		static const u16 larb13_ostdl[12] = {
			0x0202, 0x0c0c, 0x0c0c, 0x0101, 0x0101, 0x0101,
			0x0303, 0x0606, 0x0606, 0x1212, 0x0606, 0x0101,
		};

		for (i = 0; i < 12; i++) {
			u32 val;

			xwr(cam->larb13, 0x200 + 4 * i, larb13_ostdl[i]);
			if (cam->use_dt_iommu)
				val = (i == 6) ? 0x1 : 0x0;
			else
				val = bank2[i] ? (use_iommu ?
					(0x1 | (larb13_bank << 8) |
					 (larb13_bank << 10) |
					 (larb13_bank << 12) |
					 (larb13_bank << 14)) :
					larb13_phys) : 0;
			xwr(cam->larb13, 0x380 + 4 * i, val);
		}
		xwr(cam->larb13, 0x060, 0x00000fff);
		xwr(cam->larb13, 0x024, 0x00370256);
		xwr(cam->larb13, 0x040, 0x00000001);
		/*
		 * CAMSV2 is LARB13 port 6 (DT: iommus = <&iommu 0x201a6>).
		 * Log the read-back so we can verify NON_SEC_CON is 0x1 when
		 * the DT IOMMU domain is active.
		 */
		dev_info(cam->dev,
			 "larb13 port6=%#x (want %#x) port0=%#x%s\n",
			 xrd(cam->larb13, 0x398),
			 cam->use_dt_iommu ? 0x1 :
				(use_iommu ? (0x1 | (larb13_bank << 8)) : larb13_phys),
			 xrd(cam->larb13, 0x380),
			 cam->use_dt_iommu ? " (dt-iommu bank0)" : "");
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
	bool dphy = xcam_dphy_ports & BIT(port->csi_port);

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
		if (ana_1000_ovr)
			xwr(g, 0x1000, ana_1000_ovr);
		if (ana_1004_ovr)
			xwr(g, 0x1004, ana_1004_ovr);
		if (ana_2000_ovr)
			xwr(g, 0x2000, ana_2000_ovr);
		if (ana_2004_ovr)
			xwr(g, 0x2004, ana_2004_ovr);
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
	    (xcam_dphy_ports & BIT(port->csi_port)) ? 0x1 : 0x2);

	/* SENINF instance. */
	xwr(cam->seninf[inst], SENINF_CTRL, SENINF_CTRL_EN);
	xwr(cam->seninf[inst], 0x0210, 0x1);
	xwr(cam->seninf[inst], SENINF_CSI2_CTL, lane_code);
	/*
	 * D-PHY (port 2) does not use LNRD_TIMING at all: the vendor leaves
	 * 0xa08 zero and the settle lives in the analog 0x2000 block.
	 */
	if (!(xcam_dphy_ports & BIT(port->csi_port)))
		xwr(cam->seninf[inst], SENINF_CSI2_LNRD_TIMING,
		    0x0002 | (settle << 8));

	/* 0xa04 low byte: 0x36 for D-PHY (1/4 lanes), 0x37 for C-PHY (vendor). */
	v = xrd(cam->seninf[inst], 0x0a04) & ~0xffu;
	xwr(cam->seninf[inst], 0x0a04,
	    v | ((xcam_dphy_ports & BIT(port->csi_port)) ? 0x36 : 0x37));
	v = xrd(cam->seninf[inst], 0x0a10) & ~0xf00u;
	xwr(cam->seninf[inst], 0x0a10, v | 0x100);

	/* Per-lane timing; values measured from the vendor for 1, 3 and 4 lanes. */
	if (seninf_camsv_style) {
		xwr(cam->seninf[inst], 0x0a60, 0x100);
		xwr(cam->seninf[inst], 0x0a64, 0x400);
		xwr(cam->seninf[inst], 0x0a68, 0);
		xwr(cam->seninf[inst], 0x0a6c, 0);
		xwr(cam->seninf[inst], 0x0ad4, 0x000f0101);
	} else if (port->lanes <= 1 || (xcam_dphy_ports & BIT(port->csi_port))) {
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
	if (seninf_pass_dt) {
		xwr(cam->seninf[inst], 0x0a20, 0);
		xwr(cam->seninf[inst], 0x0a28, 0);
	}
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
	xwr(cam->seninf[inst], 0x0d00, seninf_d00);
	xwr(cam->seninf[inst], 0x0d04,
	    port->csi_port == 2 ? 0x001f0200 : 0x001f0208);

	/* TOP: mux <inst> is fed by SENINF instance <inst>. */
	xcam_field_wr(cam->seninf_top,
		      inst < 4 ? SENINF_TOP_MUX_CTRL0 : SENINF_TOP_MUX_CTRL1,
		      xcam_nib_mask(inst), xcam_nib_val(inst, inst));

	/*
	 * CAM_MUX block: start from the vendor's idle defaults so leftovers
	 * from earlier experiments (every output pointing at one SENINF)
	 * cannot confuse the routing, then route only cam_mux_out.
	 */
	xwr(cam->seninf_top, 0x0400, 0x03020100);
	xwr(cam->seninf_top, 0x0404, 0x07060504);
	xwr(cam->seninf_top, 0x0408, 0x0b0a0908);
	xwr(cam->seninf_top, 0x040c, 0x0f0e0d0c);
	for (v = 0; v < 16; v++)
		xwr(cam->seninf_top, 0x0420 + 4 * v, 0);

	xcam_field_wr(cam->seninf_top, SENINF_CAM_MUX_CTRL(cam_mux_out),
		      xcam_nib_mask(cam_mux_out),
		      xcam_nib_val(cam_mux_out, inst));
	xwr(cam->seninf_top, 0x0420 + 4 * cam_mux_out, cam_mux_opt);

	/* Output checker: vendor mode 2 with the sensor geometry. */
	if (cam_mux_chk) {
		xwr(cam->seninf_top, SENINF_CAM_MUX_CHK_CTL0(cam_mux_out),
		    0x00000002);
		xwr(cam->seninf_top, SENINF_CAM_MUX_CHK_CTL1(cam_mux_out),
		    (port->height << 16) | port->width);
		xwr(cam->seninf_top, SENINF_CAM_MUX_CHK_RES(cam_mux_out),
		    (port->height << 16) | port->width);
	} else {
		xwr(cam->seninf_top, SENINF_CAM_MUX_CHK_CTL0(cam_mux_out), 0);
		xwr(cam->seninf_top, SENINF_CAM_MUX_CHK_CTL1(cam_mux_out), 0);
		xwr(cam->seninf_top, SENINF_CAM_MUX_CHK_RES(cam_mux_out), 0);
	}
	xwr(cam->seninf_top, 0x0410, 0xe000 | BIT(cam_mux_out));

	dev_info(cam->dev,
		 "csi%u: inst=%u lanes=%u ana0=%#x csi2=%#x topmux=%#x\\n",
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

/*
 * The vendor routes every camera CAMSV port through disp_iommu bank2
 * (LARB13 NON_SEC_CON = 0xaa01, bank select 2).  Mainline has no mt6789
 * IOMMU driver, so build the page table ourselves with the generic ARM
 * v7s allocator and program bank2's TTBR/control registers.  The buffer
 * is mapped identity so the DMA address stays the physical address.
 */
static int xcam_iommu_map(struct xcam_dev *cam, dma_addr_t daddr, size_t size)
{
	size_t off;
	int ret;

	if (!cam->iop)
		return -ENODEV;

	/*
	 * The disp_iommu block is clocked by the mmsys SMI_IOMMU gate
	 * (CLK_MM_SMI_IOMMU, bit 20).  This whole path is only entered with
	 * use_iommu=1, i.e. when the caller has decided that the DISP domain
	 * is powered; touching mmsys with the display domain off hangs the
	 * interconnect, so it must never happen unconditionally.
	 */
	if (cam->mmsys)
		xwr(cam->mmsys, 0x008, BIT(20));
	if (cam->iop_size) {
		struct iommu_iotlb_gather gather = { };

		for (off = 0; off < cam->iop_size; off += SZ_4K)
			cam->iop->unmap_pages(cam->iop, cam->iop_daddr + off,
					      SZ_4K, 1, &gather);
		cam->iop_size = 0;
	}
	for (off = 0; off < size; off += SZ_4K) {
		size_t mapped = 0;

		ret = cam->iop->map_pages(cam->iop, daddr + off, daddr + off,
					  SZ_4K, 1, IOMMU_READ | IOMMU_WRITE,
					  GFP_KERNEL, &mapped);
		if (ret || !mapped)
			return ret ? ret : -EINVAL;
	}
	cam->iop_daddr = daddr;
	cam->iop_size = size;

	{
		phys_addr_t pa = cam->iop->iova_to_phys(cam->iop, daddr);

		dev_info(cam->dev,
			 "iommu map: iova=%pad -> %pa (want %pa) ttbr=%#x\n",
			 &daddr, &pa, &daddr,
			 cam->iop_cfg.arm_v7s_cfg.ttbr);
	}

	/*
	 * The translation table base and the global control/TLB registers
	 * live in the main disp_iommu block (0x14016000); the "banks" only
	 * hold per-bank fault status/interrupt state.  Mirror what the
	 * vendor mtk_iommu driver does on attach: TTBR, ctrl, select both
	 * banks for invalidation, then invalidate all.
	 */
	xwr(cam->iommu, 0x000, cam->iop_cfg.arm_v7s_cfg.ttbr & 0xffffff80);
	xwr(cam->iommu, 0x110, 0x00001022);
	xwr(cam->iommu, 0x02c, 0x00000003);	/* F_INVLD_EN0|1 */
	wmb();
	xwr(cam->iommu, 0x020, 0x00000002);	/* F_ALL_INVLD */
	{
		int i;

		for (i = 0; i < 100; i++) {
			if (xrd(cam->iommu, 0x12c))
				break;
			udelay(10);
		}
		xwr(cam->iommu, 0x12c, 0);
	}
	/* bank2 fault reporting (optional, helps diagnostics) */
	xwr(cam->iommu2, 0x120, 0x00000063);
	xwr(cam->iommu2, 0x124, 0x00001fbf);
	udelay(20);
	return 0;
}

#define CAMSV_IMGO_SIZE		0x1a8
#define CAMSV_IMGO_DIM		0x1ac

void xcam_hw_camsv_config(struct xcam_dev *cam, struct xcam_port *port,
			  dma_addr_t daddr, u32 stride, u32 height)
{
	void __iomem *sv = cam->camsv;
	unsigned int i;

	if (camsv_height)
		height = camsv_height;

	/*
	 * Vendor ISP_Reset() for CAMSV: trigger the IMGO soft reset, wait
	 * until the hardware reports it done (SW_CTL bits 0 and 1 set),
	 * then pulse SW_RST and drop the trigger.  Without the wait the
	 * IMGO stays in reset (DMA_SOF_RSTSTAT bit 0 = 1) and the TG never
	 * leaves its idle state.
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
	dev_info(cam->dev, "camsv reset: sw_ctl=%#x rst=%#x\n",
		 xrd(sv, 0x0020), xrd(sv, 0x0400));

	xwr(sv, CAMSV_MODULE_EN, camsv_module_en);
	xwr(sv, CAMSV_INT_EN, camsv_irq_en ? camsv_int_en : 0);
	xwr(sv, CAMSV_INT_STATUS, 0xffffffff);

	xwr(sv, CAMSV_TG_SEN_MODE, camsv_tg_sen_mode);
	if (tg_path_extra)
		xset(sv, 0x0144, tg_path_extra);
	if (imgo_workaround) {
		xset(sv, 0x0144, BIT(15));	/* TG_FULL_SEL */
		xset(sv, 0x0130, BIT(14));	/* CMOS_RDY_SEL */
	}
	xwr(sv, CAMSV_TG_SEN_GRAB_PXL,
	    FIELD_PREP(CAMSV_TG_SEN_GRAB_PXL_E, port->width));
	xwr(sv, CAMSV_TG_SEN_GRAB_LIN,
	    FIELD_PREP(CAMSV_TG_SEN_GRAB_LIN_S, camsv_grab_s) |
	    FIELD_PREP(CAMSV_TG_SEN_GRAB_LIN_E, height));

	if (use_iommu && !cam->use_dt_iommu) {
		int mret = xcam_iommu_map(cam, daddr, PAGE_ALIGN(stride * height));

		if (mret)
			dev_warn(cam->dev, "iommu map failed: %d\n", mret);
	}

	if (test_buf_mb) {
		if (!cam->test_cpu) {
			cam->test_size = (size_t)test_buf_mb << 20;
			cam->test_cpu = dma_alloc_coherent(cam->dev,
							  cam->test_size,
							  &cam->test_dma,
							  GFP_KERNEL | GFP_DMA);
			if (cam->test_cpu) {
				memset(cam->test_cpu, 0, cam->test_size);
				dev_info(cam->dev, "test buffer %zu MiB at %pad\n",
					 cam->test_size, &cam->test_dma);
			}
			else
				dev_warn(cam->dev, "test buffer alloc failed\n");
		}
		if (cam->test_cpu) {
			daddr = cam->test_dma;
			stride = 3200;
			height = 1200;
		}
	}

	if (cam->use_dt_iommu)
		dev_info(cam->dev, "camsv: DT IOMMU iova=%pad\n", &daddr);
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
	/*
	 * 0x38/0x48 stay zero in the vendor's running state; writing them
	 * has no effect and was a misreading of an idle dump.
	 */
	xwr(sv, 0x004c, 0x00000049);
	xwr(sv, 0x0194, 0x00000019);
	xwr(sv, 0x02d0, camsv_reg2d0);
	xwr(sv, 0x0418, camsv_dma_cfg);
	xwr(sv, 0x003c, camsv_seq);
	/* The vendor running image has these cleared; the idle state does not. */
	xwr(sv, 0x0058, 0);
	xwr(sv, 0x005c, 0);
	xwr(sv, 0x042c, 0x00800080);
	/*
	 * Packed RAW10 geometry: the DMA line size is the packed byte count
	 * itself (stride = width*10/8 = 2000) minus one, the stride is the
	 * packed byte count (16-byte multiple), and YSIZE is height-1.
	 * The vendor's +3/+4 values belong to its unpacked/16-bit path.
	 */
	xwr(sv, 0x0430, stride + camsv_xsize_add);
	xwr(sv, 0x0434, height - 1);
	xwr(sv, 0x0438, 0x08070000 | (stride + camsv_stride_add));
	xwr(sv, 0x043c, 0x80000080);
	xwr(sv, 0x0440, 0x00400030);
	xwr(sv, 0x0444, 0x00200010);
	/*
	 * Frame-header (FH) DMA.  The vendor points it at a separate 4 KiB
	 * buffer and enables it (0x800 = 1, 0x804 = that buffer), while the
	 * earlier bring-up mirrored the IMGO base into 0x804.  Both modes
	 * stay available for the experiment.
	 */
	if (camsv_fh_sep) {
		if (!cam->fh_cpu) {
			cam->fh_cpu = dma_alloc_coherent(cam->dev, PAGE_SIZE,
							 &cam->fh_dma,
							 GFP_KERNEL | GFP_DMA32);
			if (!cam->fh_cpu)
				dev_warn(cam->dev, "FH buffer alloc failed\n");
			else
				dev_info(cam->dev, "FH buffer %pad\n",
					 &cam->fh_dma);
		}
	}
	xwr(sv, 0x0738, camsv_dma_special);
	xwr(sv, 0x0800, camsv_fh_en);
	xwr(sv, 0x0804, cam->fh_cpu ? (u32)cam->fh_dma : (u32)daddr);

	/* Frame buffer counter: enabled, the vendor keeps it at 0x8c00. */
	xwr(sv, CAMSV_FBC_IMGO_CTL1, camsv_fbc1);
	xwr(sv, CAMSV_FBC_IMGO_CTL2, 0x00010c0d);

	dev_info(cam->dev, "camsv: base=%#x size=%u dim=%#x\\n", (u32)daddr,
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

void xcam_hw_kick(struct xcam_dev *cam)
{
	u32 v;

	/* Re-arm the IMGO the same way the start path does. */
	if (camsv_rcnt_inc)
		xwr(cam->camsv, 0x002c, camsv_rcnt_inc);
	v = xrd(cam->camsv, CAMSV_MODULE_EN);
	xwr(cam->camsv, CAMSV_MODULE_EN, v & ~BIT(30));
	xwr(cam->camsv, CAMSV_MODULE_EN, v | BIT(30));
	dev_info(cam->dev, "kick: module=%#x fbc1=%#x fbc2=%#x\n",
		 xrd(cam->camsv, CAMSV_MODULE_EN),
		 xrd(cam->camsv, CAMSV_FBC_IMGO_CTL1),
		 xrd(cam->camsv, CAMSV_FBC_IMGO_CTL2));
}

void xcam_hw_testbuf_stats(struct xcam_dev *cam)
{
	u32 *p = cam->test_cpu;
	size_t pages, pg, last = 0;
	int used = 0;

	if (!p) {
		dev_info(cam->dev, "no test buffer\n");
		return;
	}
	pages = cam->test_size / 4096;
	for (pg = 0; pg < pages; pg++)
		if (p[pg * 1024]) {
			used++;
			last = pg;
		}
	dev_info(cam->dev,
		 "testbuf: pages %d/%zu last=%zu off=%zu first=%08x fbc2=%#x\n",
		 used, pages, last, last * 4096, p[0],
		 xrd(cam->camsv, CAMSV_FBC_IMGO_CTL2));
}

void xcam_hw_rcnt_sof(struct xcam_dev *cam)
{
	u32 v;

	if (rcnt_on_sof)
		xwr(cam->camsv, 0x002c, rcnt_on_sof);
	if (fh_on_sof && cam->fh_cpu) {
		xwr(cam->camsv, 0x0804, (u32)cam->fh_dma);
		xwr(cam->camsv, 0x0800, camsv_fh_en);
	}
	if (db_on_sof) {
		v = xrd(cam->camsv, CAMSV_MODULE_EN);
		xwr(cam->camsv, CAMSV_MODULE_EN, v & ~BIT(30));
		xwr(cam->camsv, CAMSV_MODULE_EN, v | BIT(30));
	}
}

bool xcam_hw_start_before_sensor(void)
{
	return !!camsv_start_first;
}

void xcam_hw_camsv_start(struct xcam_dev *cam)
{
	u32 v;

	/*
	 * The vendor HAL enqueues a buffer (IMG0 base + FBC read-count
	 * increment) and then toggles DB_EN, which is what triggers the DB
	 * load and lets the IMGO DMA leave its reset state.  Without the
	 * RCNT increment the FBC has no buffer credit and the DMA never
	 * writes; without the 0->1 transition of DB_EN the shadow registers
	 * are never loaded (DMA_SOF_RSTSTAT bit 0 stays set).
	 */
	if (camsv_rcnt_inc)
		xwr(cam->camsv, 0x002c, camsv_rcnt_inc);	/* FBC RCNT_INC */
	if (camsv_db_toggle) {
		v = xrd(cam->camsv, CAMSV_MODULE_EN);
		xwr(cam->camsv, CAMSV_MODULE_EN, v & ~BIT(30));
		xwr(cam->camsv, CAMSV_MODULE_EN, v | BIT(30));
		/* Vendor top_enable also toggles TG DB_LOAD_DIS and FBC_DB_EN. */
		v = xrd(cam->camsv, 0x0144);
		xwr(cam->camsv, 0x0144, v | BIT(8));
		xwr(cam->camsv, 0x0144, v & ~BIT(8));
		/*
		 * The vendor pulses FBC_DB_EN while DB_EN goes 0->1 and its
		 * running state reads 0x8c00 (bit 9 clear).  Leaving bit 9
		 * set made 0xa00 read 0x8e00, unlike the working dump.
		 */
		xwr(cam->camsv, CAMSV_FBC_IMGO_CTL1, camsv_fbc1 | BIT(9));
		xwr(cam->camsv, CAMSV_FBC_IMGO_CTL1, camsv_fbc1);
	}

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
	if (cam->fh_cpu) {
		u32 *p = cam->fh_cpu;
		int j, nz = 0;

		for (j = 0; j < 1024; j++)
			if (p[j])
				nz++;
		dev_err(cam->dev,
			"FH buf %pad: nz=%d %08x %08x %08x %08x\n",
			&cam->fh_dma, nz, p[0], p[1], p[2], p[3]);
	}
	if (cam->test_cpu) {
		u32 *p = cam->test_cpu;
		int j;

		dev_err(cam->dev,
			"test buf %pad: %08x %08x %08x %08x %08x %08x %08x %08x\n",
			&cam->test_dma, p[0], p[1], p[2], p[3],
			p[4], p[5], p[6], p[7]);
		for (j = 0; j < 8; j++)
			if (p[j])
				break;
		dev_err(cam->dev, "test buf %s\n",
			j == 8 ? "still zero" : "HAS DATA");
		{
			size_t n = cam->test_size / 4;
			size_t pages = cam->test_size / 4096, pg, last = 0;
			int used = 0;

			for (pg = 0; pg < pages; pg++) {
				if (((u32 *)p)[pg * 1024]) {
					used++;
					last = pg;
				}
			}
			dev_err(cam->dev,
				"test buf pages %d/%zu last=%zu off=%zu first=%08x lastw=%08x\n",
				used, pages, last, last * 4096, p[0], p[n - 1]);
		}
	}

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

	/* The fault registers are only readable with the IOMMU clock on. */
	if (use_iommu && cam->iommu) {
		dev_err(cam->dev,
			"IOMMU: ttbr=%#x ctrl=%#x invld=%#x fst0=%#x fst1=%#x cpe=%#x int0=%#x int1=%#x\n",
			xrd(cam->iommu, 0x000), xrd(cam->iommu, 0x110),
			xrd(cam->iommu, 0x020), xrd(cam->iommu, 0x130),
			xrd(cam->iommu, 0x134), xrd(cam->iommu, 0x12c),
			xrd(cam->iommu, 0x120), xrd(cam->iommu, 0x124));
	}
}

void xcam_dump_regs(struct xcam_dev *cam, const char *tag)
{
	unsigned int i;

	dev_info(cam->dev, "--- %s: seninf top ---\\n", tag);
	dev_info(cam->dev, " top_ctrl=%#x mux0=%#x mux1=%#x\\n",
		 xrd(cam->seninf_top, SENINF_TOP_CTRL),
		 xrd(cam->seninf_top, SENINF_TOP_MUX_CTRL0),
		 xrd(cam->seninf_top, SENINF_TOP_MUX_CTRL1));
	dev_info(cam->dev, " cam_mux=%#x %#x %#x\\n",
		 xrd(cam->seninf_top, SENINF_CAM_MUX_CTRL(0)),
		 xrd(cam->seninf_top, SENINF_CAM_MUX_CTRL(4)),
		 xrd(cam->seninf_top, SENINF_CAM_MUX_CTRL(8)));

	for (i = 0; i < XCAM_MAX_SENINF; i++) {
		void __iomem *si = cam->seninf[i];

		dev_info(cam->dev,
			 " seninf%u ctrl=%#x csi2=%#x pkt=%#x irq=%#x mux=%#x\\n",
			 i, xrd(si, SENINF_CTRL), xrd(si, SENINF_CSI2_CTL),
			 xrd(si, 0x0adc), xrd(si, 0x0ac8),
			 xrd(si, SENINF_MUX_CTRL));
	}

	dev_info(cam->dev, "--- %s: camsv ---\\n", tag);
	dev_info(cam->dev, " module_en=%#x int_en=%#x int_st=%#x vf_con=%#x\\n",
		 xrd(cam->camsv, CAMSV_MODULE_EN),
		 xrd(cam->camsv, CAMSV_INT_EN),
		 xrd(cam->camsv, CAMSV_INT_STATUS),
		 xrd(cam->camsv, CAMSV_TG_VF_CON));
	dev_info(cam->dev, " grab=%#x/%#x base=%#x size=%#x dim=%#x\\n",
		 xrd(cam->camsv, CAMSV_TG_SEN_GRAB_PXL),
		 xrd(cam->camsv, CAMSV_TG_SEN_GRAB_LIN),
		 xrd(cam->camsv, CAMSV_IMGO_BASE_ADDR),
		 xrd(cam->camsv, CAMSV_IMGO_SIZE),
		 xrd(cam->camsv, CAMSV_IMGO_DIM));
}
