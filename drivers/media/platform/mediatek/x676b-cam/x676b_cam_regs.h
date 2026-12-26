/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MT6789 (Helio G99) SENINF / MIPI CSI-2 RX / CAMSV register map.
 *
 * Sources (see re_camera/SENINF_CAMSV_MT6789.md):
 *  - SENINF: Vendor isp6s kernel sources (daylight MT6789 5.10) and the
 *    vendor userspace HAL SeninfDrvImp::* (libcam.halsensor.so, MT6789).
 *    Register block layout is identical to the MT8365 ISP3.0 SENINF.
 *  - CAMSV:  drivers/misc/mediatek/cameraisp/src/isp_6s/inc/cam_regs.h
 *    (MT6789 ISP6s) and the shipped camera_isp.ko.
 */
#ifndef __X676B_CAM_REGS_H__
#define __X676B_CAM_REGS_H__

#include <linux/bits.h>
#include <linux/bitfield.h>

/* ------------------------------------------------------------------------- */
/* SENINF top (0x1a004000) - "seninf_top"                                     */
/* ------------------------------------------------------------------------- */
#define SENINF_TOP_CTRL			0x0000
#define SENINF_TOP_CTRL_PCLK_EN		BIT(10)
#define SENINF_TOP_CTRL_PCLK2_EN	BIT(11)

/* Mux N source select, N = 0..3 in MUX_CTRL0, 4..7 in MUX_CTRL1 */
#define SENINF_TOP_MUX_CTRL0		0x0010
#define SENINF_TOP_MUX_CTRL1		0x0014
#define SENINF_TOP_MUX_SRC(n)		GENMASK(8 * ((n) & 3) + 3, 8 * ((n) & 3))

/*
 * PHY <-> SENINF lane mux control, one register per CSI port:
 * 0x001c (CSI0), 0x0020 (CSI1), 0x0024 (CSI2)
 */
#define SENINF_TOP_PHY_CTL(p)		(0x001c + 4 * (p))
#define SENINF_TOP_PHY_CTL_DPHY_MODE	BIT(0)
#define SENINF_TOP_PHY_CTL_CK_SEL1	GENMASK(10, 8)
#define SENINF_TOP_PHY_CTL_CK_SEL1_4D1C	1
#define SENINF_TOP_PHY_CTL_CK_SEL1_2D1C	2
#define SENINF_TOP_PHY_CTL_CK_SEL2	GENMASK(13, 12)
#define SENINF_TOP_PHY_CTL_LANE_MUX_EN	BIT(31)

/* CAM_MUX: which SENINF mux drives output (CAM/CAMSV) N, N = 0..11 */
#define SENINF_CAM_MUX_CTRL(n)		(0x0400 + 4 * ((n) >> 2))
#define SENINF_CAM_MUX_SRC(n)		(GENMASK(8 * ((n) & 3) + 3, 8 * ((n) & 3)))
#define SENINF_CAM_MUX_IRQ_EN		0x04a0
#define SENINF_CAM_MUX_IRQ_STATUS	0x04a8
#define SENINF_CAM_MUX_CHK_CTL0(n)	(0x0500 + 0x10 * (n))
#define SENINF_CAM_MUX_CHK_CTL1(n)	(0x0504 + 0x10 * (n))
#define SENINF_CAM_MUX_CHK_RES(n)	(0x0508 + 0x10 * (n))
#define SENINF_CAM_MUX_OPT(n)		(0x0420 + 4 * (n))

/* ------------------------------------------------------------------------- */
/* SENINF instance N (N = 0..5) at 0x1a004000 + N * 0x1000                    */
/* ------------------------------------------------------------------------- */
#define SENINF_CTRL			0x0200
#define SENINF_CTRL_EN			BIT(0)
#define SENINF_CTRL_CSI2_SW_RST		BIT(7)
#define SENINF_CTRL_SRC_SEL		GENMASK(14, 12)
#define SENINF_CTRL_PAD2CAM_DATA_SEL	GENMASK(30, 28)

#define SENINF_CTRL_EXT			0x0204
#define SENINF_CTRL_EXT_NCSI2_IP_EN	BIT(5)
#define SENINF_CTRL_EXT_CSI2_IP_EN	BIT(6)

#define SENINF_TG1_PH_CNT		0x0600
#define SENINF_TG1_SEN_CK		0x0604

/* CSI-2 receiver */
#define SENINF_CSI2_CTL			0x0a00
#define SENINF_CSI2_CTL_LANE0_EN	BIT(0)
#define SENINF_CSI2_CTL_LANE1_EN	BIT(1)
#define SENINF_CSI2_CTL_LANE2_EN	BIT(2)
#define SENINF_CSI2_CTL_LANE3_EN	BIT(3)
#define SENINF_CSI2_CTL_CLK_LANE_EN	BIT(4)
#define SENINF_CSI2_CTL_HSRX_DET_EN	BIT(7)
#define SENINF_CSI2_CTL_ED_SEL		BIT(16)
#define SENINF_CSI2_CTL_HS_TRAIL_EN	BIT(25)
#define SENINF_CSI2_CTL_CLOCK_HS_OPTION	BIT(27)

#define SENINF_CSI2_LNRD_TIMING		0x0a08
#define SENINF_CSI2_LNRD_DATA_SETTLE	GENMASK(10, 8)

#define SENINF_CSI2_DPCM		0x0a0c
#define SENINF_CSI2_DPCM_DI30		BIT(7)
#define SENINF_CSI2_DGB_SEL		0x0a18
#define SENINF_CSI2_DGB_SEL_EN		BIT(31)
#define SENINF_CSI2_DGB_SEL_DEBUG_SEL	GENMASK(7, 0)
#define SENINF_CSI2_SPARE0		0x0a20
#define SENINF_CSI2_LNRC_FSM		0x0a28
#define SENINF_CSI2_HS_TRAIL		0x0a40
#define SENINF_CSI2_HS_TRAIL_PARAM	GENMASK(7, 0)
#define SENINF_CSI2_RESYNC_MERGE_CTL	0x0a74
#define SENINF_CSI2_RESYNC_CPHY_LANE_RESYNC_CNT	GENMASK(2, 0)
#define SENINF_CSI2_RESYNC_BYPASS_LANE_RESYNC	BIT(10)
#define SENINF_CSI2_RESYNC_CDPHY_SEL	BIT(11)
#define SENINF_CSI2_IRQ_STATUS		0x0ac8
#define SENINF_CSI2_PACKET_CNT		0x0adc
#define SENINF_CSI2_MODE		0x0ae8
#define SENINF_CSI2_MODE_CSR_MODE	GENMASK(7, 0)
#define SENINF_CSI2_MODE_HEADER_LEN	GENMASK(10, 8)
#define SENINF_CSI2_DPHY_SYNC		0x0b20
#define SENINF_CSI2_DPHY_SYNC_MASK	GENMASK(15, 0)
#define SENINF_CSI2_DPHY_SYNC_PAT	GENMASK(31, 16)

/* SENINF MUX (FIFO) */
#define SENINF_MUX_CTRL			0x0d00
#define SENINF_MUX_SRC_MIPI		8	/* SENINF_MIPI_SENSOR */
#define SENINF_MUX_CTRL_SW_RST		BIT(0)
#define SENINF_MUX_CTRL_IRQ_SW_RST	BIT(1)
#define SENINF_MUX_CTRL_PIX_SEL		BIT(8)
#define SENINF_MUX_CTRL_SRC_SEL		GENMASK(15, 12)
#define SENINF_MUX_CTRL_FIFO_PUSH_EN	GENMASK(21, 16)
#define SENINF_MUX_CTRL_FIFO_FLUSH_EN	GENMASK(28, 22)
#define SENINF_MUX_CTRL_FIFO_FULL_WR_EN	GENMASK(29, 28)
#define SENINF_MUX_CTRL_MUX_EN		BIT(31)
#define SENINF_MUX_FIFO_PUSH_NORMAL	0x00001f
#define SENINF_MUX_FIFO_FLUSH_NORMAL	0x00001b

#define SENINF_MUX_INTEN		0x0d04
#define SENINF_MUX_IRQ_STATUS		0x0d18
#define SENINF_MUX_SPARE		0x0d2c
#define SENINF_MUX_SIZE			0x0d30
#define SENINF_MUX_CTRL_EXT		0x0d3c
#define SENINF_MUX_CTRL_EXT_SRC_SEL_EXT	GENMASK(1, 0)
#define SENINF_MUX_CTRL_EXT_PIX_SEL_EXT	BIT(4)
#define SENINF_MUX_SRC_EXT_NORMAL	1

/* ------------------------------------------------------------------------- */
/* MIPI CSI-2 RX D-PHY (analog) - 0x11c80000                                  */
/*                                                                            */
/* The vendor HAL keeps four per-port control pointers; the first three are   */
/* the D-PHY ports used by CSI0/CSI1/CSI2.  Each port exposes two 32-bit       */
/* registers, PHY_CON0 (offset 0x00) and PHY_CON1 (offset 0x04) that hold the  */
/* lane enables and the PLL/equalizer settings.                               */
/* ------------------------------------------------------------------------- */
#define MIPI_RX_PHY_CON0		0x00
#define MIPI_RX_PHY_CON0_LANE0_EN	BIT(8)
#define MIPI_RX_PHY_CON0_LANE1_EN	BIT(9)
#define MIPI_RX_PHY_CON0_LANE2_EN	BIT(10)
#define MIPI_RX_PHY_CON0_LANE3_EN	BIT(11)
#define MIPI_RX_PHY_CON0_CLK_LANE_EN	BIT(0)
#define MIPI_RX_PHY_CON0_4D1C		BIT(1)	/* 0 = 2D1C, 1 = 4D1C */

#define MIPI_RX_PHY_CON1		0x04
#define MIPI_RX_PHY_CON1_TERM(x)	FIELD_PREP(GENMASK(2, 0), (x))
#define MIPI_RX_PHY_CON1_EQ(x)		FIELD_PREP(GENMASK(10, 8), (x))
#define MIPI_RX_PHY_CON1_LANE_SEL(x)	FIELD_PREP(GENMASK(15, 12), (x))
#define MIPI_RX_PHY_CON1_LANE_SEL2(x)	FIELD_PREP(GENMASK(18, 16), (x))
#define MIPI_RX_PHY_CON1_HS_TX(x)	FIELD_PREP(GENMASK(23, 20), (x))
#define MIPI_RX_PHY_CON1_EN		BIT(31)

/* ------------------------------------------------------------------------- */
/* CSI-2 controller (digital) - ANA + 0x4000 * port + 0x2000                  */
/*                                                                            */
/* From SeninfDrvImp::hal_csirx_seninf_csi2_setting() in the MT6789 HAL:      */
/*   0x00  lane enable mask   (1 lane -> 0x3, 2 -> 0x7, 3 -> 0xf, 4 -> 0x1)   */
/*   0x04  bit0 = CSI-2 receiver enable                                       */
/*   0x08  [7:0] = 2, [10:8] = 2/4/5 lane-dependent settle code               */
/*   0x10  bit8 = module enable                                               */
/*   0xE0  bit17 = CSI-2 clock enable                                         */
/* ------------------------------------------------------------------------- */
/* "phyA": analog PLL block of the port (SeninfDrvImp::hal_csirx_phyA_*) */
#define MIPI_RX_PHYA_CTL0		0x00
#define MIPI_RX_PHYA_CTL0_PWR		BIT(0)
#define MIPI_RX_PHYA_CTL0_EN		BIT(1)
#define MIPI_RX_PHYA_CTL1		0x20
#define MIPI_RX_PHYA_CTL1_LANES		GENMASK(21, 16)

#define MIPI_RX_CSI2			0x2000
#define MIPI_RX_CSI2_LANE_MASK		0x00
#define MIPI_RX_CSI2_EN			0x04
#define MIPI_RX_CSI2_EN_ENABLE		BIT(0)
#define MIPI_RX_CSI2_CFG		0x08
#define MIPI_RX_CSI2_CFG_MODE		GENMASK(7, 0)
#define MIPI_RX_CSI2_CFG_SETTLE		GENMASK(10, 8)
#define MIPI_RX_CSI2_MODULE_EN		0x10
#define MIPI_RX_CSI2_MODULE_EN_BIT	BIT(8)
#define MIPI_RX_CSI2_CLK_EN		0xE0
#define MIPI_RX_CSI2_CLK_EN_BIT		BIT(17)

/* SENINF TOP: per CSI port input config, TOP + 0x60 + 4 * port */
#define SENINF_TOP_PORT_CFG(p)		(0x0060 + 4 * (p))
#define SENINF_TOP_PORT_CFG_MODE	GENMASK(10, 8)
#define SENINF_TOP_PORT_CFG_MODE_CSI2	2
#define SENINF_TOP_PORT_CFG_SEL		GENMASK(1, 0)
#define SENINF_TOP_PORT_CFG_SEL_CSI2	2

/* ------------------------------------------------------------------------- */
/* CAMSV - instance at 0x1a090000 + N * 0x1000                                */
/* (isp_6s/inc/cam_regs.h: CAMSV_REG_*)                                        */
/* ------------------------------------------------------------------------- */
#define CAMSV_MODULE_EN			0x0010
#define CAMSV_MODULE_EN_TG_EN		BIT(0)
#define CAMSV_MODULE_EN_DMA_EN		BIT(1)
#define CAMSV_MODULE_EN_DB_EN		BIT(2)

#define CAMSV_INT_EN			0x0018
#define CAMSV_INT_STATUS		0x001c
#define CAMSV_SW_CTL			0x0020
#define CAMSV_SW_CTL_SW_RST		BIT(0)
#define CAMSV_SW_CTL_IMEDIATE_UPDATE	BIT(2)

#define CAMSV_TG_SEN_MODE		0x0130
#define CAMSV_TG_SEN_MODE_CMOS_EN	BIT(0)
#define CAMSV_TG_SEN_MODE_DBL_DATA_BUS	BIT(4)

#define CAMSV_TG_VF_CON			0x0134
#define CAMSV_TG_VF_CON_VFDATA_EN	BIT(0)
#define CAMSV_TG_VF_CON_SINGLE_MODE	BIT(1)

#define CAMSV_TG_SEN_GRAB_PXL		0x0138
#define CAMSV_TG_SEN_GRAB_PXL_S		GENMASK(14, 0)
#define CAMSV_TG_SEN_GRAB_PXL_E		GENMASK(30, 16)
#define CAMSV_TG_SEN_GRAB_LIN		0x013c
#define CAMSV_TG_SEN_GRAB_LIN_S		GENMASK(15, 0)
#define CAMSV_TG_SEN_GRAB_LIN_E		GENMASK(31, 16)

#define CAMSV_TG_INTER_ST		0x016c
#define CAMSV_TG_TIME_STAMP		0x01a0

#define CAMSV_DMA_SOF_RSTSTAT		0x0400
#define CAMSV_IMGO_BASE_ADDR		0x0420
#define CAMSV_IMGO_XSIZE		0x042c
#define CAMSV_IMGO_YSIZE		0x0430

#define CAMSV_FBC_IMGO_CTL1		0x0a00
#define CAMSV_FBC_IMGO_CTL1_FBC_NUM(x)	FIELD_PREP(GENMASK(7, 0), (x))
#define CAMSV_FBC_IMGO_CTL1_RESET	BIT(8)
#define CAMSV_FBC_IMGO_CTL1_DB_EN	BIT(9)
#define CAMSV_FBC_IMGO_CTL1_EN		BIT(15)
#define CAMSV_FBC_IMGO_CTL2		0x0a04

/* Interrupt bits (cam_regs.h: SV_*) */
#define CAMSV_IRQ_VS1			BIT(0)
#define CAMSV_IRQ_TG1			BIT(1)
#define CAMSV_IRQ_TG2			BIT(2)
#define CAMSV_IRQ_EXPDON		BIT(3)
#define CAMSV_IRQ_TG_ERR		BIT(4)
#define CAMSV_IRQ_TG_GBERR		BIT(5)
#define CAMSV_IRQ_SOF			BIT(6)
#define CAMSV_IRQ_PASS1_DON		BIT(11)
#define CAMSV_IRQ_SW_PASS1_DON		BIT(12)
#define CAMSV_IRQ_SUB_PASS1_DON		BIT(13)
#define CAMSV_IRQ_IMGO_ERR		BIT(16)
#define CAMSV_IRQ_IMGO_OVERRUN		BIT(17)

#define CAMSV_IRQ_ERR		(CAMSV_IRQ_TG_ERR | CAMSV_IRQ_TG_GBERR | \
				 CAMSV_IRQ_IMGO_ERR | CAMSV_IRQ_IMGO_OVERRUN)

#endif /* __X676B_CAM_REGS_H__ */
