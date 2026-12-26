// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6789 MD1 (integrated modem) bring-up.
 *
 * The modem is a separate MIPS/nanoMIPS subsystem with its own boot ROM.
 * LK normally performs the DRAM bank remap, loads md1rom/md1dsp, stores
 * the AP<->MD shared memory base in ATF and locks the remap.  This driver
 * performs the runtime half of the sequence:
 *
 *   regulators -> CCIF clocks/rings/magic -> SPM srclken_o1
 *   -> power domain off/iso/on -> flight mode -> let the boot ROM go
 *   -> boot status -> wait for the CCCI doorbell
 *
 * The LK boot tags (smem_layout, hdr_tbl_inf, ...) are consumed by the
 * Linux CCCI stack, not by md1rom: the modem firmware image contains none
 * of those names.  The modem uses the fixed MT6789 SMEM layout, so the
 * important part is to put CCISM/CCIF into the state the stock kernel
 * uses before releasing the modem.
 */
#include <linux/arm-smccc.h>
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include "mtk-ccci.h"

#define SPM_MD1_PWR_CON		0x0300
#define SPM_MD_EXT_BUCK		0x0398
#define SPM_PWR_STATUS		0x016c
#define SPM_PWR_STATUS2		0x0170
#define SPM_O1_CON		0x0000
#define SPM_O1_EN		0x0008

#define INFRA_AO_CCIF_RST_SET	0x0150
#define INFRA_AO_CCIF_RST_CLR	0x0154
#define INFRA_AO_CCIF_RST_BIT	BIT(8)
#define INFRA_AO_CLK_STATUS0	0x0094
#define INFRA_AO_CLK_STATUS1	0x00c8

#define CCISM_AP		0x8e829000UL
#define CCISM_SIZE		0xb4400
#define CCISM_EXP_AP		0x8e8dd400UL
#define CCISM_EXP_SIZE		0x1e400
/* SMEM_USER_RAW_MDSS_DBG: AP 0x8e800800, MD view 0x40800800 */
#define MDSS_DBG_MD		0x40800800UL
#define MDSS_DBG_SIZE		0x3800

#define CCIF_AP_CON		0x00
#define CCIF_AP_BUSY		0x04
#define CCIF_AP_TCHNUM		0x0c
#define CCIF_AP_RCHNUM		0x10
#define CCIF_AP_ACK		0x14
#define CCIF_AP_IRQ0		0x18
#define CCIF_AP_IRQ1		0x1c
#define CCIF_AP_IRQ0_MASK	0x20
#define CCIF_AP_IRQ1_MASK	0x24
#define CCIF_CHDATA		0x100
#define CCIF_SRAM_SIZE		512

/* CCIF shared-SRAM CCCI layout (struct ccif_sram_layout) */
#define CHDATA_DL_HDR		(CCIF_CHDATA + 0x00)
#define CHDATA_MD_RT		(CCIF_CHDATA + 0x10)
#define CHDATA_UP_HDR		(CCIF_CHDATA + 0xf0)
#define CHDATA_AP_RT		(CCIF_CHDATA + 0x100)

#define MD_FEATURE_QUERY_PATTERN	0x49434343
#define AP_FEATURE_QUERY_PATTERN	0x43434349
#define MD_INIT_CHK_ID		0x5555ffff
#define MD_INIT_START_BOOT	0x0
#define CCCI_CONTROL_TX		1
#define CCCI_HDR_SIZE		16
#define D2H_SRAM		15
#define D2H_EXCEPTION_INIT	16

/* runtime data (MD view) published to the modem */
#define AP_RT_ADDR_MD		0x4080e800
#define MD_RT_ADDR_MD		0x4080f000
#define RT_REGION_SIZE		0x800
#define BANK4_NC_ADDR_MD	0x40000000
#define BANK4_NC_SIZE		0x00e00000
#define BANK4_C_ADDR_MD		0x48000000
#define BANK4_C_SIZE		0x016a0000

struct md1_ap_rt_v21 {
	u32 head_pattern;
	u8 feature_set[64];
	u32 share_memory_support;
	u32 ap_runtime_data_addr;
	u32 ap_runtime_data_size;
	u32 md_runtime_data_addr;
	u32 md_runtime_data_size;
	u32 noncached_mpu_start_addr;
	u32 noncached_mpu_total_size;
	u32 cached_mpu_start_addr;
	u32 cached_mpu_total_size;
	u32 reserve_addr[12];
	u32 tail_pattern;
} __packed;

#define RBF_HEADER		0xEE0000EE
#define RBF_FOOTER		0xFF0000FF
#define RBF_CTL_LEN		40
#define QUEUE_NUM		16
#define H2D_EXCEPTION_ACK	16
#define AP_MD_DATA_NOTIFY	23

#define MTK_SIP_KERNEL_CCCI_CONTROL \
	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, ARM_SMCCC_SMC_64, \
			   ARM_SMCCC_OWNER_SIP, 0x505)
#define MD_POWER_CONFIG		6
#define MD_FLIGHT_MODE_SET	7
#define MD_KERNEL_BOOT_UP	0
#define MD_BOOT_STATUS		4
#define SCP_CLK_SET_DONE	13

#define MD_BOOT_OK		0x5443000c

static int autostart;
module_param(autostart, int, 0644);
static int hs1_delay_ms;
module_param(hs1_delay_ms, int, 0644);
MODULE_PARM_DESC(hs1_delay_ms, "delay before AP H2D_SRAM response (diagnostic)");
static int snap_delay_ms;
module_param(snap_delay_ms, int, 0644);
MODULE_PARM_DESC(snap_delay_ms, "delay before post-doorbell snapshot (diagnostic)");
MODULE_PARM_DESC(autostart, "prepare CCIF and release the MD at probe");

struct mtk_md1 {
	struct device *dev;
	struct regmap *spm;
	struct regmap *infra;
	struct regulator *vmodem;
	struct regulator *vsram;
	void __iomem *ccif_ap;
	void __iomem *ccif_md;
	void __iomem *ccism;
	void __iomem *ccism_exp;
	void __iomem *mdss_dbg;
	struct clk_bulk_data *clks;
	int num_clks;
	int irq0;
	int irq1;
	struct dentry *debugfs;
	wait_queue_head_t hs_wq;
	u32 last_rch;
	u32 boot_status0;
	u32 boot_status1;
	bool clks_on;
	bool rails_on;
	bool powered;

	/* AP-side CCCI bootstrap state */
	struct work_struct ccci_work;
	struct delayed_work ccci_poll;
	struct work_struct start_work;
	u32 poll_ticks;
	u64 letgo_ns;
	bool trace_done;
	u32 last_qw[9];
	spinlock_t ccci_lock;
	unsigned long ccci_pend;
	struct mutex ccci_sram_lock;
	bool hs1_done;
	bool hs2_done;
	u32 hs1_cnt;
	u32 hs2_cnt;
	u32 exp_cnt;
	u32 sram_evt;
	u32 md_feat_head;
	u32 md_feat_tail;
	u32 last_ack;
	bool tx_pending;
};

static const int rx_n[QUEUE_NUM] = {
	80 * 1024, 80 * 1024, 40 * 1024, 80 * 1024,
	20 * 1024, 20 * 1024, 64 * 1024, 0,
	8 * 1024, 0, 0, 0, 0, 0, 0, 0,
};
static const int tx_n[QUEUE_NUM] = {
	128 * 1024, 40 * 1024, 8 * 1024, 40 * 1024,
	20 * 1024, 20 * 1024, 64 * 1024, 0,
	8 * 1024, 0, 0, 0, 0, 0, 0, 0,
};
static const int rx_e[QUEUE_NUM] = {
	12 * 1024, 32 * 1024, 8 * 1024, 0,
	0, 0, 8 * 1024, 0, 0, 0, 0, 0, 0, 0, 0, 0,
};

static void md1_smc(struct mtk_md1 *md, unsigned long a1, unsigned long a2,
		    unsigned long a3, struct arm_smccc_res *res)
{
	arm_smccc_smc(MTK_SIP_KERNEL_CCCI_CONTROL, a1, a2, a3, 0, 0, 0, 0,
		      res);
}

static int md1_regulators_on(struct mtk_md1 *md)
{
	int ret;

	if (md->rails_on)
		return 0;
	ret = regulator_set_voltage(md->vmodem, 825000, 825000);
	if (ret)
		return ret;
	regulator_sync_voltage(md->vmodem);
	/* Vendor table: VMODEM+NR+FE -> 2 ms -> VSRAM_MD. */
	udelay(2000);
	ret = regulator_set_voltage(md->vsram, 825000, 825000);
	if (ret)
		return ret;
	regulator_sync_voltage(md->vsram);
	ret = regulator_enable(md->vmodem);
	if (ret)
		return ret;
	ret = regulator_enable(md->vsram);
	if (ret)
		return ret;
	md->rails_on = true;
	msleep(10);
	dev_info(md->dev, "rails vmodem=%d vsram=%d uV\n",
		 regulator_get_voltage(md->vmodem),
		 regulator_get_voltage(md->vsram));
	return 0;
}

static int md1_wait_ack(struct mtk_md1 *md)
{
	unsigned int sta, sta2;
	int i;

	for (i = 0; i < 200; i++) {
		regmap_read(md->spm, SPM_PWR_STATUS, &sta);
		regmap_read(md->spm, SPM_PWR_STATUS2, &sta2);
		if ((sta & BIT(0)) && (sta2 & BIT(0)))
			return 0;
		usleep_range(1000, 2000);
	}
	return -ETIMEDOUT;
}

static void md1_ring(void __iomem *base, int rx, int tx)
{
	int len = RBF_CTL_LEN + rx + tx;

	memset_io(base, 0, len);
	writel(RBF_HEADER, base);
	writel(RBF_HEADER, base + 4);
	writel(rx, base + 16);
	writel(tx, base + 28);
	writel(RBF_FOOTER, base + len - 8);
	writel(RBF_FOOTER, base + len - 4);
}

static void md1_dump_ring(struct mtk_md1 *md, void __iomem *base,
			   const char *tag)
{
	u32 rd = readl(base + 8);
	u32 wr = readl(base + 12);
	u32 len = readl(base + 16);
	int i;

	dev_info(md->dev, "%s : rd=%u wr=%u len=%u\n", tag, rd, wr, len);
	if (rd == wr || !len)
		return;
	for (i = 0; i < 16; i++) {
		u32 v = readl(base + 32 + ((rd + i * 4) % len));

		dev_info(md->dev, "%s : data[%02d]=%08x\n", tag, i, v);
		if (i == 0 && v != 0xffffffff)
			break;
	}
	if (readl(base + 32 + (rd % len)) == 0xffffffff &&
	    readl(base + 32 + ((rd + 4) % len)) == 0 &&
	    readl(base + 32 + ((rd + 12) % len)) == 0x5555ffff)
		dev_info(md->dev, "%s : CCCI HS1 packet detected\n", tag);
}

static void md1_dump(struct mtk_md1 *md, const char *tag)
{
	struct arm_smccc_res res;
	unsigned int v, spm0, spm8, s0, s1, s2, s3;
	unsigned int ap_c, ap_b, ap_t, ap_r, ap_m0, ap_m1;
	unsigned int md_c, md_b, md_t, md_r;

	regmap_read(md->spm, SPM_MD1_PWR_CON, &v);
	regmap_read(md->spm, SPM_MD_EXT_BUCK, &s0);
	regmap_read(md->spm, SPM_PWR_STATUS, &s1);
	regmap_read(md->spm, SPM_PWR_STATUS2, &s2);
	regmap_read(md->spm, SPM_O1_CON, &spm0);
	regmap_read(md->spm, SPM_O1_EN, &spm8);
	s3 = 0;
	if (md->infra)
		regmap_read(md->infra, INFRA_AO_CLK_STATUS0, &s3);

	ap_c = readl(md->ccif_ap + CCIF_AP_CON);
	ap_b = readl(md->ccif_ap + CCIF_AP_BUSY);
	ap_t = readl(md->ccif_ap + CCIF_AP_TCHNUM);
	ap_r = readl(md->ccif_ap + CCIF_AP_RCHNUM);
	ap_m0 = readl(md->ccif_ap + CCIF_AP_IRQ0_MASK);
	ap_m1 = readl(md->ccif_ap + CCIF_AP_IRQ1_MASK);
	md_c = readl(md->ccif_md + CCIF_AP_CON);
	md_b = readl(md->ccif_md + CCIF_AP_BUSY);
	md_t = readl(md->ccif_md + CCIF_AP_TCHNUM);
	md_r = readl(md->ccif_md + CCIF_AP_RCHNUM);

	md1_smc(md, MD_POWER_CONFIG, MD_BOOT_STATUS, 0, &res);
	dev_info(md->dev,
		 "%s: spm 300=%08x 398=%08x 16c=%08x 170=%08x 000=%08x 008=%08x\n",
		 tag, v, s0, s1, s2, spm0, spm8);
	dev_info(md->dev,
		 "%s: clk status0=%08x clks_on=%d\n", tag, s3, md->clks_on);
	dev_info(md->dev,
		 "%s: ap irq0=%08x irq1=%08x md irq0=%08x irq1=%08x\n", tag,
		 readl(md->ccif_ap + CCIF_AP_IRQ0), readl(md->ccif_ap + CCIF_AP_IRQ1),
		 readl(md->ccif_md + CCIF_AP_IRQ0), readl(md->ccif_md + CCIF_AP_IRQ1));
	dev_info(md->dev,
		 "%s: ap con=%08x busy=%08x tch=%08x rch=%08x m0=%08x m1=%08x\n",
		 tag, ap_c, ap_b, ap_t, ap_r, ap_m0, ap_m1);
	dev_info(md->dev,
		 "%s: md con=%08x busy=%08x tch=%08x rch=%08x m0=%08x m1=%08x\n",
		 tag, md_c, md_b, md_t, md_r,
		 readl(md->ccif_md + CCIF_AP_IRQ0_MASK),
		 readl(md->ccif_md + CCIF_AP_IRQ1_MASK));
	/* Phase 74: read-only START/ACK snapshot (ACK semantics check). */
	dev_info(md->dev, "%s: start ap=%08x md=%08x ack ap=%08x md=%08x\n",
		 tag, readl(md->ccif_ap + 0x08), readl(md->ccif_md + 0x08),
		 readl(md->ccif_ap + CCIF_AP_ACK),
		 readl(md->ccif_md + CCIF_AP_ACK));
	dev_info(md->dev,
		 "%s: sram tail f4=%08x f8=%08x fc=%08x\n", tag,
		 readl(md->ccif_ap + CCIF_CHDATA + CCIF_SRAM_SIZE - 12),
		 readl(md->ccif_ap + CCIF_CHDATA + CCIF_SRAM_SIZE - 8),
		 readl(md->ccif_ap + CCIF_CHDATA + CCIF_SRAM_SIZE - 4));
	dev_info(md->dev, "%s: MARK ap[%08x %08x %08x] md[%08x %08x %08x]\n", tag,
		 readl(md->ccif_ap + CCIF_CHDATA + 0xe0),
		 readl(md->ccif_ap + CCIF_CHDATA + 0xe4),
		 readl(md->ccif_ap + CCIF_CHDATA + 0xe8),
		 readl(md->ccif_md + CCIF_CHDATA + 0xe0),
		 readl(md->ccif_md + CCIF_CHDATA + 0xe4),
		 readl(md->ccif_md + CCIF_CHDATA + 0xe8));
	dev_info(md->dev, "%s: exp0 raw=%08x %08x %08x %08x %08x %08x %08x %08x\n",
		 tag, readl(md->ccism_exp + 0x00), readl(md->ccism_exp + 0x04),
		 readl(md->ccism_exp + 0x08), readl(md->ccism_exp + 0x0c),
		 readl(md->ccism_exp + 0x10), readl(md->ccism_exp + 0x14),
		 readl(md->ccism_exp + 0x18), readl(md->ccism_exp + 0x1c));
	dev_info(md->dev,
		 "%s: q0 hdr=%08x %08x rx=%u/%u/%u tx=%u/%u/%u\n", tag,
		 readl(md->ccism), readl(md->ccism + 4),
		 readl(md->ccism + 8), readl(md->ccism + 12),
		 readl(md->ccism + 16), readl(md->ccism + 20),
		 readl(md->ccism + 24), readl(md->ccism + 28));
	{
		void __iomem *q1 = md->ccism + 40 + (80 + 128) * 1024;

		dev_info(md->dev,
			 "%s: q1 hdr=%08x %08x rx=%u/%u/%u tx=%u/%u/%u\n", tag,
			 readl(q1), readl(q1 + 4), readl(q1 + 8),
			 readl(q1 + 12), readl(q1 + 16), readl(q1 + 20),
			 readl(q1 + 24), readl(q1 + 28));
		dev_info(md->dev,
			 "%s: q1 rxdata=%08x %08x %08x %08x %08x %08x %08x %08x\n",
			 tag, readl(q1 + 32), readl(q1 + 36), readl(q1 + 40),
			 readl(q1 + 44), readl(q1 + 48), readl(q1 + 52),
			 readl(q1 + 56), readl(q1 + 60));
	}
	dev_info(md->dev,
		 "%s: boot_status smc=%08lx/%08lx boot_slave=%ld last_rch=%08x\n",
		 tag, res.a1, res.a2, res.a3, md->last_rch);
	md1_dump_ring(md, md->ccism, "q0");
	md1_dump_ring(md, md->ccism_exp, "exp0");
}

static int md1_ccif_reset(struct mtk_md1 *md)
{
	if (!md->infra)
		return -EOPNOTSUPP;

	regmap_write(md->infra, INFRA_AO_CCIF_RST_SET,
		     INFRA_AO_CCIF_RST_BIT);
	udelay(10);
	regmap_write(md->infra, INFRA_AO_CCIF_RST_CLR,
		     INFRA_AO_CCIF_RST_BIT);
	udelay(10);
	dev_info(md->dev, "CCIF reset pulse done\n");
	return 0;
}

static int md1_ccif_start(struct mtk_md1 *md, bool reset)
{
	void __iomem *p = md->ccism;
	void __iomem *e = md->ccism_exp;
	int i, ret;

	if (md->num_clks && !md->clks_on) {
		ret = clk_bulk_prepare_enable(md->num_clks, md->clks);
		if (ret) {
			dev_err(md->dev, "CCIF clock enable failed: %d\n", ret);
			return ret;
		}
		md->clks_on = true;
	}

	/*
	 * Stock ccif_start(): zero CCISM, create the normal and exception
	 * rings, reset the ring pointers, then reset the CCIF hardware and
	 * publish the MDSS_DBG region in the SRAM tail.
	 */
	memset_io(md->ccism, 0, CCISM_SIZE);
	memset_io(md->ccism_exp, 0, CCISM_EXP_SIZE);
	for (i = 0; i < QUEUE_NUM; i++) {
		md1_ring(p, rx_n[i], tx_n[i]);
		p += RBF_CTL_LEN + rx_n[i] + tx_n[i];
		md1_ring(e, rx_e[i], rx_e[i]);
		e += RBF_CTL_LEN + 2 * rx_e[i];
	}

	if (reset)
		md1_ccif_reset(md);

	/* Do NOT wipe the CCIF shared SRAM here: the boot args (SMC cmd12,
	 * written from U-Boot) live there, and the vendor kernel keeps them
	 * until the MD consumes them.  Wiping them made the MD boot with an
	 * empty HS1 packet ("bad MD feature query pattern"). */
	writel(0x7274626e, md->ccif_ap + CCIF_CHDATA + CCIF_SRAM_SIZE - 12);
	writel(MDSS_DBG_MD, md->ccif_ap + CCIF_CHDATA + CCIF_SRAM_SIZE - 8);
	writel(MDSS_DBG_SIZE, md->ccif_ap + CCIF_CHDATA + CCIF_SRAM_SIZE - 4);
	/* Vendor ccif_start(): enable the AP-side CCIF interrupt channels.
	 * These are the AP IRQ masks (the MD bank has its own masks); without
	 * them the driver only sees doorbells through the 100 ms fallback
	 * poll, which is far too slow for the MD bootstrap window. */
	writel(0x00ff0000, md->ccif_ap + CCIF_AP_IRQ1_MASK);
	writel(0x0000ffff, md->ccif_ap + CCIF_AP_IRQ0_MASK);

	dev_info(md->dev, "CCIF start: tail=%08x %08x %08x mask=%08x\n",
		 readl(md->ccif_ap + CCIF_CHDATA + CCIF_SRAM_SIZE - 12),
		 readl(md->ccif_ap + CCIF_CHDATA + CCIF_SRAM_SIZE - 8),
		 readl(md->ccif_ap + CCIF_CHDATA + CCIF_SRAM_SIZE - 4),
		 readl(md->ccif_ap + CCIF_AP_IRQ1_MASK));
	return 0;
}

static void md1_ccif_stop(struct mtk_md1 *md)
{
	if (!md->clks_on)
		return;
	writel(0xffffffff, md->ccif_ap + CCIF_AP_IRQ0_MASK);
	writel(0xffffffff, md->ccif_ap + CCIF_AP_IRQ1_MASK);
	clk_bulk_disable_unprepare(md->num_clks, md->clks);
	md->clks_on = false;
}

static int md1_power_on(struct mtk_md1 *md)
{
	struct arm_smccc_res res;
	unsigned int v;
	int ret;

	ret = md1_regulators_on(md);
	if (ret)
		return ret;

	/* SPM srclken_o1, as in LK ccci_md_power_on(). */
	regmap_write(md->spm, SPM_O1_CON, 0x0b160001);
	regmap_read(md->spm, SPM_O1_EN, &v);
	regmap_write(md->spm, SPM_O1_EN, v | 0x200000);

	/* md_cd_power_off(): flight mode before the domain goes down. */
	md1_smc(md, MD_FLIGHT_MODE_SET, 1, 0, &res);
	regmap_read(md->spm, SPM_MD1_PWR_CON, &v);
	regmap_write(md->spm, SPM_MD1_PWR_CON, v & ~BIT(2));
	msleep(20);
	regmap_read(md->spm, SPM_MD_EXT_BUCK, &v);
	regmap_write(md->spm, SPM_MD_EXT_BUCK, v | 3);
	regmap_read(md->spm, SPM_MD1_PWR_CON, &v);
	regmap_write(md->spm, SPM_MD1_PWR_CON, v & ~BIT(0));
	msleep(20);

	/* md_cd_power_on(): flight mode off, then RST_B and PWR_ON. */
	md1_smc(md, MD_FLIGHT_MODE_SET, 0, 0, &res);
	regmap_read(md->spm, SPM_MD_EXT_BUCK, &v);
	regmap_write(md->spm, SPM_MD_EXT_BUCK, v & ~3);
	regmap_read(md->spm, SPM_MD1_PWR_CON, &v);
	regmap_write(md->spm, SPM_MD1_PWR_CON, v | BIT(0));
	udelay(1);
	regmap_write(md->spm, SPM_MD1_PWR_CON, v | BIT(0) | BIT(2));

	ret = md1_wait_ack(md);
	if (ret) {
		dev_err(md->dev, "MD1 power ack timeout\n");
		return ret;
	}
	md->powered = true;

	/* Publish the AP<->MD shared memory base (CCCI op 13). */
	md1_smc(md, SCP_CLK_SET_DONE, 0, 0, &res);
	dev_info(md->dev, "MD1 powered, PWR_ACK ok, publish ret=%ld\n", res.a0);
	return 0;
}

static int md1_power_off(struct mtk_md1 *md)
{
	struct arm_smccc_res res;
	unsigned int v;

	if (md->spm) {
		md1_smc(md, MD_FLIGHT_MODE_SET, 1, 0, &res);
		regmap_read(md->spm, SPM_MD1_PWR_CON, &v);
		regmap_write(md->spm, SPM_MD1_PWR_CON, v & ~BIT(2));
		msleep(20);
		regmap_read(md->spm, SPM_MD_EXT_BUCK, &v);
		regmap_write(md->spm, SPM_MD_EXT_BUCK, v | 3);
		regmap_read(md->spm, SPM_MD1_PWR_CON, &v);
		regmap_write(md->spm, SPM_MD1_PWR_CON, v & ~BIT(0));
		msleep(20);
	}
	md->powered = false;
	dev_info(md->dev, "MD1 domain off\n");
	return 0;
}

static int md1_let_go(struct mtk_md1 *md)
{
	struct arm_smccc_res res;
	int i;

	md->letgo_ns = ktime_get_ns();
	md1_smc(md, MD_POWER_CONFIG, MD_KERNEL_BOOT_UP, 0, &res);
	for (i = 0; i < 50; i++) {
		md1_smc(md, MD_POWER_CONFIG, MD_BOOT_STATUS, 0, &res);
		md->boot_status0 = res.a1;
		md->boot_status1 = res.a2;
		if (md->boot_status0)
			break;
		usleep_range(10000, 12000);
	}
	dev_info(md->dev, "MD1 let-go: status0=%08x status1=%08x slave=%ld\n",
		 md->boot_status0, md->boot_status1, res.a3);
	return md->boot_status0 == MD_BOOT_OK ? 0 : -EIO;
}

static int md1_trigger(struct mtk_md1 *md, unsigned int ch)
{
	int i, rchnum = 0;
	u32 busy;

	md->last_rch = 0;
	busy = readl(md->ccif_ap + CCIF_AP_BUSY);
	if (!(busy & BIT(ch))) {
		writel(BIT(ch), md->ccif_ap + CCIF_AP_BUSY);
		writel(ch, md->ccif_ap + CCIF_AP_TCHNUM);
	}
	for (i = 0; i < 2000; i++) {
		rchnum = readl(md->ccif_md + CCIF_AP_RCHNUM);
		if (rchnum)
			break;
		usleep_range(1000, 2000);
	}
	dev_info(md->dev, "CCIF ch%u: md_rchnum=%08x ap_rchnum=%08x after %d ms\n",
		 ch, rchnum, readl(md->ccif_ap + CCIF_AP_RCHNUM), i);
	return rchnum ? 0 : -ETIMEDOUT;
}

static int md1_send_channel(struct mtk_md1 *md, unsigned int ch)
{
	u32 busy = readl(md->ccif_ap + CCIF_AP_BUSY);

	if (busy & BIT(ch)) {
		dev_warn(md->dev, "CCIF channel %u busy (%#x)\n", ch, busy);
		return -EBUSY;
	}
	writel(BIT(ch), md->ccif_ap + CCIF_AP_BUSY);
	writel(ch, md->ccif_ap + CCIF_AP_TCHNUM);
	dev_info(md->dev, "CCIF sent ch%u, start=%#x busy=%#x\n", ch,
		 readl(md->ccif_ap + CCIF_AP_CON + 8),
		 readl(md->ccif_ap + CCIF_AP_BUSY));
	return 0;
}

static void md1_build_ap_rt(struct mtk_md1 *md, u32 *buf, size_t *words)
{
	struct md1_ap_rt_v21 rt;
	int i, n;

	memset(&rt, 0, sizeof(rt));
	rt.head_pattern = AP_FEATURE_QUERY_PATTERN;
	/* Vendor ccci_md_prepare_runtime_data() answers per feature from the
	 * MD query.  Mirror the 64-byte feature table the MD published in
	 * CCIF SRAM (this is also what the U-Boot HS1 responder does). */
	for (i = 0; i < 64; i++)
		rt.feature_set[i] = readb(md->ccif_ap + CHDATA_MD_RT + 4 + i);
	rt.feature_set[1] = 0x10;
	rt.share_memory_support = 2;        /* MULTI_MD_MPU_SUPPORT */
	rt.ap_runtime_data_addr = AP_RT_ADDR_MD;
	rt.ap_runtime_data_size = RT_REGION_SIZE;
	rt.md_runtime_data_addr = MD_RT_ADDR_MD;
	rt.md_runtime_data_size = RT_REGION_SIZE;
	rt.noncached_mpu_start_addr = BANK4_NC_ADDR_MD;
	rt.noncached_mpu_total_size = BANK4_NC_SIZE;
	rt.cached_mpu_start_addr = BANK4_C_ADDR_MD;
	rt.cached_mpu_total_size = BANK4_C_SIZE;
	rt.tail_pattern = AP_FEATURE_QUERY_PATTERN;

	n = sizeof(rt) / 4;
	for (i = 0; i < n; i++)
		buf[i] = ((u32 *)&rt)[i];
	*words = n;
}

static void md1_snap(struct mtk_md1 *md, const char *tag)
{
	dev_info(md->dev,
		 "SNAP[%s] ap con=%08x busy=%08x tch=%08x rch=%08x ack=%08x | md con=%08x busy=%08x tch=%08x rch=%08x ack=%08x irq0=%08x irq1=%08x\n",
		 tag,
		 readl(md->ccif_ap + CCIF_AP_CON),
		 readl(md->ccif_ap + CCIF_AP_BUSY),
		 readl(md->ccif_ap + CCIF_AP_TCHNUM),
		 readl(md->ccif_ap + CCIF_AP_RCHNUM),
		 readl(md->ccif_ap + CCIF_AP_ACK),
		 readl(md->ccif_md + CCIF_AP_CON),
		 readl(md->ccif_md + CCIF_AP_BUSY),
		 readl(md->ccif_md + CCIF_AP_TCHNUM),
		 readl(md->ccif_md + CCIF_AP_RCHNUM),
		 readl(md->ccif_md + CCIF_AP_ACK),
		 readl(md->ccif_md + CCIF_AP_IRQ0),
		 readl(md->ccif_md + CCIF_AP_IRQ1));
	/* Phase 73 diagnostic: MD LISR marker (patched literal points the
	 * pccif0_irq0_mask enable store at CCIF SRAM +0xe0). */
	dev_info(md->dev, "MARK[%s] sram1e0=%08x sram1e4=%08x\n", tag,
		 readl(md->ccif_ap + CCIF_CHDATA + 0xe0),
		 readl(md->ccif_ap + CCIF_CHDATA + 0xe4));
}

static void md1_log_ee(struct mtk_md1 *md, const char *tag)
{
	char fp[64];
	int k;

	if (!md->mdss_dbg)
		return;
	for (k = 0; k < 63; k++)
		fp[k] = readb(md->mdss_dbg + 0x70 + k);
	fp[63] = 0;
	dev_info(md->dev, "EE[%s] ov=%08x cn=%u file='%s' line=%u lr=%08x\n",
		 tag, readl(md->mdss_dbg + 0x00), readl(md->mdss_dbg + 0x04),
		 fp, readl(md->mdss_dbg + 0x170),
		 readl(md->mdss_dbg + 0x180));
}

static void md1_handle_sram(struct mtk_md1 *md)
{
	u32 h[4], head, tail, rt[64];
	size_t n, i;

	mutex_lock(&md->ccci_sram_lock);
	md->sram_evt++;

	h[0] = readl(md->ccif_ap + CHDATA_DL_HDR + 0);
	h[1] = readl(md->ccif_ap + CHDATA_DL_HDR + 4);
	h[2] = readl(md->ccif_ap + CHDATA_DL_HDR + 8);
	h[3] = readl(md->ccif_ap + CHDATA_DL_HDR + 12);
	head = readl(md->ccif_ap + CHDATA_MD_RT);
	tail = readl(md->ccif_ap + CHDATA_MD_RT + 0x44);
	md->md_feat_head = head;
	md->md_feat_tail = tail;

	dev_info(md->dev,
		 "SRAM#%u dl=%08x %08x %08x %08x md_rt=%08x..%08x feats=%08x %08x %08x %08x\n",
		 md->sram_evt, h[0], h[1], h[2], h[3], head, tail,
		 readl(md->ccif_ap + CHDATA_MD_RT + 4),
		 readl(md->ccif_ap + CHDATA_MD_RT + 8),
		 readl(md->ccif_ap + CHDATA_MD_RT + 12),
		 readl(md->ccif_ap + CHDATA_MD_RT + 16));

	/* Phase 101: dump the full MD runtime-data region so the vendor
	 * feature table can be compared with ccci_md_prepare_runtime_data. */
	for (i = 0; i < 16; i += 4)
		dev_info(md->dev, "MDRT[%02x] %08x %08x %08x %08x\n",
			 0x10 + i * 4,
			 readl(md->ccif_ap + CHDATA_MD_RT + i * 4 + 0),
			 readl(md->ccif_ap + CHDATA_MD_RT + i * 4 + 4),
			 readl(md->ccif_ap + CHDATA_MD_RT + i * 4 + 8),
			 readl(md->ccif_ap + CHDATA_MD_RT + i * 4 + 12));

	if (head != MD_FEATURE_QUERY_PATTERN || tail != MD_FEATURE_QUERY_PATTERN) {
		dev_err(md->dev, "bad MD feature query pattern\n");
		goto out;
	}

	if (h[1] != MD_INIT_START_BOOT || h[3] != MD_INIT_CHK_ID) {
		dev_info(md->dev, "SRAM packet is not HS1 (data1=%#x reserved=%#x)\n",
			 h[1], h[3]);
		if (md->hs1_done) {
			md->hs2_cnt++;
			if (h[1] == MD_INIT_START_BOOT && h[3] != MD_INIT_CHK_ID)
				md->hs2_done = true;
		}
		goto out;
	}

	if (md->hs1_done) {
		dev_info(md->dev, "duplicate HS1\n");
		goto out;
	}

	md1_log_ee(md, "pre-resp");
	if (hs1_delay_ms > 0 && hs1_delay_ms <= 5000)
		msleep(hs1_delay_ms);
	md1_log_ee(md, "post-delay");

	md1_build_ap_rt(md, rt, &n);
	writel(0, md->ccif_ap + CHDATA_UP_HDR + 0);
	writel(172, md->ccif_ap + CHDATA_UP_HDR + 4);
	writel(CCCI_CONTROL_TX, md->ccif_ap + CHDATA_UP_HDR + 8);
	writel(MD_INIT_CHK_ID, md->ccif_ap + CHDATA_UP_HDR + 12);
	for (i = 0; i < n; i++)
		writel(rt[i], md->ccif_ap + CHDATA_AP_RT + i * 4);
	wmb();
	dev_info(md->dev, "AP rt: up_hdr=%08x %08x %08x %08x size=%zu\n",
		 readl(md->ccif_ap + CHDATA_UP_HDR + 0),
		 readl(md->ccif_ap + CHDATA_UP_HDR + 4),
		 readl(md->ccif_ap + CHDATA_UP_HDR + 8),
		 readl(md->ccif_ap + CHDATA_UP_HDR + 12), n * 4);

	if (md1_send_channel(md, D2H_SRAM)) {
		dev_err(md->dev, "H2D_SRAM send failed\n");
		goto out;
	}
	md->hs1_cnt++;
	md->hs1_done = true;
	md1_log_ee(md, "post-doorbell");
	dev_info(md->dev, "HS1 answered (H2D_SRAM)\n");
out:
	mutex_unlock(&md->ccci_sram_lock);
}

static void md1_start_work(struct work_struct *work)
{
	struct mtk_md1 *md = container_of(work, struct mtk_md1, start_work);
	struct arm_smccc_res res;
	u32 st;

	regmap_read(md->spm, SPM_PWR_STATUS, &st);
	dev_info(md->dev, "autostart: pwr_status=%#x\n", st);

	if (autostart != 2) {
		if (md1_ccif_start(md, false))
			return;
	} else {
		dev_info(md->dev, "autostart: let-go only (SRAM magic=%08x)\n",
			 readl(md->ccif_ap + CCIF_CHDATA + CCIF_SRAM_SIZE - 12));
	}

	/* Single let-go: the boot payload already did the BROM test power-on
	 * and MD_LK_BYPASS_BROM, exactly like the working bring-up path. */
	md->letgo_ns = ktime_get_ns();
	md1_smc(md, MD_POWER_CONFIG, MD_KERNEL_BOOT_UP, 0, &res);
	md->boot_status0 = res.a1;
	md->boot_status1 = res.a2;
	dev_info(md->dev, "autostart: let-go ret=%ld status=%08x/%08x slave=%ld\n",
		 res.a0, md->boot_status0, md->boot_status1, res.a3);
	/* The CCIF interrupt / poll will pick up HS1 immediately. */
}

static void md1_ccci_work(struct work_struct *work)
{
	struct mtk_md1 *md = container_of(work, struct mtk_md1, ccci_work);
	unsigned long flags;
	u32 rch;

	spin_lock_irqsave(&md->ccci_lock, flags);
	rch = md->ccci_pend;
	md->ccci_pend = 0;
	spin_unlock_irqrestore(&md->ccci_lock, flags);
	if (!rch)
		return;

	dev_info(md->dev, "CCCI work rch=%#x\n", rch);
	md1_snap(md, "work-pre");
	/* H2D_EXCEPTION_ACK: bare doorbell on channel 16, as the vendor
	 * ccci_hif_send_data(CCIF_HIF_ID, H2D_EXCEPTION_ACK) does. */
	if (rch & BIT(D2H_EXCEPTION_INIT)) {
		md->exp_cnt++;
		if (md1_send_channel(md, D2H_EXCEPTION_INIT))
			dev_err(md->dev, "H2D_EXCEPTION_ACK failed\n");
		else
			dev_info(md->dev, "D2H_EXCEPTION_INIT acked\n");
	}
	if (rch & BIT(D2H_SRAM)) {
		md1_handle_sram(md);
		md1_snap(md, "post-doorbell");
		if (snap_delay_ms > 0 && snap_delay_ms <= 1000) {
			msleep(snap_delay_ms);
			md1_snap(md, "post-delay");
		}
	}
	/*
	 * Any other D2H channel is a CCCI ring notification (q1..q8).
	 * The vendor AP ISR just ACKs it; the ring data itself has to be
	 * drained here, otherwise the MD sits on its Q1 request until the
	 * CCCI timeout.  The AP RF irq already cleared RCHNUM, so the
	 * delayed poll cannot see it.
	 */
	if (md->ccism && (rch & ~(BIT(D2H_SRAM) | BIT(D2H_EXCEPTION_INIT))))
		if (mtk_ccci_handle_rings(md->dev, md->ccism, md->ccif_ap,
					  &md->hs2_done) > 0)
			md->tx_pending = true;
}

static const u32 md1_ring_rx_kb[9] = { 80, 80, 40, 80, 20, 20, 64, 0, 8 };
static const u32 md1_ring_tx_kb[9] = { 128, 40, 8, 40, 20, 20, 64, 0, 8 };

static u32 md1_r32(void __iomem *b, u32 len, u32 pos)
{
	return readl(b + 40 + pos);
}

static u32 md1_next(u32 pos, u32 add, u32 len)
{
	pos += add;
	while (pos >= len)
		pos -= len;
	return pos;
}

static void md1_ccci_poll(struct work_struct *work)
{
	struct mtk_md1 *md = container_of(to_delayed_work(work),
					  struct mtk_md1, ccci_poll);
	u32 rch = readl(md->ccif_ap + CCIF_AP_RCHNUM);

	if (rch)
		mtk_ccci_handle_rings(md->dev, md->ccism, md->ccif_ap,
				     &md->hs2_done);
	if (rch && !md->trace_done) {
		md->trace_done = true;
		if (md->letgo_ns)
			dev_info(md->dev, "HS poll: rch=%#x after %llu ms\n", rch,
				 (ktime_get_ns() - md->letgo_ns) / 1000000ULL);
		if (md->mdss_dbg) {
			u32 ov = readl(md->mdss_dbg + 0x00);
			u32 cn = readl(md->mdss_dbg + 0x04);
			u32 off1 = readl(md->mdss_dbg + 0x0c);
			char nm[12];
			int k;
			for (k = 0; k < 11; k++)
				nm[k] = readb(md->mdss_dbg + 0x08 + k);
			nm[11] = 0;
			dev_info(md->dev, "EE overview=%#x core_num=%u name0='%s' off0=%#x\n",
				 ov, cn, nm, off1);
			if (ov == 0xab000002) {
				char fp[64];
				for (k = 0; k < 63; k++)
					fp[k] = readb(md->mdss_dbg + 0x70 + k);
				fp[63] = 0;
				dev_info(md->dev, "EE file='%s' line=%u lr=%#x\n",
					 fp, readl(md->mdss_dbg + 0x170),
					 readl(md->mdss_dbg + 0x180));
			}
		}
	}
	if (rch) {
		md->last_ack = rch;
		/*
		 * Phase 74: the CCIF ACK register is a plain bitmap, not
		 * write-1-to-clear.  The previous two-step write
		 * (rch & 0xffff, then rch & (0xffff << 15)) wrote 0 for
		 * every D2H channel below bit 15, i.e. it cleared the ACK
		 * again for ch1..ch14.  The MD then never saw its q1
		 * doorbell acknowledged and spun in the TX wait, so it
		 * never reached ccismc_init_phase2.  ACK all channels in
		 * one write.
		 */
		writel(rch & 0x00ffffffu, md->ccif_ap + CCIF_AP_ACK);
		spin_lock(&md->ccci_lock);
		md->ccci_pend |= rch;
		spin_unlock(&md->ccci_lock);
		schedule_work(&md->ccci_work);
	}
	if (!md->hs2_done && ++md->poll_ticks < 600) {
		/*
		 * Phase 78: prove whether the MD ever consumes the AP ring
		 * packet.  q1 TX read pointer is owned by the MD; if it stays
		 * 0 seconds after the write, the MD never polled the ring.
		 */
		if (md->tx_pending &&
		    (md->poll_ticks == 20 || md->poll_ticks == 50)) {
			void __iomem *q1 = md->ccism + 40 + (80 + 128) * 1024;

			dev_info(md->dev,
				 "TXCHK%s: q1 rd=%u wr=%u len=%u md_rch=%08x ap_start=%08x ap_busy=%08x\n",
				 md->poll_ticks == 20 ? "2s" : "5s",
				 readl(q1 + 20), readl(q1 + 24), readl(q1 + 28),
				 readl(md->ccif_md + CCIF_AP_RCHNUM),
				 readl(md->ccif_ap + 0x08),
				 readl(md->ccif_ap + CCIF_AP_BUSY));
		}
		schedule_delayed_work(&md->ccci_poll, msecs_to_jiffies(100));
	}
}

static ssize_t state_read(struct file *f, char __user *buf, size_t len,
			  loff_t *off)
{
	struct mtk_md1 *md = f->private_data;
	char *p = kzalloc(512, GFP_KERNEL);
	ssize_t ret;

	if (!p)
		return -ENOMEM;
	ret = scnprintf(p, 512,
			"hs1_done=%d hs2_done=%d hs1=%u hs2=%u exp=%u sram=%u ack=%#x md_head=%#x md_tail=%#x\n",
			md->hs1_done, md->hs2_done, md->hs1_cnt, md->hs2_cnt,
			md->exp_cnt, md->sram_evt, md->last_ack,
			md->md_feat_head, md->md_feat_tail);
	ret = simple_read_from_buffer(buf, len, off, p, ret);
	kfree(p);
	return ret;
}

static const struct file_operations state_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = state_read,
};

static irqreturn_t md1_ccif_irq(int irq, void *data)
{
	struct mtk_md1 *md = data;
	u32 rch = readl(md->ccif_ap + CCIF_AP_RCHNUM);

	md->last_rch = rch;
	if (rch && !md->trace_done) {
		md->trace_done = true;
		if (md->letgo_ns)
			dev_info(md->dev, "HS poll: rch=%#x after %llu ms\n", rch,
				 (ktime_get_ns() - md->letgo_ns) / 1000000ULL);
		if (md->mdss_dbg) {
			u32 ov = readl(md->mdss_dbg + 0x00);
			u32 cn = readl(md->mdss_dbg + 0x04);
			u32 off1 = readl(md->mdss_dbg + 0x0c);
			char nm[12];
			int k;
			for (k = 0; k < 11; k++)
				nm[k] = readb(md->mdss_dbg + 0x08 + k);
			nm[11] = 0;
			dev_info(md->dev, "EE overview=%#x core_num=%u name0='%s' off0=%#x\n",
				 ov, cn, nm, off1);
			if (ov == 0xab000002) {
				char fp[64];
				for (k = 0; k < 63; k++)
					fp[k] = readb(md->mdss_dbg + 0x70 + k);
				fp[63] = 0;
				dev_info(md->dev, "EE file='%s' line=%u lr=%#x\n",
					 fp, readl(md->mdss_dbg + 0x170),
					 readl(md->mdss_dbg + 0x180));
			}
		}
	}
	if (rch) {
		md->last_ack = rch;
		/*
		 * Phase 74: the CCIF ACK register is a plain bitmap, not
		 * write-1-to-clear.  The previous two-step write
		 * (rch & 0xffff, then rch & (0xffff << 15)) wrote 0 for
		 * every D2H channel below bit 15, i.e. it cleared the ACK
		 * again for ch1..ch14.  The MD then never saw its q1
		 * doorbell acknowledged and spun in the TX wait, so it
		 * never reached ccismc_init_phase2.  ACK all channels in
		 * one write.
		 */
		writel(rch & 0x00ffffffu, md->ccif_ap + CCIF_AP_ACK);
		spin_lock(&md->ccci_lock);
		md->ccci_pend |= rch;
		spin_unlock(&md->ccci_lock);
		schedule_work(&md->ccci_work);
	}
	dev_info_ratelimited(md->dev, "CCIF irq%d rch=%08x irq0=%08x irq1=%08x\n",
			     irq, rch, readl(md->ccif_ap + CCIF_AP_IRQ0),
			     readl(md->ccif_ap + CCIF_AP_IRQ1));
	wake_up_all(&md->hs_wq);
	return IRQ_HANDLED;
}

static int md1_wait_hs(struct mtk_md1 *md, unsigned int ms)
{
	unsigned int rch = 0;
	int i;

	if (wait_event_timeout(md->hs_wq, md->last_rch != 0,
			       msecs_to_jiffies(ms)))
		return 0;
	for (i = 0; i < ms; i += 10) {
		rch = readl(md->ccif_md + CCIF_AP_RCHNUM);
		if (rch) {
			md->last_rch = rch;
			return 0;
		}
		msleep(10);
	}
	return -ETIMEDOUT;
}

static int md1_boot(struct mtk_md1 *md)
{
	int ret;

	dev_info(md->dev, "=== MD1 boot sequence start ===\n");
	md1_dump(md, "pre");

	/*
	 * Faithful vendor md_cd_start() order:
	 *   LK already ran the BROM test and left the domain powered
	 *   (boot status 0x5443000c).  Linux then powers the domain off,
	 *   brings up CCIF clocks/rings, powers it on again, applies the
	 *   runtime MPU (not ported yet) and releases the firmware.
	 * Do NOT reset CCIF here: a reset pulse clears the LK boot args
	 * kept in CCIF SRAM and the next BROM start fails (0x53318005).
	 */
	md1_power_off(md);
	md1_dump(md, "off1");

	ret = md1_ccif_start(md, false);
	if (ret)
		return ret;
	md1_dump(md, "ccif");

	ret = md1_power_on(md);
	if (ret)
		return ret;
	md1_dump(md, "on2");

	ret = md1_let_go(md);
	md1_dump(md, "letgo");
	if (ret)
		return ret;

	ret = md1_wait_hs(md, 5000);
	dev_info(md->dev, "HS wait: %s (rch=%08x)\n",
		 ret ? "timeout" : "signalled", md->last_rch);
	md1_dump(md, "hs");
	return ret;
}

static ssize_t boot_write(struct file *f, const char __user *buf, size_t len,
			  loff_t *off)
{
	struct mtk_md1 *md = f->private_data;
	int ret = md1_boot(md);

	return ret ? ret : len;
}

static const struct file_operations boot_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = boot_write,
};

static ssize_t off_write(struct file *f, const char __user *buf, size_t len,
			 loff_t *off)
{
	struct mtk_md1 *md = f->private_data;

	md1_power_off(md);
	return len;
}

static const struct file_operations off_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = off_write,
};

static ssize_t ccif_write(struct file *f, const char __user *buf, size_t len,
			  loff_t *off)
{
	struct mtk_md1 *md = f->private_data;
	int ret = md1_ccif_start(md, true);

	return ret ? ret : len;
}

static const struct file_operations ccif_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = ccif_write,
};

static ssize_t letgo_write(struct file *f, const char __user *buf, size_t len,
			   loff_t *off)
{
	struct mtk_md1 *md = f->private_data;
	int ret = md1_let_go(md);

	return ret ? ret : len;
}

static const struct file_operations letgo_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = letgo_write,
};

static ssize_t trigger_write(struct file *f, const char __user *buf,
			     size_t len, loff_t *off)
{
	struct mtk_md1 *md = f->private_data;
	int ret = md1_trigger(md, H2D_EXCEPTION_ACK);

	return ret ? ret : len;
}

static const struct file_operations trigger_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = trigger_write,
};

static ssize_t trigger23_write(struct file *f, const char __user *buf,
			       size_t len, loff_t *off)
{
	struct mtk_md1 *md = f->private_data;
	int ret = md1_trigger(md, AP_MD_DATA_NOTIFY);

	return ret ? ret : len;
}

static const struct file_operations trigger23_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = trigger23_write,
};

static ssize_t triggerany_write(struct file *f, const char __user *buf,
				size_t len, loff_t *off)
{
	struct mtk_md1 *md = f->private_data;
	char kbuf[8] = { 0 };
	unsigned int ch;

	if (len > sizeof(kbuf) - 1)
		len = sizeof(kbuf) - 1;
	if (copy_from_user(kbuf, buf, len))
		return -EFAULT;
	if (kstrtouint(kbuf, 10, &ch) || ch > 31)
		return -EINVAL;
	md1_trigger(md, ch);
	return len;
}

static const struct file_operations triggerany_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = triggerany_write,
};

static ssize_t dump_write(struct file *f, const char __user *buf, size_t len,
			  loff_t *off)
{
	struct mtk_md1 *md = f->private_data;

	md1_dump(md, "manual");
	/* Phase 73: surface the MD exception record on demand. */
	md1_log_ee(md, "manual");
	return len;
}

static const struct file_operations dump_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = dump_write,
};

static int md1_probe(struct platform_device *pdev)
{
	struct mtk_md1 *md;
	struct resource *res;
	int ret;

	md = devm_kzalloc(&pdev->dev, sizeof(*md), GFP_KERNEL);
	if (!md)
		return -ENOMEM;
	md->dev = &pdev->dev;
	init_waitqueue_head(&md->hs_wq);
	spin_lock_init(&md->ccci_lock);
	mutex_init(&md->ccci_sram_lock);
	INIT_WORK(&md->ccci_work, md1_ccci_work);
	INIT_DELAYED_WORK(&md->ccci_poll, md1_ccci_poll);
	INIT_WORK(&md->start_work, md1_start_work);

	md->spm = syscon_regmap_lookup_by_phandle(pdev->dev.of_node,
						  "mediatek,spm");
	if (IS_ERR(md->spm))
		return dev_err_probe(&pdev->dev, PTR_ERR(md->spm),
				     "no SPM syscon\n");

	md->infra = syscon_regmap_lookup_by_phandle(pdev->dev.of_node,
						    "mediatek,infracfg");
	if (IS_ERR(md->infra)) {
		dev_info(&pdev->dev, "no INFRA_AO syscon, CCIF reset disabled\n");
		md->infra = NULL;
	}

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "mdss-dbg");
	if (res) {
		md->mdss_dbg = devm_ioremap_wc(&pdev->dev, res->start,
					       resource_size(res));
		if (IS_ERR(md->mdss_dbg))
			md->mdss_dbg = NULL;
	}
	dev_info(&pdev->dev, "probe: syscons ok mdss_dbg=%p\n", md->mdss_dbg);
	md->vmodem = devm_regulator_get(&pdev->dev, "vmodem");
	if (IS_ERR(md->vmodem))
		return dev_err_probe(&pdev->dev, PTR_ERR(md->vmodem),
				     "no vmodem\n");
	md->vsram = devm_regulator_get(&pdev->dev, "vsram");
	if (IS_ERR(md->vsram))
		return dev_err_probe(&pdev->dev, PTR_ERR(md->vsram),
				     "no vsram\n");

	md->ccif_ap = devm_platform_ioremap_resource_byname(pdev, "ap");
	if (IS_ERR(md->ccif_ap))
		return PTR_ERR(md->ccif_ap);
	md->ccif_md = devm_platform_ioremap_resource_byname(pdev, "md");
	if (IS_ERR(md->ccif_md))
		return PTR_ERR(md->ccif_md);

	dev_info(&pdev->dev, "probe: ap/md mapped, num_resources=%d\n",
		 pdev->num_resources);
	/* Enable the AP-side CCIF interrupt channels unconditionally: in the
	 * stock split U-Boot/LK initialises CCISM, so ccif_start() is not
	 * called by the driver, but the AP IRQ masks still have to be on or
	 * HS1/RPC are only seen by the 100 ms fallback poll. */
	writel(0x00ff0000, md->ccif_ap + CCIF_AP_IRQ1_MASK);
	writel(0x0000ffff, md->ccif_ap + CCIF_AP_IRQ0_MASK);
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "ccism");
	if (!res) {
		dev_err(&pdev->dev, "no ccism resource\n");
		return -EINVAL;
	}
	/*
	 * CCISM lives in no-map reserved memory; do not request the region,
	 * just map it write-combined like the vendor CCCI code does.
	 */
	md->ccism = devm_ioremap_wc(&pdev->dev, res->start,
				    resource_size(res));
	if (IS_ERR(md->ccism))
		return PTR_ERR(md->ccism);
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "ccism-exp");
	if (!res) {
		dev_err(&pdev->dev, "no ccism-exp resource\n");
		return -EINVAL;
	}
	md->ccism_exp = devm_ioremap_wc(&pdev->dev, res->start,
					resource_size(res));
	if (IS_ERR(md->ccism_exp))
		return PTR_ERR(md->ccism_exp);

	ret = devm_clk_bulk_get_all(&pdev->dev, &md->clks);
	if (ret < 0)
		dev_info(&pdev->dev, "no CCIF clocks in DT: %d\n", ret);
	else
		md->num_clks = ret;
	dev_info(&pdev->dev, "CCIF clocks: %d\n", md->num_clks);
	if (!autostart && md->num_clks > 0) {
		ret = clk_bulk_prepare_enable(md->num_clks, md->clks);
		if (ret)
			dev_warn(&pdev->dev, "CCIF clock enable failed: %d\n", ret);
		else
			md->clks_on = true;
	}

	md->irq0 = platform_get_irq_byname(pdev, "ccif0");
	if (md->irq0 > 0) {
		ret = devm_request_irq(&pdev->dev, md->irq0, md1_ccif_irq, 0,
				       "mtk-md1-ccif0", md);
		if (ret)
			dev_info(&pdev->dev, "IRQ0 %d request failed: %d\n",
				 md->irq0, ret);
	}
	md->irq1 = platform_get_irq_byname(pdev, "ccif1");
	if (md->irq1 > 0) {
		ret = devm_request_irq(&pdev->dev, md->irq1, md1_ccif_irq, 0,
				       "mtk-md1-ccif1", md);
		if (ret)
			dev_info(&pdev->dev, "IRQ1 %d request failed: %d\n",
				 md->irq1, ret);
	}

	platform_set_drvdata(pdev, md);
	md->debugfs = debugfs_create_dir("mtk_md1", NULL);
	debugfs_create_file("boot", 0200, md->debugfs, md, &boot_fops);
	debugfs_create_file("off", 0200, md->debugfs, md, &off_fops);
	debugfs_create_file("ccif", 0200, md->debugfs, md, &ccif_fops);
	debugfs_create_file("letgo", 0200, md->debugfs, md, &letgo_fops);
	debugfs_create_file("trigger", 0200, md->debugfs, md, &trigger_fops);
	debugfs_create_file("trigger23", 0200, md->debugfs, md, &trigger23_fops);
	debugfs_create_file("triggerany", 0200, md->debugfs, md, &triggerany_fops);
	debugfs_create_file("dump", 0200, md->debugfs, md, &dump_fops);
	debugfs_create_file("state", 0400, md->debugfs, md, &state_fops);

	schedule_delayed_work(&md->ccci_poll, msecs_to_jiffies(100));
	if (autostart)
		schedule_work(&md->start_work);
	mtk_ccci_init(&pdev->dev, md->ccism, md->ccif_ap);
	dev_info(&pdev->dev, "MT6789 MD1 ready (power=%d)\n", md->powered);
	return 0;
}

static void md1_remove(struct platform_device *pdev)
{
	struct mtk_md1 *md = platform_get_drvdata(pdev);

	cancel_work_sync(&md->start_work);
	cancel_delayed_work_sync(&md->ccci_poll);
	cancel_work_sync(&md->ccci_work);
	md1_ccif_stop(md);
	debugfs_remove_recursive(md->debugfs);
}

static const struct of_device_id md1_of_match[] = {
	{ .compatible = "mediatek,mt6789-md1" },
	{ }
};
MODULE_DEVICE_TABLE(of, md1_of_match);

static struct platform_driver md1_driver = {
	.probe = md1_probe,
	.remove = md1_remove,
	.driver = {
		.name = "mtk-md1",
		.of_match_table = md1_of_match,
	},
};
module_platform_driver(md1_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek MT6789 MD1 modem bring-up");
