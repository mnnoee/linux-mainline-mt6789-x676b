// SPDX-License-Identifier: GPL-2.0
/*
 * md_alive_probe - bisect the kernel boot to find the stage where the
 * preloaded MD1 stops servicing its CCIF receive path.
 *
 * At one chosen initcall level the probe serves the pending bootstrap
 * RPC from the CCISM queue exactly like the bootloader does:
 *   - read the request at rx.read (op_id at +0x18, length at +0x04),
 *   - write a matching reply into the TX ring and advance tx.write,
 *   - ring channel 1 and wait (3 ms) for the MD's ACK (AP BUSY clears).
 * ALIVE means the MD still services CCIF at that boot stage; the first
 * DEAD level is the stage that breaks it.
 *
 * Parameters:
 *   mdalive_level  0 = disabled (default), 1..10 = one stage,
 *                  -1 = every stage (walks the RPC chain)
 */
#include <linux/init.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/delay.h>
#include <asm/early_ioremap.h>

#define AP_CCIF_BASE	0x10209000
#define MD_CCIF_BASE	0x1020a000
#define CCIF_BUSY	0x04
#define CCIF_TCHNUM	0x0c
#define CCIF_ACK	0x14

/* CCISM ring q1 (deterministic, see the modem bring-up journal) */
#define Q1_BASE		0x8e85d028
#define Q1_RXRD		0x08
#define Q1_TXRD		0x14
#define Q1_TXWR		0x18
#define Q1_BUFSZ	0x14000

static int mdalive_level;
module_param(mdalive_level, int, 0444);

static const char *const md_level_names[] = {
	"early", "core", "postcore", "arch",
	"subsys", "fs", "device", "late",
	"setup_arch", "post_mm_init", "setup_arch_early",
};

#define MDALIVE_MAX_LEVEL 10

static inline u32 q1_rd(void __iomem *base, u32 off)
{
	return readl(base + off);
}

static void md_alive_probe_body(int level);
/* Results survive even when printk is not usable yet (setup_arch). */
static u32 md_alive_res[16];
static u32 md_snap[16];	/* early snapshot: MPU + clocks + SPM */

void md_alive_probe(int level)
{
	if (mdalive_level == 0 || level > MDALIVE_MAX_LEVEL)
		return;
	if (mdalive_level != -1 && mdalive_level != level + 1)
		return;
	md_alive_probe_body(level);
}

/* Used by arch/arm64/kernel/setup.c, before module params are parsed. */
void md_alive_probe_force(int level)
{
	if (level < 0 || level > MDALIVE_MAX_LEVEL)
		return;
	md_alive_probe_body(level);
}

static void md_alive_probe_body(int level)
{
	void __iomem *ap, *md, *hdr, *rxb, *txb;
	u32 busy, rdidx, wridx, off, plen, op, txw, i;
	int ok = 0, have = 0;

	/* setup_arch runs before vmalloc_init, so early_ioremap is needed
	 * for the earliest probe. */
	if (level >= 8) {
		ap = early_ioremap(AP_CCIF_BASE, 0x1000);
		md = early_ioremap(MD_CCIF_BASE, 0x1000);
	} else {
		ap = ioremap(AP_CCIF_BASE, 0x1000);
		md = ioremap(MD_CCIF_BASE, 0x1000);
	}
	md_alive_res[level] = 0xAAAAAAAAu;	/* body entered */
	hdr = (level >= 8) ? early_ioremap(Q1_BASE, 0x1000) :
			     ioremap(Q1_BASE, 0x1000);
	if (!ap || !md || !hdr) {
		md_alive_res[level] = 0xBBBBBBBBu;	/* ioremap failed */
		goto out;
	}

	rdidx = q1_rd(hdr, Q1_RXRD);
	wridx = q1_rd(hdr, 0x0c);
	if (rdidx == wridx) {
		md_alive_res[level] = 0xFFFFFFFFu;	/* no request */
		pr_err("MDALIVE %s: no pending RPC (rd=%u wr=%u)\n",
		       md_level_names[level], rdidx, wridx);
		goto out;
	}
	off = rdidx;
	if (off >= Q1_BUFSZ)
		off = 0;
	rxb = (level >= 8) ? early_ioremap(Q1_BASE + 0x20 + off, 0x100) :
			     ioremap(Q1_BASE + 0x20 + off, 0x40);
	txb = (level >= 8) ? early_ioremap(Q1_BASE + 0x20 + Q1_BUFSZ, 0x100) :
			     ioremap(Q1_BASE + 0x20 + Q1_BUFSZ, 0x40);
	if (!rxb || !txb) {
		if (rxb)
			(level >= 8) ? early_iounmap(rxb, 0x100) : iounmap(rxb);
		if (txb)
			(level >= 8) ? early_iounmap(txb, 0x100) : iounmap(txb);
		goto out;
	}
	plen = readl(rxb + 0x04);
	op = readl(rxb + 0x18);
	have = 1;

	txw = q1_rd(hdr, Q1_TXWR);
	if (txw + 0x38 > 0xa000)
		txw = 0;
	writel(0xAABBAABB, txb + 0x00);
	writel(0x28, txb + 0x04);
	writel(0, txb + 0x08);
	writel(0x28, txb + 0x0c);
	writel(0x80000021u, txb + 0x10);
	writel(0, txb + 0x14);
	writel(op | 0xFFFF0000u, txb + 0x18);
	writel(2, txb + 0x1c);
	writel(4, txb + 0x20);
	writel(1, txb + 0x24);
	writel(4, txb + 0x28);
	writel(1, txb + 0x2c);
	writel(0xCCDDEEFF, txb + 0x30);
	writel(0xCCDDEEFF, txb + 0x34);
	writel(txw + 0x38, hdr + Q1_TXWR);

	if (level >= 8) {
		early_iounmap(rxb, 0x100);
		early_iounmap(txb, 0x100);
	} else {
		iounmap(rxb);
		iounmap(txb);
	}

	busy = readl(ap + CCIF_BUSY);
	if (!(busy & 2)) {
		writel(2, ap + CCIF_BUSY);
		writel(1, ap + CCIF_TCHNUM);
	}
	/* The MD's bootstrap poll interval is unknown: give it 100 ms
	 * before declaring it dead. */
	for (i = 0; i < 2000; i++) {
		if (!(readl(ap + CCIF_BUSY) & 2)) {
			ok = 1;
			break;
		}
		udelay(50);
	}
	if (ok)
		writel(rdidx + ((plen + 0x10) & ~3u), hdr + Q1_RXRD);
	md_alive_res[level] = (ok ? 0x80000000u : 0) |
			      ((i & 0x7ffu) << 16) | (q1_rd(hdr, Q1_TXRD) & 0xffffu);
	if (level == 8) {
		void __iomem *mpu = early_ioremap(0x10226000, 0x1000);
		void __iomem *tc = early_ioremap(0x10000000, 0x1000);
		void __iomem *iao = early_ioremap(0x10001000, 0x1000);
		void __iomem *spm = early_ioremap(0x10006000, 0x1000);

		if (mpu) {
			md_snap[0] = readl(mpu + 0x100);
			md_snap[1] = readl(mpu + 0x110);
			md_snap[2] = readl(mpu + 0x140);
			md_snap[3] = readl(mpu + 0x148);
			early_iounmap(mpu, 0x1000);
		}
		if (tc) {
			md_snap[4] = readl(tc + 0x00);
			md_snap[5] = readl(tc + 0x10);
			md_snap[6] = readl(tc + 0x404);
			early_iounmap(tc, 0x1000);
		}
		if (iao) {
			md_snap[7] = readl(iao + 0x94);
			md_snap[8] = readl(iao + 0x88);
			early_iounmap(iao, 0x1000);
		}
		if (spm) {
			md_snap[9] = readl(spm + 0x300);
			md_snap[10] = readl(spm + 0x16c);
			md_snap[11] = readl(spm + 0x398);
			early_iounmap(spm, 0x1000);
		}
	}
	pr_err("MDALIVE %s: req op=%08x len=%u txw=%u -> %s after %uus (busy=%08x md_ack=%08x tx.rd=%08x)\n",
	       md_level_names[level], op, plen, txw, ok ? "ALIVE" : "DEAD", i,
	       readl(ap + CCIF_BUSY), readl(md + CCIF_ACK),
	       q1_rd(hdr, Q1_TXRD));
out:
	if (level >= 8) {
		if (ap)
			early_iounmap(ap, 0x1000);
		if (md)
			early_iounmap(md, 0x1000);
		if (hdr)
			early_iounmap(hdr, 0x1000);
	} else {
		if (ap)
			iounmap(ap);
		if (md)
			iounmap(md);
		if (hdr)
			iounmap(hdr);
	}
	if (!have && mdalive_level == level + 1)
		pr_err("MDALIVE %s: probe without request\n", md_level_names[level]);
}

static int __init p_early(void) { md_alive_probe(0); return 0; }
early_initcall(p_early);
static int __init p_core(void) { md_alive_probe(1); return 0; }
core_initcall(p_core);
static int __init p_postcore(void) { md_alive_probe(2); return 0; }
postcore_initcall(p_postcore);
static int __init p_arch(void) { md_alive_probe(3); return 0; }
arch_initcall(p_arch);
static int __init p_subsys(void) { md_alive_probe(4); return 0; }
subsys_initcall(p_subsys);
static int __init p_fs(void) { md_alive_probe(5); return 0; }
fs_initcall(p_fs);
static int __init p_device(void) { md_alive_probe(6); return 0; }
device_initcall(p_device);
static int __init p_late(void)
{
	int i;

	md_alive_probe(7);
	pr_err("MDALIVE snap: mpu %08x %08x %08x %08x tc %08x %08x %08x iao %08x %08x spm %08x %08x %08x",
	       md_snap[0], md_snap[1], md_snap[2], md_snap[3], md_snap[4],
	       md_snap[5], md_snap[6], md_snap[7], md_snap[8], md_snap[9],
	       md_snap[10], md_snap[11]);
	{
		char buf[192];
		int len = 0;

		len += snprintf(buf + len, sizeof(buf) - len,
			"MDALIVE results:");
		for (i = 0; i < 11; i++)
			len += snprintf(buf + len, sizeof(buf) - len,
				" %08x", md_alive_res[i]);
		pr_err("%s\n", buf);
	}
	return 0;
}
late_initcall(p_late);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MD1 CCIF liveness probe for boot bisection");
