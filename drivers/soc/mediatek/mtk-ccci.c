// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek CCCI core/ring/RPC vertical slice for MT6789.
 *
 * This is intentionally a small, mainline-native transport and RPC handler
 * built on top of the existing mtk-md1 CCIF owner.  It does not create a
 * second CCIF/IRQ owner and does not replace vendor protocol semantics.
 */
#include <linux/device.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/of.h>
#include <linux/gpio/consumer.h>
#include <linux/property.h>

static inline int mtk_ccci_of_get_named_gpio(struct device_node *np,
					     const char *name, int index)
{
	struct gpio_desc *desc;
	int gpio;

	desc = fwnode_gpiod_get_index(of_fwnode_handle(np), name, index,
				      GPIOD_ASIS, name);
	if (IS_ERR(desc))
		return PTR_ERR(desc);
	gpio = desc_to_gpio(desc);
	gpiod_put(desc);
	return gpio;
}
#define of_get_named_gpio(np, name, idx) mtk_ccci_of_get_named_gpio(np, name, idx)
#include <linux/gpio.h>

#include "mtk-ccci.h"

static int rpc_selftest;
module_param(rpc_selftest, int, 0644);
MODULE_PARM_DESC(rpc_selftest, "run RPC parser/serializer selftest at init");

static int ccci_tx_dump;
module_param(ccci_tx_dump, int, 0644);
MODULE_PARM_DESC(ccci_tx_dump, "dump q1 TX control and packet head after each write");

/*
 * Per-channel CCCI transmit sequence number, mirroring vendor
 * ccci_md_inc_tx_seq_num(): ccci_h->seq_num = seq_nums[OUT][channel]++.
 * While the MD is still in BOOT_WAITING_FOR_HS2 the vendor driver keeps
 * assert_bit set for CCCI_RPC_TX/CCCI_FS_TX; our bootstrap replies are
 * exactly that case, so assert_bit stays 1.
 */
#define CCCI_MAX_CH 64
static u16 ccci_tx_seq[CCCI_MAX_CH];
static bool ccci_tx_boot = true;

#define RBF_HEADER 0xEE0000EE
#define RBF_FOOTER 0xFF0000FF
#define PKG_HEADER 0xAABBAABB
#define PKG_FOOTER 0xCCDDEEFF

#define Q0_RX_KB 80
#define Q0_TX_KB 128
#define Q1_RX_KB 80
#define Q1_TX_KB 40

#define RING_CTL 8
#define RX_READ 0
#define RX_WRITE 4
#define RX_LEN 8
#define TX_READ 12
#define TX_WRITE 16
#define TX_LEN 20
#define RING_BUF 32

#define CCCI_HDR_SIZE 16
#define CCCI_RPC_RX 32
#define CCCI_RPC_TX 33
#define CCCI_FS_RX 14
#define CCCI_FS_TX 15

#define RPC_MAX_ARG 6
#define RPC_MAX_BUF 512
#define FS_NO_ERROR 0
#define FS_NO_OP (-1)
#define FS_PARAM_ERROR (-2)
#define FS_NO_MATCH (-4)
#define FS_FUNC_FAIL (-5)
#define FS_ERROR_RESERVED (-6)

struct ccci_hdr {
	u32 data0;
	u32 data1;
	u16 channel;
	u16 seq;
	u32 reserved;
} __packed;

static size_t q_off(int q)
{
	/* q0: 40 + 80K + 128K; q1 follows. */
	if (q == 0)
		return 0;
	return 40 + (Q0_RX_KB + Q0_TX_KB) * 1024;
}

static void ring_read_bytes(void __iomem *buf, u32 pos, u32 len, u32 total,
			    u8 *out)
{
	u32 i;

	for (i = 0; i < len; i++) {
		out[i] = readb(buf + ((pos + i) % total));
	}
}

static int ring_readable(struct device *dev, void __iomem *base, u32 *plen)
{
	u32 rr = readl(base + RING_CTL + RX_READ);
	u32 rw = readl(base + RING_CTL + RX_WRITE);
	u32 rl = readl(base + RING_CTL + RX_LEN);
	u32 size, footer_pos;
	u32 hdr[2] = { 0 }, footer[2] = { 0 };

	if (rl == 0) {
		dev_err(dev, "ring len zero\n");
		return -1;
	}
	size = rw >= rr ? rw - rr : rw + rl - rr;
	if (size < 8 + 8 + CCCI_HDR_SIZE)
		return 0;

	ring_read_bytes(base + RING_BUF, rr, 8, rl, (u8 *)hdr);
	if (hdr[0] != PKG_HEADER) {
		dev_warn(dev, "bad ring header %08x\n", hdr[0]);
		return -1;
	}
	*plen = hdr[1];
	if (*plen < CCCI_HDR_SIZE || *plen > rl) {
		dev_warn(dev, "bad pkg len %u\n", *plen);
		return -1;
	}
	{
		u32 pkg = 8 + *plen + 8;
		pkg = (pkg + 7) & ~7u;
		if (pkg > size)
			return 0;
		footer_pos = rr + pkg - 8;
		if (footer_pos >= rl)
			footer_pos -= rl;
		if (footer_pos >= rl)
			return -1;
		ring_read_bytes(base + RING_BUF, footer_pos, 8, rl,
				(u8 *)footer);
		if (footer[0] != PKG_FOOTER || footer[1] != PKG_FOOTER) {
			dev_warn(dev, "bad ring footer %08x %08x\n",
				 footer[0], footer[1]);
			return -1;
		}
	}
	return *plen;
}

static void ring_move_read(void __iomem *base, u32 plen)
{
	u32 rr = readl(base + RING_CTL + RX_READ);
	u32 rl = readl(base + RING_CTL + RX_LEN);
	u32 pkg = (8 + plen + 8 + 7) & ~7u;

	rr += pkg;
	if (rr >= rl)
		rr -= rl;
	writel(rr, base + RING_CTL + RX_READ);
}

static int ring_write(void __iomem *base, const u8 *data, u32 len)
{
	u32 rr = readl(base + RING_CTL + TX_READ);
	u32 rw = readl(base + RING_CTL + TX_WRITE);
	u32 rl = readl(base + RING_CTL + TX_LEN);
	u32 txbuf_off = RING_BUF + readl(base + RING_CTL + RX_LEN);
	u32 total = len + 8 + 8;
	u32 i, pos;

	total = (total + 7) & ~7u;
	if (len == 0 || rl == 0)
		return -1;

	{
		u32 free;
		if (rr == rw)
			free = rl - 1;
		else if (rr < rw)
			free = rl - rw - 1 + rr;
		else
			free = rr - rw - 1;
		if (total > free)
			return -1;
	}

	pos = rw;
	/* header */
	{
		u32 h[2] = { PKG_HEADER, len };
		for (i = 0; i < 8; i++)
			writeb(((u8 *)h)[i], base + txbuf_off +
			       ((pos + i) % rl));
	}
	pos = (pos + 8) % rl;
	for (i = 0; i < len; i++)
		writeb(data[i], base + txbuf_off + ((pos + i) % rl));
	pos = (pos + ((len + 7) & ~7u)) % rl;
	{
		u32 f[2] = { PKG_FOOTER, PKG_FOOTER };
		for (i = 0; i < 8; i++)
			writeb(((u8 *)f)[i], base + txbuf_off +
			       ((pos + i) % rl));
	}
	pos = (pos + 8) % rl;
	/* Packet body and metadata must reach DRAM before the write index
	 * is published (vendor: mb(); ringbuf->tx_control.write = write). */
	wmb();
	writel(pos, base + RING_CTL + TX_WRITE);
	wmb();
	/* Read back the published index: if a write-combined store were
	 * dropped the MD would poll an unchanged producer index forever. */
	if (readl(base + RING_CTL + TX_WRITE) != pos)
		pr_err("ccci: q1 TX write pointer lost (%u != %u)\n",
		       readl(base + RING_CTL + TX_WRITE), pos);
	return len;
}

static void send_doorbell(void __iomem *ccif_ap, u32 ch)
{
	u32 busy = readl(ccif_ap + 0x04);

	if (!(busy & (1u << ch))) {
		writel(1u << ch, ccif_ap + 0x04);
		writel(ch, ccif_ap + 0x0c);
	}
}

struct rpc_pkt {
	u32 len;
	u32 off;
};

static int rpc_parse(struct device *dev, u8 *buf, u32 plen,
		     struct rpc_pkt *pkt, u32 *op, u32 *pnum);
static int rpc_handle_op(struct device *dev, u8 *buf, u32 op,
			 struct rpc_pkt *pkt, u32 pnum, u32 *out);

static void mtk_ccci_selftest(struct device *dev)
{
	u8 buf[128];
	struct rpc_pkt pkt[RPC_MAX_ARG];
	struct ccci_hdr *h;
	u32 op, pnum, vals[RPC_MAX_ARG];
	const char *name = "GPIO_SIM1_HOT_PLUG";
	int n, ret;

	memset(buf, 0, sizeof(buf));
	h = (struct ccci_hdr *)buf;
	h->channel = CCCI_RPC_RX;
	h->data1 = 16 + 8 + 4 + 20;
	*(u32 *)(buf + 16) = 0x4002;
	*(u32 *)(buf + 20) = 2;
	*(u32 *)(buf + 24) = strlen(name) + 1;
	memcpy(buf + 28, name, strlen(name) + 1);
	*(u32 *)(buf + 48) = 4;
	*(u32 *)(buf + 52) = 0;

	ret = rpc_parse(dev, buf, 64, pkt, &op, &pnum);
	dev_info(dev, "RPC selftest parse ret=%d op=%08x pnum=%u\n",
		 ret, op, pnum);
	if (!ret) {
		n = rpc_handle_op(dev, buf, op, pkt, pnum, vals);
		dev_info(dev, "RPC selftest handle nparam=%d v0=%d v1=%d\n",
			 n, (int)vals[0], (int)vals[1]);
	}

	/* malformed: para_num too large */
	*(u32 *)(buf + 20) = 99;
	ret = rpc_parse(dev, buf, 64, pkt, &op, &pnum);
	dev_info(dev, "RPC selftest malformed ret=%d (expect -1)\n", ret);
}

int mtk_ccci_init(struct device *dev, void __iomem *ccism,
		  void __iomem *ccif_ap)
{
	dev_info(dev, "CCCI core init: ccism=%p ccif=%p\n", ccism, ccif_ap);
	if (rpc_selftest)
		mtk_ccci_selftest(dev);
	return 0;
}

void mtk_ccci_exit(void)
{
}

static int rpc_parse(struct device *dev, u8 *buf, u32 plen,
		     struct rpc_pkt *pkt, u32 *op, u32 *pnum)
{
	u32 pos = CCCI_HDR_SIZE + 8;
	u32 n, i;

	if (plen < CCCI_HDR_SIZE + 8)
		return -1;
	*op = *(u32 *)(buf + CCCI_HDR_SIZE);
	n = *(u32 *)(buf + CCCI_HDR_SIZE + 4);
	if (n > RPC_MAX_ARG) {
		dev_warn(dev, "RPC too many args %u\n", n);
		return -1;
	}
	*pnum = n;
	for (i = 0; i < n; i++) {
		u32 len;

		if (pos + 4 > plen)
			return -1;
		len = *(u32 *)(buf + pos);
		pos += 4;
		if (pos + len > plen) {
			dev_warn(dev, "RPC arg %u len %u overflow\n", i, len);
			return -1;
		}
		pkt[i].len = len;
		pkt[i].off = pos;
		pos += (len + 3) & ~3u;
	}
	return 0;
}

static int rpc_md_gpio_num(struct device *dev, const char *name, u32 len)
{
	struct device_node *np;
	char *buf;
	u32 md_view = 0;
	int gpio, ret = -1;

	np = of_find_compatible_node(NULL, NULL, "mediatek,gpio_usage_mapping");
	if (!np)
		return -1;
	buf = kstrndup(name, len, GFP_ATOMIC);
	if (!buf) {
		of_node_put(np);
		return -1;
	}
	gpio = of_get_named_gpio(np, buf, 0);
	if (gpio >= 0 && !of_property_read_u32_index(np, buf, 1, &md_view))
		ret = (int)md_view;
	dev_info(dev, "RPC gpio '%s' -> gpio=%d md_view=%d ret=%d\n",
		 buf, gpio, md_view, ret);
	kfree(buf);
	of_node_put(np);
	return ret;
}

static int rpc_handle_op(struct device *dev, u8 *buf, u32 op,
			 struct rpc_pkt *pkt, u32 pnum, u32 *out)
{
	u32 tmp = (u32)FS_NO_OP;

	switch (op) {
	case 0x4002: /* IPC_RPC_GET_GPIO_NUM */
		if (pnum >= 1 && pkt[0].len > 0) {
			int n = rpc_md_gpio_num(dev, (char *)(buf + pkt[0].off),
						pkt[0].len);
			tmp = (n < 0) ? (u32)FS_FUNC_FAIL : (u32)n;
		} else {
			tmp = (u32)FS_PARAM_ERROR;
		}
		out[0] = tmp;
		out[1] = tmp;
		return 2;
	case 0x4001: /* TDD EINT NUM */
	case 0x4004: /* ADC NUM */
		tmp = (u32)FS_FUNC_FAIL;
		out[0] = tmp;
		return 1;
	case 0x4003: /* GET_GPIO_VAL */
		if (pnum >= 1 && pkt[0].len == 4) {
			u32 num = *(u32 *)(buf + pkt[0].off);
			int v = gpio_get_value(num);
			tmp = (v < 0) ? (u32)FS_FUNC_FAIL : (u32)v;
		}
		out[0] = tmp;
		out[1] = tmp;
		return 2;
	case 0x4007: /* GET_ADC_VAL */
		tmp = (u32)FS_FUNC_FAIL;
		out[0] = tmp;
		out[1] = tmp;
		return 2;
	case 0x4005: /* GPIO_ADC */
	case 0x4006: /* EINT_ATTR */
	case 0x4008: /* EMI CLK TYPE */
	case 0x400e: /* DTSI */
		tmp = (u32)FS_FUNC_FAIL;
		out[0] = tmp;
		return 1;
	default:
		dev_info(dev, "RPC unknown op=%08x params=%u -> FS_NO_OP\n",
			 op, pnum);
		out[0] = (u32)FS_NO_OP;
		return 1;
	}
}

static void ccci_dump_tx(struct device *dev, void __iomem *base, u32 len)
{
	u32 rd, wr, rl, txbuf, i, pos;

	if (!ccci_tx_dump)
		return;
	rd = readl(base + RING_CTL + TX_READ);
	wr = readl(base + RING_CTL + TX_WRITE);
	rl = readl(base + RING_CTL + TX_LEN);
	txbuf = RING_BUF + readl(base + RING_CTL + RX_LEN);
	dev_info(dev, "CCCI q1 TX ctl: rd=%u wr=%u len=%u pkt=%u\n",
		 rd, wr, rl, len);
	if (!rl)
		return;
	/* The packet we just queued begins at rd: the MD has not read it. */
	pos = rd;
	for (i = 0; i < 4; i++) {
		dev_info(dev, "CCCI q1 TX w%u @%u: %08x\n", i, pos,
			 readl(base + txbuf + pos));
		pos = (pos + 4) % rl;
	}
}

static int ccci_handle_rpc(struct device *dev, void __iomem *ring,
			   struct ccci_hdr *hdr, u8 *buf, u32 plen)
{
	struct rpc_pkt pkt[RPC_MAX_ARG];
	u32 op, pnum, vals[RPC_MAX_ARG];
	u8 *out;
	u32 pos, i, pkt_size, hseq;
	int nparam, ret;

	if (rpc_parse(dev, buf, plen, pkt, &op, &pnum))
		return -1;

	nparam = rpc_handle_op(dev, buf, op, pkt, pnum, vals);
	if (nparam <= 0)
		return -1;

	out = kmalloc(RPC_MAX_BUF, GFP_ATOMIC);
	if (!out)
		return -1;
	memset(out, 0, RPC_MAX_BUF);

	/*
	 * Vendor CCCI: every TX packet carries a per-channel sequence number
	 * and the assert bit (ccci_md_inc_tx_seq_num()).  Copying the RX
	 * header's seq word, as the previous code did, leaves an arbitrary
	 * stale sequence in the reply.  While the MD is in
	 * BOOT_WAITING_FOR_HS2 the vendor driver sets assert_bit for
	 * CCCI_RPC_TX/CCCI_FS_TX; that is exactly our bootstrap case.
	 */
	hseq = (ccci_tx_boot ? 0x8000 : 0) |
	       (ccci_tx_seq[CCCI_RPC_TX]++ & 0x7fff);

	((struct ccci_hdr *)out)->data0 = hdr->data0;
	((struct ccci_hdr *)out)->channel = CCCI_RPC_TX;
	((struct ccci_hdr *)out)->seq = hseq;
	((struct ccci_hdr *)out)->reserved = hdr->reserved;

	pos = CCCI_HDR_SIZE;
	*(u32 *)(out + pos) = op | 0xFFFF0000u;
	pos += 4;
	*(u32 *)(out + pos) = nparam;
	pos += 4;
	for (i = 0; i < (u32)nparam; i++) {
		if (pos + 8 > RPC_MAX_BUF)
			goto fail;
		*(u32 *)(out + pos) = 4;
		pos += 4;
		*(u32 *)(out + pos) = vals[i];
		pos += 4;
	}
	pkt_size = pos;
	((struct ccci_hdr *)out)->data1 = pkt_size;

	ret = ring_write(ring, out, pkt_size);
	if (ret != (int)pkt_size) {
		dev_err(dev, "RPC TX ring write failed %d/%u\n", ret, pkt_size);
		goto fail;
	}
	ccci_dump_tx(dev, ring, pkt_size);
	kfree(out);
	dev_info(dev, "RPC reply op=%08x nparam=%d len=%u hdr=%08x %08x %08x %08x\n",
		 op, nparam, pkt_size, hdr->data0, pkt_size,
		 (u32)CCCI_RPC_TX | (hseq << 16), hdr->reserved);
	return 0;
fail:
	kfree(out);
	return -1;
}

int mtk_ccci_handle_rings(struct device *dev, void __iomem *ccism,
			  void __iomem *ccif_ap, bool *hs2_done)
{
	void __iomem *base;
	u32 plen;
	u8 *buf;
	struct ccci_hdr *hdr;
	int handled = 0;
	int guard;

	base = ccism + q_off(1);
	for (guard = 0; guard < 16; guard++) {
		plen = 0;
		if (ring_readable(dev, base, &plen) <= 0)
			break;

		buf = kmalloc(plen, GFP_ATOMIC);
		if (!buf)
			break;
		ring_read_bytes(base + RING_BUF, readl(base + RING_CTL + RX_READ) + 8,
				plen, readl(base + RING_CTL + RX_LEN), buf);
		/* ring_read_bytes above starts after CCIF header? It uses rr+8 position with total rl; yes. */
		hdr = (struct ccci_hdr *)buf;

		dev_info(dev, "CCCI RX q1: ch=%u res=%08x data1=%08x len=%u\n",
			 hdr->channel, hdr->reserved, hdr->data1, plen);

		if (hdr->channel == CCCI_RPC_RX) {
			if (ccci_handle_rpc(dev, base, hdr, buf, plen) == 0) {
				send_doorbell(ccif_ap, 1);
			} else {
				dev_err(dev, "CCCI RPC handling failed\n");
			}
		} else if (hdr->channel == 0 && hdr->data1 == 0 &&
			   hdr->reserved == 0) {
			if (hs2_done)
				*hs2_done = true;
			dev_info(dev, "CCCI HS2 detected\n");
		} else {
			dev_info(dev, "CCCI RX ch=%u not serviced yet\n",
				 hdr->channel);
		}

		ring_move_read(base, plen);
		kfree(buf);
		handled++;
	}

	if (handled)
		dev_info(dev, "CCCI handled %d ring packet(s)\n", handled);
	return handled;
}
