// SPDX-License-Identifier: GPL-2.0-only
/*
 * mtk_vcu - compilable skeleton of the kernelspace MT6789 VCU/VDEC driver.
 *
 * Phase 1 driver (proven on X676B/#205 and #206 with M4U/IOMMU): exposes
 * /dev/mtk-vcu (clean UAPI: GET/PUT_MSG, ALLOC/FREE_BUF, CACHE_*,
 * SET_CODEC) and /dev/vcu (vendor compatibility for v3avpud).
 *   - DT-bound platform device (compatible "mediatek,mt6789-vcu",
 *     reg-names VDEC_BASE/VDEC_SYS/VDEC_MISC, 4 clocks, IRQ, iommus and
 *     mediatek,larbs = <&larb4>)
 *   - power/clock/IRQ/LARB4 ownership, IOMMU-backed page-array buffers
 *   - char device /dev/mtk-vcu with GET/PUT message queues and buffer
 *     handles instead of debugfs poke/tx/last_put and raw PA/IOVA args
 *
 * The userspace side (v3avpud + libvpudv3a/libvcodecdrv_v3a) stays for
 * phase 1; a later V4L2 M2M frontend can translate V4L2 requests to the
 * same message transport (see docs/vcodec/KERNELSPACE_MIGRATION.md).
 *
 * Build (does not modify vcu_spike or the boot image):
 *   make -C /workdir/git/heliog99/src_linux/mtk_g99-mainline \
 *        M=/workdir/git/heliog99/temp/kernel_vcu ARCH=arm64 \
 *        CROSS_COMPILE=aarch64-linux-gnu- modules
 */
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/list.h>
#include <linux/iommu.h>
#include <linux/irq.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/delay.h>
#include <linux/pm_runtime.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#include "mtk_vcu_uapi.h"

struct mtk_vcu;
void mtk_vcu_kclear_irq(struct mtk_vcu *vcu);

#define MTK_VCU_MAX_BUFS	128
#define MTK_VCU_MAX_CLKS	4
#define MTK_VCU_IRQ_STS_OFF	0x250a4	/* VDEC_MISC + 0xa4 */
#define MTK_VCU_SYS_OFF		0x2f000
#define MTK_VCU_IRQ_DONE	0x10000
#define MTK_VCU_IRQ_CFG		0x11
#define MTK_VCU_IRQ_CLR		0x10
#define MTK_VCU_LARB_CON	0x2e380	/* LARB4 NON_SEC_CON ports */
#define MTK_VCU_SHMEM_SIZE	(512 * 1024)
#define MTK_VCU_SHMEM_ORDER	7
#define MTK_VCU_SRC_OFF		0x80000000UL
#define MTK_VCU_DST_OFF		0x88000000UL
#define MTK_VCU_REG_BASE	0x16000000UL
#define MTK_VCU_REG_SIZE	0x40000UL
#define MTK_VCU_VENC_BASE	0x17020000UL
#define MTK_VCU_VENC_SIZE	0x10000UL
#define MTK_VCU_VENC_C1_BASE	0x17820000UL
#define MTK_VCU_VENC_C1_SIZE	0x20000UL
#define MTK_VCU_MSG_RING	32

/* Vendor /dev/vcu ioctls (Phase 1 compatibility for v3avpud). */
#define VCU_PUT_IOCTL		0x40587600U
#define VCU_GET_IOCTL		0xc058760aU
#define VCU_LOG_GET_IOCTL	0x4404760bU
#define VCU_LOG_SET_IOCTL	0x4404760cU
#define VCU_GET_BUFFER_IOCTL	0xc0207601U
#define VCU_FREE_BUFFER_IOCTL	0xc0207602U
#define VCU_CACHE_GLOBAL_IOCTL	0xc0207603U
#define VCU_CACHE_FLUSH_IOCTL	0xc0207604U
#define VCU_CACHE_INVAL_IOCTL	0xc0207605U
#define VCU_GET_PAGE_IOCTL	0xc0207606U
#define VCU_SET_MODE_IOCTL	0x4010760dU

struct mtk_vcu_buf {
	bool used;
	u32 handle;
	u64 size;
	dma_addr_t iova;
	void *cpu_va;
	bool is_dma;		/* dma_alloc_attrs (CMA) */
	int order;		/* __get_free_pages order */
	struct page **pages;	/* non-NULL: IOMMU sg mapping */
	int npages;
	struct scatterlist *sgl;
	int map_nents;
	int map_count;
	bool released;
};

struct mtk_vcu_ext {
	struct list_head node;
	u64 iova;
	u64 size;
	struct page **pages;
	int npages;
	int map_count;
	bool dead;
};

struct mtk_vcu {
	struct device *dev;
	struct clk *clks[MTK_VCU_MAX_CLKS];
	void __iomem *base;		/* VDEC_BASE register window */
	void __iomem *misc;		/* VDEC_MISC window (IRQ status) */
	void __iomem *sys;		/* VDEC_SYS window */
	int irq;
	struct iommu_domain *iommu_dom;
	struct miscdevice miscdev;	/* /dev/mtk-vcu (clean UAPI) */
	struct miscdevice vcudev;	/* /dev/vcu (v3avpud compat) */
	struct mutex lock;		/* protects buffers and slots */
	struct mtk_vcu_buf bufs[MTK_VCU_MAX_BUFS];
	u32 next_handle;
	u32 codec_id;

	/* kernel->user / user->kernel message queues (phase 1 shim) */
	void *shmem;
	unsigned long shmem_pa;
	bool log_cfg_sent;
	wait_queue_head_t log_wq;
	spinlock_t q_lock;
	struct mtk_vcu_msg rx_msg;
	bool rx_pending;
	wait_queue_head_t rx_wq;
	struct mtk_vcu_msg put_ring[MTK_VCU_MSG_RING];
	u32 put_head;
	u32 put_tail;
	bool daemon_ready;
	wait_queue_head_t put_wq;
	struct list_head ext_list;

	/* decode-done interrupt */
	spinlock_t irq_lock;
	bool frame_done;
	wait_queue_head_t done_wq;

	/* power & session state */
	struct device *pm_dev;
	struct device *iommu_pm_dev;	/* held runtime-active for TLB flushes */
	struct device *cma_dev;		/* non-IOMMU CMA root device */
	bool own_iomap;
	int open_count;
	bool powered;
	bool need_reinit;
	u32 irq_count;
	u32 c007_count;
	u32 c007_ok;
	u32 c007_timeout;
};

static inline void mtk_vcu_dcache_clean(unsigned long start, unsigned long end)
{
	unsigned long a;

	asm volatile("dsb ishst" ::: "memory");
	for (a = start & ~63UL; a < end; a += 64)
		asm volatile("dc cvac, %0" :: "r"(a) : "memory");
	asm volatile("dsb ish" ::: "memory");
}

static inline void mtk_vcu_dcache_inval(unsigned long start, unsigned long end)
{
	unsigned long a;

	asm volatile("dsb ishst" ::: "memory");
	for (a = start & ~63UL; a < end; a += 64)
		asm volatile("dc ivac, %0" :: "r"(a) : "memory");
	asm volatile("dsb ish" ::: "memory");
}

/*
 * Allocate discontiguous pages and map them into one contiguous IOVA via
 * the device IOMMU default domain (proven Route B use_iommu=1 algorithm).
 */
static int mtk_vcu_alloc_buffer(struct mtk_vcu *vcu, struct mtk_vcu_buf_req *req)
{
	struct device *dev = vcu->dev;
	struct mtk_vcu_buf *b = NULL;
	struct page **pages;
	struct scatterlist *sgl;
	dma_addr_t iova;
	size_t size, off = 0;
	int npages, map_nents, i, ret = -ENOMEM;
	struct scatterlist *sg;

	if (!req->size || req->size > (64U << 20))
		return -EINVAL;
	size = PAGE_ALIGN(req->size);
	if (!vcu->iommu_dom) {
		void *va;
		phys_addr_t pa;
		bool is_dma = false;
		int order = 0;

		if (size > (1UL << 20)) {
			/* CMA: physically contiguous via dma-direct on a
			 * non-IOMMU root device (same as vcu_spike). */
			dma_addr_t dma_addr = 0;

			if (!vcu->cma_dev)
				return -ENODEV;
			va = dma_alloc_attrs(vcu->cma_dev, size, &dma_addr,
					     GFP_KERNEL | __GFP_ZERO, 0);
			if (!va)
				return -ENOMEM;
			pa = dma_addr;
			is_dma = true;
		} else {
			order = get_order(size);
			va = (void *)__get_free_pages(GFP_KERNEL | __GFP_ZERO |
						      __GFP_DMA32, order);
			if (!va)
				return -ENOMEM;
			pa = virt_to_phys(va);
		}
		mutex_lock(&vcu->lock);
		for (i = 0; i < MTK_VCU_MAX_BUFS; i++) {
			if (!vcu->bufs[i].used) {
				b = &vcu->bufs[i];
				memset(b, 0, sizeof(*b));
				b->used = true;
				b->handle = ++vcu->next_handle;
				b->size = size;
				b->iova = pa;
				b->cpu_va = va;
				b->is_dma = is_dma;
				b->order = order;
				break;
			}
		}
		mutex_unlock(&vcu->lock);
		if (!b) {
			if (is_dma)
				dma_free_attrs(vcu->cma_dev, size, va, pa, 0);
			else
				free_pages((unsigned long)va, order);
			return -ENOSPC;
		}
		req->iova = pa;
		req->handle = b->handle;
		return 0;
	}
	npages = size >> PAGE_SHIFT;
	pages = kvmalloc_array(npages, sizeof(*pages), GFP_KERNEL);
	if (!pages)
		return -ENOMEM;
	for (i = 0; i < npages; i++) {
		pages[i] = alloc_page(GFP_KERNEL | __GFP_ZERO | __GFP_DMA32);
		if (!pages[i])
			goto err_pages;
	}
	sgl = kvmalloc_array(npages, sizeof(*sgl), GFP_KERNEL);
	if (!sgl)
		goto err_pages;
	sg_init_table(sgl, npages);
	for (i = 0; i < npages; i++)
		sg_set_page(&sgl[i], pages[i], PAGE_SIZE, 0);
	map_nents = dma_map_sg(dev, sgl, npages, DMA_BIDIRECTIONAL);
	if (!map_nents) {
		kvfree(sgl);
		goto err_pages;
	}
	iova = sg_dma_address(&sgl[0]);
	for_each_sg(sgl, sg, map_nents, i) {
		if (sg_dma_address(sg) != iova + off || !sg_dma_len(sg)) {
			ret = -EINVAL;
			goto err_unmap;
		}
		off += sg_dma_len(sg);
	}
	if (off != size) {
		ret = -EIO;
		goto err_unmap;
	}

	mutex_lock(&vcu->lock);
	for (i = 0; i < MTK_VCU_MAX_BUFS; i++) {
		if (!vcu->bufs[i].used) {
			b = &vcu->bufs[i];
			memset(b, 0, sizeof(*b));
			b->used = true;
			b->handle = ++vcu->next_handle;
			b->size = size;
			b->iova = iova;
			b->pages = pages;
			b->npages = npages;
			b->sgl = sgl;
			b->map_nents = map_nents;
			break;
		}
	}
	mutex_unlock(&vcu->lock);
	if (!b) {
		ret = -ENOSPC;
		goto err_unmap;
	}
	req->iova = iova;
	req->handle = b->handle;
	return 0;

err_unmap:
	dma_unmap_sg(dev, sgl, npages, DMA_BIDIRECTIONAL);
	kvfree(sgl);
err_pages:
	for (i = 0; i < npages; i++)
		if (pages[i])
			put_page(pages[i]);
	kvfree(pages);
	return ret;
}

static void mtk_vcu_release_buf_pages(struct mtk_vcu *vcu, struct mtk_vcu_buf *b)
{
	int i;

	if (!b->pages) {
		if (b->is_dma)
			dma_free_attrs(vcu->cma_dev, b->size, b->cpu_va,
				       b->iova, 0);
		else if (b->cpu_va)
			free_pages((unsigned long)b->cpu_va, b->order);
		memset(b, 0, sizeof(*b));
		return;
	}
	dma_unmap_sg(vcu->dev, b->sgl, b->npages, DMA_BIDIRECTIONAL);
	for (i = 0; i < b->npages; i++)
		put_page(b->pages[i]);
	kvfree(b->sgl);
	kvfree(b->pages);
	memset(b, 0, sizeof(*b));
}

static void mtk_vcu_free_buffer(struct mtk_vcu *vcu, u32 handle)
{
	struct mtk_vcu_buf *b = NULL;
	struct mtk_vcu_buf copy;
	int i;

	mutex_lock(&vcu->lock);
	for (i = 0; i < MTK_VCU_MAX_BUFS; i++) {
		if (vcu->bufs[i].used && vcu->bufs[i].handle == handle) {
			b = &vcu->bufs[i];
			break;
		}
	}
	if (!b) {
		mutex_unlock(&vcu->lock);
		return;
	}
	if (b->map_count) {
		b->released = true;
		mutex_unlock(&vcu->lock);
		return;
	}
	copy = *b;
	memset(b, 0, sizeof(*b));
	mutex_unlock(&vcu->lock);
	mtk_vcu_release_buf_pages(vcu, &copy);
}

static void mtk_vcu_vma_open(struct vm_area_struct *vma)
{
	struct mtk_vcu_buf *b = vma->vm_private_data;
	struct mtk_vcu *vcu = vma->vm_file ? vma->vm_file->private_data : NULL;

	if (b && vcu) {
		mutex_lock(&vcu->lock);
		b->map_count++;
		mutex_unlock(&vcu->lock);
		try_module_get(THIS_MODULE);
	}
}

static void mtk_vcu_vma_close(struct vm_area_struct *vma)
{
	struct mtk_vcu_buf *b = vma->vm_private_data;
	struct mtk_vcu *vcu;
	struct mtk_vcu_buf copy;
	bool do_free = false;

	if (!b || !vma->vm_file)
		return;
	vcu = vma->vm_file->private_data;
	mutex_lock(&vcu->lock);
	if (b->map_count > 0)
		b->map_count--;
	if (b->released && b->map_count == 0) {
		copy = *b;
		memset(b, 0, sizeof(*b));
		do_free = true;
	}
	mutex_unlock(&vcu->lock);
	if (do_free)
		mtk_vcu_release_buf_pages(vcu, &copy);
	module_put(THIS_MODULE);
}

static const struct vm_operations_struct mtk_vcu_vm_ops = {
	.open = mtk_vcu_vma_open,
	.close = mtk_vcu_vma_close,
};

/* Cache op by handle: iterate the buffer's pages, never trust raw PA/IOVA. */
static void mtk_vcu_cache_op(struct mtk_vcu *vcu,
			     const struct mtk_vcu_cache_req *req, bool clean)
{
	struct mtk_vcu_buf *b = NULL;
	size_t off, left;
	int i;

	mutex_lock(&vcu->lock);
	for (i = 0; i < MTK_VCU_MAX_BUFS; i++) {
		if (vcu->bufs[i].used && vcu->bufs[i].handle == req->handle) {
			b = &vcu->bufs[i];
			break;
		}
	}
	if (!b || req->offset >= b->size) {
		mutex_unlock(&vcu->lock);
		return;
	}
	off = req->offset;
	left = min_t(u64, req->size, b->size - off);
	if (!b->pages) {
		/* Non-IOMMU: iova is the physical address; use the direct map
		 * (same as vcu_spike's phys_to_virt) for cache maintenance. */
		unsigned long va = (unsigned long)phys_to_virt(b->iova + off);

		if (clean)
			mtk_vcu_dcache_clean(va, va + left);
		else
			mtk_vcu_dcache_inval(va, va + left);
		mutex_unlock(&vcu->lock);
		return;
	}
	while (left) {
		size_t pidx = off >> PAGE_SHIFT;
		size_t poff = off & ~PAGE_MASK;
		size_t chunk = min_t(size_t, left, PAGE_SIZE - poff);
		unsigned long va = (unsigned long)page_address(b->pages[pidx]) + poff;

		if (clean)
			mtk_vcu_dcache_clean(va, va + chunk);
		else
			mtk_vcu_dcache_inval(va, va + chunk);
		off += chunk;
		left -= chunk;
	}
	mutex_unlock(&vcu->lock);
}

static int mtk_vcu_wait_irq(struct mtk_vcu *vcu)
{
	unsigned long flags;
	long ret;

	ret = wait_event_interruptible_timeout(vcu->done_wq,
					       READ_ONCE(vcu->frame_done),
					       msecs_to_jiffies(500));
	spin_lock_irqsave(&vcu->irq_lock, flags);
	vcu->c007_count++;
	if (vcu->frame_done) {
		vcu->frame_done = false;
		vcu->c007_ok++;
		spin_unlock_irqrestore(&vcu->irq_lock, flags);
		return 0;
	}
	vcu->c007_timeout++;
	spin_unlock_irqrestore(&vcu->irq_lock, flags);
	return ret < 0 ? ret : -ETIMEDOUT;
}

static void mtk_vcu_power_off(struct mtk_vcu *vcu)
{
	int i;

	if (!vcu->powered)
		return;
	/* Vendor mtk_vdec_hw_break(): put VDEC into debug-break state
	 * before gating clocks/powering the domain off. */
	{
		void __iomem *vld = ioremap(0x16020000, 0x1000);

		if (vld && vcu->misc) {
			u32 st = 0;

			writel(readl(vcu->misc + 0x100) | 0x1,
			       vcu->misc + 0x100);
			for (i = 0; i < 2000; i++) {
				st = readl(vcu->misc + 0x104);
				if ((st & 0x11) == 0x11)
					break;
				udelay(10);
			}
			writel(0x1, vld + 0x108);
			writel(0x0, vld + 0x108);
		}
		if (vld)
			iounmap(vld);
	}
	for (i = MTK_VCU_MAX_CLKS - 1; i >= 0; i--) {
		if (vcu->clks[i])
			clk_disable_unprepare(vcu->clks[i]);
	}
	pm_runtime_put_sync(vcu->pm_dev ? vcu->pm_dev : vcu->dev);
	vcu->powered = false;
}

static int mtk_vcu_power_on(struct mtk_vcu *vcu)
{
	struct device *pmdev = vcu->pm_dev ? vcu->pm_dev : vcu->dev;
	struct clk *parent;
	int i, ret;

	if (vcu->powered)
		return 0;
	ret = pm_runtime_get_sync(pmdev);
	if (ret < 0) {
		pm_runtime_put_noidle(pmdev);
		return ret;
	}
	for (i = 0; i < MTK_VCU_MAX_CLKS; i++) {
		if (!vcu->clks[i])
			continue;
		ret = clk_prepare_enable(vcu->clks[i]);
		if (ret)
			dev_warn(vcu->dev, "clk[%d] enable failed: %d\n", i, ret);
	}
	if (vcu->clks[0]) {
		parent = clk_get_parent(vcu->clks[0]);
		if (parent) {
			/* clk_get_parent() returns a borrowed reference. */
			ret = clk_set_rate(parent, 546000000);
			if (ret)
				dev_warn(vcu->dev, "vdec_sel 546M failed: %d\n", ret);
		}
	}
	{
		void __iomem *larb4 = ioremap(0x1602e000, 0x1000);
		u32 val = vcu->iommu_dom ? 0x1 : 0x0; /* bit0 = F_MMU_EN */

		if (larb4) {
			for (i = 0; i < 14; i++)
				writel(val, larb4 + 0x380 + i * 4);
			iounmap(larb4);
			dev_info(vcu->dev,
				 "LARB4 NON_SEC_CON ports 0..13 = %#x\n", val);
		}
	}
	/* Let clocks/power domain settle before the first register access. */
	msleep(10);
	vcu->powered = true;
	vcu->need_reinit = false;
	dev_info(vcu->dev, "power_on: sys0=%#x sys8=%#x iommu=%d\n",
		 readl(vcu->sys), readl(vcu->sys + 8), !!vcu->iommu_dom);
	return 0;
}

static void mtk_vcu_reinit(struct mtk_vcu *vcu)
{
	unsigned long flags;
	u32 st;

	mtk_vcu_power_off(vcu);
	/* Let the power domain drop before re-enabling it. */
	usleep_range(2000, 3000);
	if (mtk_vcu_power_on(vcu))
		return;
	st = readl(vcu->misc + (MTK_VCU_IRQ_STS_OFF - 0x25000));
	writel(st | MTK_VCU_IRQ_CFG, vcu->misc + (MTK_VCU_IRQ_STS_OFF - 0x25000));
	writel(st & ~MTK_VCU_IRQ_CLR, vcu->misc + (MTK_VCU_IRQ_STS_OFF - 0x25000));
	spin_lock_irqsave(&vcu->irq_lock, flags);
	vcu->frame_done = false;
	spin_unlock_irqrestore(&vcu->irq_lock, flags);
}

static irqreturn_t mtk_vcu_irq(int irq, void *data)
{
	struct mtk_vcu *vcu = data;
	u32 st;

	st = readl(vcu->misc + (MTK_VCU_IRQ_STS_OFF - 0x25000));
	writel(st | MTK_VCU_IRQ_CFG, vcu->misc + (MTK_VCU_IRQ_STS_OFF - 0x25000));
	writel(st & ~MTK_VCU_IRQ_CLR, vcu->misc + (MTK_VCU_IRQ_STS_OFF - 0x25000));
	if (st & MTK_VCU_IRQ_DONE) {
		spin_lock(&vcu->irq_lock);
		vcu->frame_done = true;
		vcu->irq_count++;
		spin_unlock(&vcu->irq_lock);
		wake_up_interruptible(&vcu->done_wq);
		return IRQ_HANDLED;
	}
	return IRQ_HANDLED;
}

static long mtk_vcu_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct mtk_vcu *vcu = file->private_data;
	struct mtk_vcu_buf_req breq;
	struct mtk_vcu_cache_req creq;
	struct mtk_vcu_frame_req freq;
	struct mtk_vcu_msg msg;
	unsigned long flags;
	int ret = 0;

	switch (cmd) {
	case VCU_GET_IOCTL:
		/* Daemon side: dequeue a message queued by the controller. */
		if (wait_event_interruptible(vcu->rx_wq, vcu->rx_pending))
			return -ERESTARTSYS;
		spin_lock_irqsave(&vcu->q_lock, flags);
		msg = vcu->rx_msg;
		vcu->rx_pending = false;
		spin_unlock_irqrestore(&vcu->q_lock, flags);
		return copy_to_user((void __user *)arg, &msg, sizeof(msg)) ?
		       -EFAULT : 0;
	case MTK_VCU_IOC_GET_MSG:
		/* Controller side: dequeue a reply emitted by the daemon. */
		spin_lock_irqsave(&vcu->q_lock, flags);
		if (vcu->put_head == vcu->put_tail) {
			spin_unlock_irqrestore(&vcu->q_lock, flags);
			return -EAGAIN;
		}
		msg = vcu->put_ring[vcu->put_head];
		vcu->put_head = (vcu->put_head + 1) % MTK_VCU_MSG_RING;
		spin_unlock_irqrestore(&vcu->q_lock, flags);
		return copy_to_user((void __user *)arg, &msg, sizeof(msg)) ?
		       -EFAULT : 0;
	case MTK_VCU_IOC_PUT_MSG:
		/* Controller side: enqueue a message for the daemon. */
		if (copy_from_user(&msg, (void __user *)arg, sizeof(msg)))
			return -EFAULT;
		spin_lock_irqsave(&vcu->q_lock, flags);
		vcu->rx_msg = msg;
		vcu->rx_pending = true;
		spin_unlock_irqrestore(&vcu->q_lock, flags);
		wake_up_interruptible(&vcu->rx_wq);
		return 0;
	case VCU_PUT_IOCTL: {
		bool notify = true;

		/* Daemon side: emit a reply; c009/c007 need an answer. */
		if (copy_from_user(&msg, (void __user *)arg, sizeof(msg)))
			return -EFAULT;
		if (msg.w[0] > 2)
			dev_info(vcu->dev, "VENC PUT id=%u len=%u w2=%#x w3=%#x w4=%#x w8=%#x\n",
				 msg.w[0], msg.w[1], msg.w[2], msg.w[3], msg.w[4], msg.w[8]);
		if (msg.w[2] == 0xc009) {
			msg.w[4] = (msg.w[8] == vcu->codec_id) ? 0 : 0xffffffff;
			notify = false;
		} else if (msg.w[2] == 0xc007) {
			msg.w[4] = mtk_vcu_wait_irq(vcu) ? 0xffffffff : 0;
			notify = false;
		} else if (msg.w[2] == 0xb003) {
			vcu->need_reinit = true;
		}
		if (notify) {
			u32 next;

			spin_lock_irqsave(&vcu->q_lock, flags);
			next = (vcu->put_tail + 1) % MTK_VCU_MSG_RING;
			if (next == vcu->put_head)
				vcu->put_head = (vcu->put_head + 1) % MTK_VCU_MSG_RING;
			vcu->put_ring[vcu->put_tail] = msg;
			vcu->put_tail = next;
			if (msg.w[0] == 0 && msg.w[1] == 0x1c)
				vcu->daemon_ready = true;
			spin_unlock_irqrestore(&vcu->q_lock, flags);
			wake_up_interruptible(&vcu->put_wq);
		}
		return copy_to_user((void __user *)arg, &msg, sizeof(msg)) ?
		       -EFAULT : 0;
	}
	case VCU_GET_BUFFER_IOCTL:
	case VCU_GET_PAGE_IOCTL: {
		u32 a[8];

		if (copy_from_user(a, (void __user *)arg, sizeof(a)))
			return -EFAULT;
		breq.size = (cmd == VCU_GET_PAGE_IOCTL && !a[2]) ? PAGE_SIZE : a[2];
		breq.iova = 0;
		breq.handle = 0;
		breq.flags = 0;
		ret = mtk_vcu_alloc_buffer(vcu, &breq);
		if (ret)
			return ret;
		a[0] = lower_32_bits(breq.iova);
		a[1] = upper_32_bits(breq.iova);
		if (cmd == VCU_GET_PAGE_IOCTL) {
			a[4] = lower_32_bits(breq.iova);
			a[5] = upper_32_bits(breq.iova);
		} else {
			a[4] = 0;
			a[5] = 0;
		}
		a[6] = breq.handle;
		a[7] = 0;
		return copy_to_user((void __user *)arg, a, sizeof(a)) ?
		       -EFAULT : 0;
	}
	case VCU_FREE_BUFFER_IOCTL: {
		u32 a[8];

		if (copy_from_user(a, (void __user *)arg, sizeof(a)))
			return -EFAULT;
		mtk_vcu_free_buffer(vcu, a[6]);
		return 0;
	}
	case VCU_CACHE_GLOBAL_IOCTL:
	case VCU_SET_MODE_IOCTL:
	case VCU_LOG_SET_IOCTL:
		return 0;
	case VCU_CACHE_FLUSH_IOCTL:
	case VCU_CACHE_INVAL_IOCTL: {
		u32 a[8];
		u64 addr;
		int i;

		if (copy_from_user(a, (void __user *)arg, sizeof(a)))
			return -EFAULT;
		addr = (u64)a[0] | ((u64)a[1] << 32);
		mutex_lock(&vcu->lock);
		for (i = 0; i < MTK_VCU_MAX_BUFS; i++) {
			struct mtk_vcu_buf *b = &vcu->bufs[i];

			if (b->used && addr >= b->iova && addr < b->iova + b->size) {
				creq.handle = b->handle;
				creq.offset = addr - b->iova;
				creq.size = a[2] ? a[2] : (b->size - creq.offset);
				mutex_unlock(&vcu->lock);
				mtk_vcu_cache_op(vcu, &creq,
						 cmd == VCU_CACHE_FLUSH_IOCTL);
				return 0;
			}
		}
		mutex_unlock(&vcu->lock);
		dev_info_ratelimited(vcu->dev,
				     "cache ioctl miss addr=%#llx size=%#x\n",
				     addr, a[2]);
		return 0;
	}
	case VCU_LOG_GET_IOCTL: {
		u8 lbuf[0x404];

		if (!vcu->log_cfg_sent) {
			memset(lbuf, 0, sizeof(lbuf));
			strscpy((char *)lbuf + 4,
				"-vpud_log 3 -codec_log 3 -internal_log 2",
				sizeof(lbuf) - 4);
			if (copy_to_user((void __user *)arg, lbuf, sizeof(lbuf)))
				return -EFAULT;
			vcu->log_cfg_sent = true;
			return 0;
		}
		wait_event_interruptible(vcu->log_wq, false);
		return -ERESTARTSYS;
	}
	case MTK_VCU_IOC_ALLOC_BUF:
		if (copy_from_user(&breq, (void __user *)arg, sizeof(breq)))
			return -EFAULT;
		ret = mtk_vcu_alloc_buffer(vcu, &breq);
		if (ret)
			return ret;
		return copy_to_user((void __user *)arg, &breq, sizeof(breq)) ?
		       -EFAULT : 0;
	case MTK_VCU_IOC_FREE_BUF:
		if (copy_from_user(&breq, (void __user *)arg, sizeof(breq)))
			return -EFAULT;
		mtk_vcu_free_buffer(vcu, breq.handle);
		return 0;
	case MTK_VCU_IOC_CACHE_FLUSH:
	case MTK_VCU_IOC_CACHE_INVAL:
		if (copy_from_user(&creq, (void __user *)arg, sizeof(creq)))
			return -EFAULT;
		mtk_vcu_cache_op(vcu, &creq, cmd == MTK_VCU_IOC_CACHE_FLUSH);
		return 0;
	case MTK_VCU_IOC_SET_CODEC:
		if (copy_from_user(&vcu->codec_id, (void __user *)arg,
				   sizeof(vcu->codec_id)))
			return -EFAULT;
		return 0;
	case MTK_VCU_IOC_WAIT_FRAME:
		/* TODO: fill mem_inst slot from buffer handles (replaces poke),
		 * send START to the IPI queue, wait for done_wq. */
		if (copy_from_user(&freq, (void __user *)arg, sizeof(freq)))
			return -EFAULT;
		return -ENOTSUPP;
	default:
		return -ENOTTY;
	}
}

static void mtk_vcu_ext_free(struct mtk_vcu_ext *e)
{
	int i;

	for (i = 0; i < e->npages; i++)
		put_page(e->pages[i]);
	kvfree(e->pages);
	kfree(e);
}

static void mtk_vcu_ext_vma_open(struct vm_area_struct *vma)
{
	struct mtk_vcu_ext *e = vma->vm_private_data;
	struct mtk_vcu *vcu = vma->vm_file->private_data;

	if (!e || !vcu)
		return;
	mutex_lock(&vcu->lock);
	e->map_count++;
	mutex_unlock(&vcu->lock);
	try_module_get(THIS_MODULE);
}

static void mtk_vcu_ext_vma_close(struct vm_area_struct *vma)
{
	struct mtk_vcu_ext *e = vma->vm_private_data;
	struct mtk_vcu *vcu = vma->vm_file->private_data;
	bool free = false;

	if (!e || !vcu)
		return;
	mutex_lock(&vcu->lock);
	if (e->map_count > 0)
		e->map_count--;
	if (e->dead && e->map_count == 0)
		free = true;
	mutex_unlock(&vcu->lock);
	if (free)
		mtk_vcu_ext_free(e);
	module_put(THIS_MODULE);
}

static const struct vm_operations_struct mtk_vcu_ext_vm_ops = {
	.open = mtk_vcu_ext_vma_open,
	.close = mtk_vcu_ext_vma_close,
};

static int mtk_vcu_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct mtk_vcu *vcu = file->private_data;
	unsigned long off = vma->vm_pgoff << PAGE_SHIFT;
	unsigned long size = vma->vm_end - vma->vm_start;
	struct mtk_vcu_buf *b = NULL;
	unsigned long pidx, np, num;
	int i;

	/* Vendor shmem window (0x80000000 / 0x88000000). */
	if (off == MTK_VCU_SRC_OFF || off == MTK_VCU_DST_OFF) {
		if (!vcu->shmem || size > MTK_VCU_SHMEM_SIZE)
			return -EINVAL;
		return remap_pfn_range(vma, vma->vm_start,
				       vcu->shmem_pa >> PAGE_SHIFT,
				       size, vma->vm_page_prot);
	}

	/* Vendor direct VDEC MMIO window (0x16000000, 0x40000). */
	if (off >= MTK_VCU_REG_BASE &&
	    off + size <= MTK_VCU_REG_BASE + MTK_VCU_REG_SIZE) {
		if (!vcu->powered)
			return -ENODEV;
		return remap_pfn_range(vma, vma->vm_start,
				       off >> PAGE_SHIFT, size,
				       pgprot_noncached(vma->vm_page_prot));
	}

	/* Vendor direct VENC MMIO windows (0x17020000/0x10000, 0x17820000/0x20000). */
	if ((off >= MTK_VCU_VENC_BASE &&
	     off + size <= MTK_VCU_VENC_BASE + MTK_VCU_VENC_SIZE) ||
	    (off >= MTK_VCU_VENC_C1_BASE &&
	     off + size <= MTK_VCU_VENC_C1_BASE + MTK_VCU_VENC_C1_SIZE)) {
		return remap_pfn_range(vma, vma->vm_start,
				       off >> PAGE_SHIFT, size,
				       pgprot_noncached(vma->vm_page_prot));
	}

	/* mmap offset is the IOVA returned by MTK_VCU_IOC_ALLOC_BUF or an
	 * external (V4L2 vb2) buffer registered with mtk_vcu_ext_register. */
	mutex_lock(&vcu->lock);
	for (i = 0; i < MTK_VCU_MAX_BUFS; i++) {
		struct mtk_vcu_buf *c = &vcu->bufs[i];

		if (c->used && off >= c->iova && off + size <= c->iova + c->size) {
			b = c;
			break;
		}
	}
	if (!b) {
		struct mtk_vcu_ext *e;

		list_for_each_entry(e, &vcu->ext_list, node) {
			if (!e->dead && off >= e->iova && off + size <= e->iova + e->size) {
				unsigned long pidx = (off - e->iova) >> PAGE_SHIFT;
				unsigned long np = size >> PAGE_SHIFT;
				unsigned long num = np;

				if ((off & ~PAGE_MASK) || (size & ~PAGE_MASK) ||
				    pidx + np > (unsigned long)e->npages) {
					mutex_unlock(&vcu->lock);
					return -EINVAL;
				}
				e->map_count++;
				if (vm_insert_pages(vma, vma->vm_start,
						    e->pages + pidx, &num) || num) {
					e->map_count--;
					mutex_unlock(&vcu->lock);
					return -EFAULT;
				}
				vma->vm_ops = &mtk_vcu_ext_vm_ops;
				vma->vm_private_data = e;
				try_module_get(THIS_MODULE);
				mutex_unlock(&vcu->lock);
				return 0;
			}
		}
		mutex_unlock(&vcu->lock);
		return -EINVAL;
	}
	if (b->pages) {
		pidx = (off - b->iova) >> PAGE_SHIFT;
		np = PAGE_ALIGN(size) >> PAGE_SHIFT;
		if (pidx + np > (unsigned long)b->npages) {
			mutex_unlock(&vcu->lock);
			return -EINVAL;
		}
		b->map_count++;
		num = np;
		/* vm_insert_pages maps the page array into the VMA (WB, VM_MIXEDMAP). */
		if (vm_insert_pages(vma, vma->vm_start, b->pages + pidx, &num) || num) {
			b->map_count--;
			mutex_unlock(&vcu->lock);
			return -EFAULT;
		}
	} else {
		unsigned long pfn = off >> PAGE_SHIFT;

		b->map_count++;
		if (remap_pfn_range(vma, vma->vm_start, pfn, size,
				    vma->vm_page_prot)) {
			b->map_count--;
			mutex_unlock(&vcu->lock);
			return -EFAULT;
		}
	}
	vma->vm_ops = &mtk_vcu_vm_ops;
	vma->vm_private_data = b;
	try_module_get(THIS_MODULE);
	mutex_unlock(&vcu->lock);
	return 0;
}

static struct mtk_vcu *mtk_vcu_inst;

static int mtk_vcu_open(struct inode *inode, struct file *file)
{
	struct miscdevice *mdev = file->private_data;
	struct mtk_vcu *vcu = mtk_vcu_inst;
	unsigned long flags;

	if (!vcu || (mdev != &vcu->miscdev && mdev != &vcu->vcudev))
		return -ENODEV;
	file->private_data = vcu;
	mutex_lock(&vcu->lock);
	if (vcu->open_count++ == 0) {
		if (vcu->need_reinit)
			mtk_vcu_reinit(vcu);
		else
			mtk_vcu_power_on(vcu);
		spin_lock_irqsave(&vcu->q_lock, flags);
		vcu->rx_pending = false;
		vcu->put_head = 0;
		vcu->put_tail = 0;
		vcu->daemon_ready = false;
		spin_unlock_irqrestore(&vcu->q_lock, flags);
	}
	mutex_unlock(&vcu->lock);
	return 0;
}

static int mtk_vcu_release(struct inode *inode, struct file *file)
{
	struct mtk_vcu *vcu = file->private_data;
	bool last = false;
	int i;

	mutex_lock(&vcu->lock);
	if (vcu->open_count > 0)
		vcu->open_count--;
	if (vcu->open_count == 0) {
		unsigned long flags;

		vcu->need_reinit = true;
		spin_lock_irqsave(&vcu->q_lock, flags);
		vcu->daemon_ready = false;
		spin_unlock_irqrestore(&vcu->q_lock, flags);
		last = true;
	}
	mutex_unlock(&vcu->lock);
	/* Free every buffer when the last user goes away (like vcu_spike);
	 * otherwise CMA leaks across codec sessions/tests. */
	if (last) {
		for (i = 0; i < MTK_VCU_MAX_BUFS; i++) {
			u32 handle = 0;

			mutex_lock(&vcu->lock);
			if (vcu->bufs[i].used)
				handle = vcu->bufs[i].handle;
			mutex_unlock(&vcu->lock);
			if (handle)
				mtk_vcu_free_buffer(vcu, handle);
		}
	}
	return 0;
}

static const struct file_operations mtk_vcu_fops = {
	.owner		= THIS_MODULE,
	.open		= mtk_vcu_open,
	.release	= mtk_vcu_release,
	.unlocked_ioctl	= mtk_vcu_ioctl,
	.compat_ioctl	= mtk_vcu_ioctl,
	.mmap		= mtk_vcu_mmap,
	.llseek		= noop_llseek,
};

static int mtk_vcu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_vcu *vcu;
	bool compat_vcu_dma = dev->of_node &&
		of_device_is_compatible(dev->of_node, "x676b,vcu-dma");
	bool legacy_probe = !dev->of_node || compat_vcu_dma;
	int i, ret;

	vcu = devm_kzalloc(dev, sizeof(*vcu), GFP_KERNEL);
	if (!vcu)
		return -ENOMEM;
	vcu->dev = dev;
	vcu->pm_dev = dev;
	/* vb2_dma_sg can build sg segments larger than the 64 KiB default;
	 * the VDEC IOMMU region is contiguous 0..4 GiB. */
	dma_set_max_seg_size(dev, 0x1000000);
	mutex_init(&vcu->lock);
	spin_lock_init(&vcu->q_lock);
	spin_lock_init(&vcu->irq_lock);
	init_waitqueue_head(&vcu->rx_wq);
	init_waitqueue_head(&vcu->put_wq);
	INIT_LIST_HEAD(&vcu->ext_list);
	init_waitqueue_head(&vcu->done_wq);
	init_waitqueue_head(&vcu->log_wq);
	platform_set_drvdata(pdev, vcu);

	vcu->shmem = (void *)__get_free_pages(GFP_KERNEL | __GFP_ZERO,
					      MTK_VCU_SHMEM_ORDER);
	if (!vcu->shmem)
		return -ENOMEM;
	vcu->shmem_pa = virt_to_phys(vcu->shmem);

	if (legacy_probe) {
		struct device_node *np = of_find_compatible_node(NULL, NULL,
						"mediatek,mtk-vcodec-core");

		vcu->base = ioremap(0x16000000, 0x1000);
		vcu->misc = ioremap(0x16025000, 0x4000);
		vcu->sys = ioremap(0x1602f000, 0x1000);
		vcu->own_iomap = true;
		if (!vcu->base || !vcu->misc || !vcu->sys) {
			ret = -ENOMEM;
			of_node_put(np);
			goto err_iomap;
		}
		vcu->pm_dev = bus_find_device_by_name(&platform_bus_type, NULL,
						      "1602e000.smi");
		if (!vcu->pm_dev)
			vcu->pm_dev = dev;
		for (i = 0; i < MTK_VCU_MAX_CLKS && np; i++) {
			vcu->clks[i] = of_clk_get(np, i);
			if (IS_ERR(vcu->clks[i]))
				vcu->clks[i] = NULL;
		}
		vcu->irq = np ? of_irq_get(np, 0) : -ENODEV;
		of_node_put(np);
	} else {
		vcu->base = devm_platform_ioremap_resource_byname(pdev, "VDEC_BASE");
		if (IS_ERR(vcu->base))
			return PTR_ERR(vcu->base);
		vcu->misc = devm_platform_ioremap_resource_byname(pdev, "VDEC_MISC");
		if (IS_ERR(vcu->misc))
			return PTR_ERR(vcu->misc);
		vcu->sys = devm_platform_ioremap_resource_byname(pdev, "VDEC_SYS");
		if (IS_ERR(vcu->sys))
			return PTR_ERR(vcu->sys);

		/* Four VDEC clocks: vdec-sel, vdec-soc-vdec, vdec, vdec-top. */
		for (i = 0; i < MTK_VCU_MAX_CLKS; i++) {
			vcu->clks[i] = of_clk_get(dev->of_node, i);
			if (IS_ERR(vcu->clks[i])) {
				dev_warn(dev, "clock[%d] not described yet: %ld\n",
					 i, PTR_ERR(vcu->clks[i]));
				vcu->clks[i] = NULL;
			}
		}
		vcu->irq = platform_get_irq(pdev, 0);
	}
	if (vcu->irq < 0) {
		ret = vcu->irq;
		goto err_clks;
	}
	ret = request_irq(vcu->irq, mtk_vcu_irq, 0, "mtk_vcu", vcu);
	if (ret)
		goto err_clks;

	/* The IOMMU default domain is created from the DT "iommus" property. */
	vcu->iommu_dom = iommu_get_domain_for_dev(dev);
	if (!vcu->iommu_dom) {
		dev_warn(dev, "no IOMMU domain yet; buffers need iommus in DT\n");
		/* Non-IOMMU fallback: CMA allocations via dma-direct. */
		vcu->cma_dev = root_device_register("mtk_vcu_cma");
		if (IS_ERR(vcu->cma_dev)) {
			vcu->cma_dev = NULL;
		} else {
			vcu->cma_dev->coherent_dma_mask = DMA_BIT_MASK(32);
			vcu->cma_dev->dma_mask = &vcu->cma_dev->coherent_dma_mask;
		}
	}

	/*
	 * mtk_iommu_tlb_flush_range_sync() skips the TLB flush when the IOMMU
	 * device itself is runtime-suspended (pm_runtime_get_if_in_use() <= 0).
	 * vcu-dma has no runtime-PM consumer link to the IOMMU, so after a
	 * session frees DMA buffers and the next one reuses the same IOVAs,
	 * stale TLB entries point at the old physical pages and VDEC reads/
	 * writes the wrong memory (corrupted or zero frames, IOMMU faults).
	 * Keep the IOMMU runtime-active while mtk_vcu owns VDEC.
	 */
	if (vcu->iommu_dom) {
		struct device_node *inp =
			of_parse_phandle(dev->of_node, "iommus", 0);
		struct platform_device *ipdev =
			inp ? of_find_device_by_node(inp) : NULL;

		of_node_put(inp);
		if (ipdev) {
			ret = pm_runtime_get_sync(&ipdev->dev);
			if (ret < 0) {
				dev_warn(dev, "IOMMU runtime PM get failed %d\n",
					 ret);
				put_device(&ipdev->dev);
			} else {
				vcu->iommu_pm_dev = &ipdev->dev;
			}
		} else {
			dev_warn(dev, "IOMMU device not found for runtime PM\n");
		}
	}

	if (!legacy_probe)
		pm_runtime_enable(dev);

	vcu->miscdev.minor = MISC_DYNAMIC_MINOR;
	vcu->miscdev.name = "mtk-vcu";
	vcu->miscdev.fops = &mtk_vcu_fops;
	vcu->miscdev.parent = dev;
	ret = misc_register(&vcu->miscdev);
	if (ret)
		goto err_pm;
	vcu->vcudev.minor = MISC_DYNAMIC_MINOR;
	vcu->vcudev.name = "vcu";
	vcu->vcudev.fops = &mtk_vcu_fops;
	vcu->vcudev.parent = dev;
	ret = misc_register(&vcu->vcudev);
	if (ret) {
		misc_deregister(&vcu->miscdev);
		goto err_pm;
	}
	mtk_vcu_inst = vcu;
	dev_info(dev, "mtk-vcu probed (%s, IRQ %d, iommu=%p, pm_dev=%s)\n",
		 legacy_probe ? "legacy/fallback" : "mediatek,mt6789-vcu",
		 vcu->irq, vcu->iommu_dom, dev_name(vcu->pm_dev));
	return 0;

err_pm:
	if (vcu->iommu_pm_dev) {
		pm_runtime_put_sync(vcu->iommu_pm_dev);
		put_device(vcu->iommu_pm_dev);
		vcu->iommu_pm_dev = NULL;
	}
	if (vcu->cma_dev)
		root_device_unregister(vcu->cma_dev);
	if (!legacy_probe)
		pm_runtime_disable(dev);
	free_irq(vcu->irq, vcu);
err_clks:
	for (i = 0; i < MTK_VCU_MAX_CLKS; i++)
		if (vcu->clks[i])
			clk_put(vcu->clks[i]);
err_iomap:
	if (vcu->own_iomap) {
		if (vcu->base)
			iounmap(vcu->base);
		if (vcu->misc)
			iounmap(vcu->misc);
		if (vcu->sys)
			iounmap(vcu->sys);
		if (vcu->pm_dev && vcu->pm_dev != dev)
			put_device(vcu->pm_dev);
	}
	return ret;
}

static void mtk_vcu_remove(struct platform_device *pdev)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);
	int i;

	struct mtk_vcu_ext *e, *tmp;
	LIST_HEAD(ext_dead);

	mtk_vcu_inst = NULL;
	mutex_lock(&vcu->lock);
	list_for_each_entry_safe(e, tmp, &vcu->ext_list, node) {
		list_del_init(&e->node);
		if (!e->map_count)
			list_add_tail(&e->node, &ext_dead);
		else
			e->dead = true;
	}
	mutex_unlock(&vcu->lock);
	list_for_each_entry_safe(e, tmp, &ext_dead, node) {
		list_del_init(&e->node);
		mtk_vcu_ext_free(e);
	}
	misc_deregister(&vcu->vcudev);
	misc_deregister(&vcu->miscdev);
	free_irq(vcu->irq, vcu);
	wake_up_all(&vcu->rx_wq);
	wake_up_all(&vcu->put_wq);
	wake_up_all(&vcu->done_wq);
	wake_up_all(&vcu->log_wq);
	mtk_vcu_power_off(vcu);
	if (vcu->dev->of_node &&
	    !of_device_is_compatible(vcu->dev->of_node, "x676b,vcu-dma"))
		pm_runtime_disable(vcu->dev);
	for (i = 0; i < MTK_VCU_MAX_CLKS; i++) {
		if (vcu->clks[i]) {
			clk_put(vcu->clks[i]);
			vcu->clks[i] = NULL;
		}
	}
	for (i = 0; i < MTK_VCU_MAX_BUFS; i++) {
		if (vcu->bufs[i].used)
			mtk_vcu_free_buffer(vcu, vcu->bufs[i].handle);
	}
	if (vcu->cma_dev) {
		root_device_unregister(vcu->cma_dev);
		vcu->cma_dev = NULL;
	}
	if (vcu->iommu_pm_dev) {
		pm_runtime_put_sync(vcu->iommu_pm_dev);
		put_device(vcu->iommu_pm_dev);
		vcu->iommu_pm_dev = NULL;
	}
	if (vcu->own_iomap) {
		if (vcu->base)
			iounmap(vcu->base);
		if (vcu->misc)
			iounmap(vcu->misc);
		if (vcu->sys)
			iounmap(vcu->sys);
		if (vcu->pm_dev && vcu->pm_dev != vcu->dev)
			put_device(vcu->pm_dev);
	}
	if (vcu->shmem)
		free_pages((unsigned long)vcu->shmem, MTK_VCU_SHMEM_ORDER);
}


/* Exported kernel API prototypes. */
struct mtk_vcu *mtk_vcu_kget(void);
void mtk_vcu_kset_codec(struct mtk_vcu *vcu, u32 codec_id);
int mtk_vcu_kmsg_send(struct mtk_vcu *vcu, const struct mtk_vcu_msg *msg);
int mtk_vcu_kmsg_wait(struct mtk_vcu *vcu, struct mtk_vcu_msg *msg,
		      unsigned long timeout_ms);
void mtk_vcu_kmsg_flush(struct mtk_vcu *vcu);
int mtk_vcu_kwait_daemon(struct mtk_vcu *vcu, unsigned long timeout_ms);
void mtk_vcu_kpoke(struct mtk_vcu *vcu, u32 off, u32 val);
int mtk_vcu_kensure_power(struct mtk_vcu *vcu);
int mtk_vcu_kreset(struct mtk_vcu *vcu);
int mtk_vcu_kwait_irq(struct mtk_vcu *vcu);
int mtk_vcu_ext_register(struct mtk_vcu *vcu, struct sg_table *sgt,
			 u32 size, u64 *iova_out);
void mtk_vcu_ext_unregister(struct mtk_vcu *vcu, u64 iova);

/* ------------------------------------------------------------------ */
/* Kernel-internal API for the V4L2 M2M frontend (mtk_vcu_v4l2)       */
/* ------------------------------------------------------------------ */
struct mtk_vcu *mtk_vcu_kget(void)
{
	return READ_ONCE(mtk_vcu_inst);
}
EXPORT_SYMBOL_GPL(mtk_vcu_kget);

void mtk_vcu_kset_codec(struct mtk_vcu *vcu, u32 codec_id)
{
	WRITE_ONCE(vcu->codec_id, codec_id);
}
EXPORT_SYMBOL_GPL(mtk_vcu_kset_codec);

int mtk_vcu_kmsg_send(struct mtk_vcu *vcu, const struct mtk_vcu_msg *msg)
{
	unsigned long flags;

	spin_lock_irqsave(&vcu->q_lock, flags);
	vcu->rx_msg = *msg;
	vcu->rx_pending = true;
	spin_unlock_irqrestore(&vcu->q_lock, flags);
	wake_up_interruptible(&vcu->rx_wq);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_vcu_kmsg_send);

int mtk_vcu_kmsg_wait(struct mtk_vcu *vcu, struct mtk_vcu_msg *msg,
		      unsigned long timeout_ms)
{
	unsigned long flags;
	long ret;

	ret = wait_event_interruptible_timeout(vcu->put_wq,
			READ_ONCE(vcu->put_head) != READ_ONCE(vcu->put_tail),
			msecs_to_jiffies(timeout_ms));
	if (ret == 0)
		return -ETIMEDOUT;
	if (ret < 0)
		return -EINTR;
	spin_lock_irqsave(&vcu->q_lock, flags);
	if (vcu->put_head == vcu->put_tail) {
		spin_unlock_irqrestore(&vcu->q_lock, flags);
		return -ETIMEDOUT;
	}
	*msg = vcu->put_ring[vcu->put_head];
	vcu->put_head = (vcu->put_head + 1) % MTK_VCU_MSG_RING;
	spin_unlock_irqrestore(&vcu->q_lock, flags);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_vcu_kmsg_wait);

void mtk_vcu_kmsg_flush(struct mtk_vcu *vcu)
{
	unsigned long flags;

	spin_lock_irqsave(&vcu->q_lock, flags);
	vcu->put_head = 0;
	vcu->put_tail = 0;
	spin_unlock_irqrestore(&vcu->q_lock, flags);
}
EXPORT_SYMBOL_GPL(mtk_vcu_kmsg_flush);

int mtk_vcu_kwait_daemon(struct mtk_vcu *vcu, unsigned long timeout_ms)
{
	long ret;

	ret = wait_event_interruptible_timeout(vcu->put_wq,
			READ_ONCE(vcu->daemon_ready),
			msecs_to_jiffies(timeout_ms));
	if (ret == 0)
		return -ETIMEDOUT;
	if (ret < 0)
		return -EINTR;
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_vcu_kwait_daemon);

void mtk_vcu_kpoke(struct mtk_vcu *vcu, u32 off, u32 val)
{
	if (!vcu->shmem || off > MTK_VCU_SHMEM_SIZE - 4)
		return;
	WRITE_ONCE(*(u32 *)(vcu->shmem + off), val);
	smp_wmb();
}
EXPORT_SYMBOL_GPL(mtk_vcu_kpoke);

int mtk_vcu_kwait_irq(struct mtk_vcu *vcu)
{
	return mtk_vcu_wait_irq(vcu);
}
EXPORT_SYMBOL_GPL(mtk_vcu_kwait_irq);

void mtk_vcu_kclear_irq(struct mtk_vcu *vcu)
{
	unsigned long flags;
	u32 st;

	if (!vcu)
		return;
	st = readl(vcu->misc + (MTK_VCU_IRQ_STS_OFF - 0x25000));
	writel(st | MTK_VCU_IRQ_CFG, vcu->misc + (MTK_VCU_IRQ_STS_OFF - 0x25000));
	writel(st & ~MTK_VCU_IRQ_CLR, vcu->misc + (MTK_VCU_IRQ_STS_OFF - 0x25000));
	spin_lock_irqsave(&vcu->irq_lock, flags);
	vcu->frame_done = false;
	spin_unlock_irqrestore(&vcu->irq_lock, flags);
}
EXPORT_SYMBOL_GPL(mtk_vcu_kclear_irq);

int mtk_vcu_kensure_power(struct mtk_vcu *vcu)
{
	int ret;

	mutex_lock(&vcu->lock);
	if (vcu->need_reinit)
		mtk_vcu_reinit(vcu);
	else
		ret = mtk_vcu_power_on(vcu);
	mutex_unlock(&vcu->lock);
	return vcu->powered ? 0 : -EIO;
}
EXPORT_SYMBOL_GPL(mtk_vcu_kensure_power);

int mtk_vcu_kreset(struct mtk_vcu *vcu)
{
	if (!vcu)
		return -EINVAL;
	mutex_lock(&vcu->lock);
	mtk_vcu_reinit(vcu);
	mutex_unlock(&vcu->lock);
	return vcu->powered ? 0 : -EIO;
}
EXPORT_SYMBOL_GPL(mtk_vcu_kreset);

int mtk_vcu_ext_register(struct mtk_vcu *vcu, struct sg_table *sgt,
			 u32 size, u64 *iova_out)
{
	struct mtk_vcu_ext *e;
	struct scatterlist *sg;
	struct page *page;
	int i, j, count = 0, npages;
	u64 iova;
	size_t total = 0;

	if (!vcu || !sgt || !sgt->sgl || !size)
		return -EINVAL;
	size = PAGE_SIZE * ((size + PAGE_SIZE - 1) >> PAGE_SHIFT);
	npages = size >> PAGE_SHIFT;
	e = kzalloc(sizeof(*e), GFP_KERNEL);
	if (!e)
		return -ENOMEM;
	e->pages = kmalloc_array(npages, sizeof(*e->pages), GFP_KERNEL);
	if (!e->pages) {
		kfree(e);
		return -ENOMEM;
	}
	iova = sg_dma_address(sgt->sgl);
	for_each_sg(sgt->sgl, sg, sgt->orig_nents, i) {
		unsigned int len = sg->length;

		if (!len)
			continue;
		page = sg_page(sg);
		if (!page)
			goto err;
		if (sg->offset)
			goto err;
		for (j = 0; j < len; j += PAGE_SIZE) {
			if (count >= npages || (len - j) < PAGE_SIZE)
				goto err;
			e->pages[count] = pfn_to_page(page_to_pfn(page) + (j >> PAGE_SHIFT));
			get_page(e->pages[count]);
			count++;
		}
		total += len;
	}
	if (count != npages || total != size)
		goto err;
	e->iova = iova;
	e->size = size;
	e->npages = npages;
	mutex_lock(&vcu->lock);
	list_add_tail(&e->node, &vcu->ext_list);
	mutex_unlock(&vcu->lock);
	*iova_out = iova;
	return 0;
err:
	for (i = 0; i < count; i++)
		put_page(e->pages[i]);
	kfree(e->pages);
	kfree(e);
	return -EINVAL;
}
EXPORT_SYMBOL_GPL(mtk_vcu_ext_register);

void mtk_vcu_ext_unregister(struct mtk_vcu *vcu, u64 iova)
{
	struct mtk_vcu_ext *e, *found = NULL;
	bool free = false;

	if (!vcu || !iova)
		return;
	mutex_lock(&vcu->lock);
	list_for_each_entry(e, &vcu->ext_list, node) {
		if (e->iova == iova) {
			found = e;
			list_del_init(&e->node);
			break;
		}
	}
	if (found) {
		if (!found->map_count)
			free = true;
		else
			found->dead = true;
	}
	mutex_unlock(&vcu->lock);
	if (free)
		mtk_vcu_ext_free(found);
}
EXPORT_SYMBOL_GPL(mtk_vcu_ext_unregister);

static const struct of_device_id mtk_vcu_of_match[] = {
	{ .compatible = "mediatek,mt6789-vcu" },
	{ .compatible = "x676b,vcu-dma" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_vcu_of_match);

static struct platform_driver mtk_vcu_driver = {
	.probe = mtk_vcu_probe,
	.remove = mtk_vcu_remove,
	.driver = {
		.name = "mtk-vcu",
		.of_match_table = mtk_vcu_of_match,
	},
};
static struct platform_device *mtk_vcu_fallback_pdev;

static int __init mtk_vcu_init(void)
{
	struct device_node *np;
	int ret;

	ret = platform_driver_register(&mtk_vcu_driver);
	if (ret)
		return ret;
	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6789-vcu");
	if (!np)
		np = of_find_compatible_node(NULL, NULL, "x676b,vcu-dma");
	if (np) {
		of_node_put(np);
		return 0;
	}
	mtk_vcu_fallback_pdev = platform_device_register_simple("mtk-vcu", -1,
								NULL, 0);
	if (IS_ERR(mtk_vcu_fallback_pdev)) {
		ret = PTR_ERR(mtk_vcu_fallback_pdev);
		mtk_vcu_fallback_pdev = NULL;
		platform_driver_unregister(&mtk_vcu_driver);
		return ret;
	}
	return 0;
}

static void __exit mtk_vcu_exit(void)
{
	if (mtk_vcu_fallback_pdev) {
		platform_device_unregister(mtk_vcu_fallback_pdev);
		mtk_vcu_fallback_pdev = NULL;
	}
	platform_driver_unregister(&mtk_vcu_driver);
}

module_init(mtk_vcu_init);
module_exit(mtk_vcu_exit);

MODULE_DESCRIPTION("MT6789 VCU/VDEC kernelspace driver");
MODULE_LICENSE("GPL");
