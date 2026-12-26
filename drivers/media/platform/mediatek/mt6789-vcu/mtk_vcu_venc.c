// SPDX-License-Identifier: GPL-2.0-only
/*
 * mtk_vcu_venc - MT6789 VENC (H.264/HEVC encoder) bring-up driver.
 *
 * Stage 1: bind the VENC platform device, power up the VENC power domain
 * and clocks, hold the shared IOMMU runtime-active (TLB flush quirk), and
 * read the VENC register windows.
 *
 * Stage 3: expose /dev/venc_h264 misc device calling the direct in-kernel
 * mtk_venc_h264_encode_frame() backend (no v3avpud / no /dev/vcu).
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/scatterlist.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>

#include "mtk_vcu_venc_h264.h"
#include "mtk_vcu_venc_h264_rc.h"

#define VENC_TEST_W		640
#define VENC_TEST_H		480
#define VENC_TEST_YSZ		(VENC_TEST_W * VENC_TEST_H)
#define VENC_TEST_CSZ		(VENC_TEST_YSZ / 2)
#define VENC_TEST_FSZ		(VENC_TEST_YSZ + VENC_TEST_CSZ)
#define VENC_TEST_BS_SZ		(2 * 1024 * 1024)
#define VENC_TEST_MV_SZ		(64 * 1024)
#define VENC_TEST_WORK1_SZ	32960	/* rRCCode (H.264 RCPU rate-control code) */
#define VENC_TEST_WORK2_SZ	2176	/* rRCInfo */
/* UFO/alignment overhead: v3a uses 472960 for 640x480 Y and 153728 for C. */
#define VENC_TEST_REC_Y_SZ	(512 * 1024)
#define VENC_TEST_REC_C_SZ	(256 * 1024)

struct mtk_venc_buf {
	void *va;
	dma_addr_t da;
	size_t size;
	struct page **pages;
	unsigned int npages;
	unsigned int map_nents;
	struct sg_table sgt;
};

struct mtk_venc {
	struct device *dev;
	struct device *dma_dev;
	void __iomem *base;
	void __iomem *c1;
	struct clk *clk;
	struct device *iommu_pm_dev;
	struct device *larb_dev;
	struct clk *larb_apb;
	struct clk *larb_smi;
	struct miscdevice mdev;
	struct mutex lock;
	struct mutex hw_lock;
	struct mtk_venc_buf in;
	struct mtk_venc_buf bs;
	struct mtk_venc_buf rec_y[2];
	struct mtk_venc_buf rec_c[2];
	struct mtk_venc_buf mv[2];
	struct mtk_venc_buf work1;
	struct mtk_venc_buf work2;
	u32 frame_idx;
	u32 last_bytes;
	bool bufs_ready;
};

static struct mtk_venc *g_venc;

void __iomem *mtk_venc_get_base(void);
struct device *mtk_venc_get_dma_dev(void);
void mtk_venc_hw_lock(void);
void mtk_venc_hw_unlock(void);

void __iomem *mtk_venc_get_base(void)
{
	return g_venc ? g_venc->base : NULL;
}
EXPORT_SYMBOL_GPL(mtk_venc_get_base);

struct device *mtk_venc_get_dma_dev(void)
{
	if (!g_venc)
		return NULL;
	return g_venc->dma_dev ? g_venc->dma_dev : g_venc->dev;
}
EXPORT_SYMBOL_GPL(mtk_venc_get_dma_dev);

void mtk_venc_hw_lock(void)
{
	if (g_venc)
		mutex_lock(&g_venc->hw_lock);
}
EXPORT_SYMBOL_GPL(mtk_venc_hw_lock);

void mtk_venc_hw_unlock(void)
{
	if (g_venc)
		mutex_unlock(&g_venc->hw_lock);
}
EXPORT_SYMBOL_GPL(mtk_venc_hw_unlock);

static int venc_alloc_buf(struct device *dev, struct mtk_venc_buf *b, size_t sz)
{
	unsigned int npages = PAGE_ALIGN(sz) >> PAGE_SHIFT;
	struct scatterlist *sg;
	unsigned int i;
	int ret;

	b->pages = kvmalloc_array(npages, sizeof(*b->pages), GFP_KERNEL);
	if (!b->pages)
		return -ENOMEM;
	for (i = 0; i < npages; i++) {
		b->pages[i] = alloc_page(GFP_KERNEL | __GFP_ZERO | __GFP_DMA32);
		if (!b->pages[i]) {
			while (i--)
				__free_page(b->pages[i]);
			kvfree(b->pages);
			b->pages = NULL;
			return -ENOMEM;
		}
	}
	ret = sg_alloc_table_from_pages(&b->sgt, b->pages, npages, 0,
					npages << PAGE_SHIFT, GFP_KERNEL);
	if (ret)
		goto err_pages;
	b->map_nents = dma_map_sg(dev, b->sgt.sgl, b->sgt.orig_nents,
				  DMA_BIDIRECTIONAL);
	if (!b->map_nents) {
		ret = -EIO;
		goto err_sgt;
	}
	b->da = sg_dma_address(b->sgt.sgl);
	{
		dma_addr_t exp = b->da;
		unsigned int total = 0;

		for_each_sg(b->sgt.sgl, sg, b->map_nents, i) {
			if (sg_dma_address(sg) != exp || !sg_dma_len(sg)) {
				dev_err(dev, "non-contiguous sg: exp=%pad got=%pad len=%u\n",
					&exp, &sg_dma_address(sg), sg_dma_len(sg));
				ret = -EINVAL;
				goto err_unmap;
			}
			exp += sg_dma_len(sg);
			total += sg_dma_len(sg);
		}
		if (total != (npages << PAGE_SHIFT)) {
			dev_err(dev, "sg total %u != %u\n", total,
				npages << PAGE_SHIFT);
			ret = -EIO;
			goto err_unmap;
		}
	}
	b->va = vmap(b->pages, npages, VM_MAP, PAGE_KERNEL);
	if (!b->va) {
		ret = -ENOMEM;
		goto err_unmap;
	}
	b->npages = npages;
	b->size = npages << PAGE_SHIFT;
	return 0;

err_unmap:
	/* dma_unmap_sg() takes the original nents, not the mapped count */
	dma_unmap_sg(dev, b->sgt.sgl, b->sgt.orig_nents, DMA_BIDIRECTIONAL);
err_sgt:
	sg_free_table(&b->sgt);
err_pages:
	for (i = 0; i < npages; i++)
		__free_page(b->pages[i]);
	kvfree(b->pages);
	b->pages = NULL;
	return ret;
}

static void venc_free_buf(struct device *dev, struct mtk_venc_buf *b)
{
	unsigned int i;

	if (!b->pages)
		return;
	if (b->va)
		vunmap(b->va);
	dma_unmap_sg(dev, b->sgt.sgl, b->sgt.orig_nents, DMA_BIDIRECTIONAL);
	sg_free_table(&b->sgt);
	for (i = 0; i < b->npages; i++)
		__free_page(b->pages[i]);
	kvfree(b->pages);
	memset(b, 0, sizeof(*b));
}

static int venc_ensure_bufs(struct mtk_venc *v)
{
	struct device *d = v->dma_dev ? v->dma_dev : v->dev;
	int ret, i;

	if (v->bufs_ready)
		return 0;

	ret = venc_alloc_buf(d, &v->in, PAGE_ALIGN(VENC_TEST_FSZ));
	if (ret)
		goto err;
	ret = venc_alloc_buf(d, &v->bs, VENC_TEST_BS_SZ);
	if (ret)
		goto err;
	for (i = 0; i < 2; i++) {
		ret = venc_alloc_buf(d, &v->rec_y[i], VENC_TEST_REC_Y_SZ);
		if (ret)
			goto err;
		ret = venc_alloc_buf(d, &v->rec_c[i], VENC_TEST_REC_C_SZ);
		if (ret)
			goto err;
		ret = venc_alloc_buf(d, &v->mv[i], VENC_TEST_MV_SZ);
		if (ret)
			goto err;
	}
	ret = venc_alloc_buf(d, &v->work1, VENC_TEST_WORK1_SZ);
	if (ret)
		goto err;
	ret = venc_alloc_buf(d, &v->work2, VENC_TEST_WORK2_SZ);
	if (ret)
		goto err;

	/* rRCCode must contain the H.264 RCPU rate-control code before encode;
	 * rRCInfo (work2) must start zero.  Clean both to the device.
	 *
	 * iommu_dma_map_sg() preserves the original sg entries (page, offset,
	 * length) and only collapses the DMA view into map_nents; the cache
	 * sync helpers need orig_nents so every page is cleaned/invalidated.
	 */
	memcpy(v->work1.va, venc_h264_rc_code_aq, sizeof(venc_h264_rc_code_aq));
	dma_sync_sg_for_device(d, v->work1.sgt.sgl, v->work1.sgt.orig_nents,
			       DMA_TO_DEVICE);
	dma_sync_sg_for_device(d, v->work2.sgt.sgl, v->work2.sgt.orig_nents,
			       DMA_TO_DEVICE);
	v->bufs_ready = true;
	return 0;
err:
	venc_free_buf(d, &v->work2);
	venc_free_buf(d, &v->work1);
	for (i = 0; i < 2; i++) {
		venc_free_buf(d, &v->mv[i]);
		venc_free_buf(d, &v->rec_c[i]);
		venc_free_buf(d, &v->rec_y[i]);
	}
	venc_free_buf(d, &v->bs);
	venc_free_buf(d, &v->in);
	return ret;
}

static void venc_release_bufs(struct mtk_venc *v)
{
	struct device *d = v->dma_dev ? v->dma_dev : v->dev;
	int i;

	if (!v->bufs_ready)
		return;
	venc_free_buf(d, &v->work2);
	venc_free_buf(d, &v->work1);
	for (i = 0; i < 2; i++) {
		venc_free_buf(d, &v->mv[i]);
		venc_free_buf(d, &v->rec_c[i]);
		venc_free_buf(d, &v->rec_y[i]);
	}
	venc_free_buf(d, &v->bs);
	venc_free_buf(d, &v->in);
	v->bufs_ready = false;
}

static int venc_fops_open(struct inode *inode, struct file *file)
{
	if (!g_venc)
		return -ENODEV;
	mutex_lock(&g_venc->lock);
	g_venc->frame_idx = 0;
	g_venc->last_bytes = 0;
	mutex_unlock(&g_venc->lock);
	file->private_data = g_venc;
	return 0;
}

static ssize_t venc_fops_write(struct file *file, const char __user *buf,
			       size_t count, loff_t *ppos)
{
	struct mtk_venc *v = file->private_data;
	struct mtk_venc_h264_frame f = {};
	int ret;

	if (count < VENC_TEST_FSZ)
		return -EINVAL;

	mutex_lock(&v->lock);
	ret = venc_ensure_bufs(v);
	if (ret) {
		mutex_unlock(&v->lock);
		return ret;
	}
	if (copy_from_user(v->in.va, buf, VENC_TEST_FSZ)) {
		mutex_unlock(&v->lock);
		return -EFAULT;
	}
	memset(v->bs.va, 0, min_t(size_t, VENC_TEST_BS_SZ, 65536));
	dma_sync_sg_for_device(v->dma_dev ? v->dma_dev : v->dev,
			       v->in.sgt.sgl, v->in.sgt.orig_nents,
			       DMA_TO_DEVICE);
	dma_sync_sg_for_device(v->dma_dev ? v->dma_dev : v->dev,
			       v->bs.sgt.sgl, v->bs.sgt.orig_nents,
			       DMA_BIDIRECTIONAL);

	f.width = VENC_TEST_W;
	f.height = VENC_TEST_H;
	f.is_idr = (v->frame_idx == 0);
	f.slot = v->frame_idx & 1;
	f.bitrate = 2000000;
	f.gop_size = 1;
	f.fps = 30;
	f.level_idc = 30;
	f.y_iova = v->in.da;
	f.uv_iova = v->in.da + VENC_TEST_YSZ;
	f.bs_iova = v->bs.da;
	f.bs_size = v->bs.size;
	f.rec_y[0] = v->rec_y[0].da;
	f.rec_y[1] = v->rec_y[1].da;
	f.rec_c[0] = v->rec_c[0].da;
	f.rec_c[1] = v->rec_c[1].da;
	f.mv[0] = v->mv[0].da;
	f.mv[1] = v->mv[1].da;
	f.work1 = v->work1.da;
	f.work2 = v->work2.da;

	mtk_venc_hw_lock();
	ret = mtk_venc_h264_encode_frame(v->base, &f);
	mtk_venc_hw_unlock();
	dma_sync_sg_for_cpu(v->dma_dev ? v->dma_dev : v->dev,
			    v->bs.sgt.sgl, v->bs.sgt.orig_nents,
			    DMA_FROM_DEVICE);
	dev_info(v->dev, "direct h264 ret=%d out=%u bs0..15=%*ph\n",
		 ret, f.out_bytes, 16, v->bs.va);
	if (ret) {
		dev_err(v->dev, "direct h264 encode frame %u failed: %d\n",
			v->frame_idx, ret);
		mutex_unlock(&v->lock);
		return ret;
	}
	v->last_bytes = f.out_bytes;
	v->frame_idx++;
	mutex_unlock(&v->lock);
	return VENC_TEST_FSZ;
}

static ssize_t venc_fops_read(struct file *file, char __user *buf,
			      size_t count, loff_t *ppos)
{
	struct mtk_venc *v = file->private_data;
	size_t n;

	mutex_lock(&v->lock);
	n = min_t(size_t, count, v->last_bytes);
	if (n && copy_to_user(buf, v->bs.va, n)) {
		mutex_unlock(&v->lock);
		return -EFAULT;
	}
	mutex_unlock(&v->lock);
	return n;
}

static const struct file_operations venc_fops = {
	.owner = THIS_MODULE,
	.open = venc_fops_open,
	.write = venc_fops_write,
	.read = venc_fops_read,
};

static int mtk_venc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_venc *v;
	struct device_node *inp;
	struct platform_device *ipdev;
	int ret;

	v = devm_kzalloc(dev, sizeof(*v), GFP_KERNEL);
	if (!v)
		return -ENOMEM;
	v->dev = dev;
	mutex_init(&v->lock);
	mutex_init(&v->hw_lock);

	v->base = devm_platform_ioremap_resource_byname(pdev, "VENC_SYS");
	if (IS_ERR(v->base))
		return dev_err_probe(dev, PTR_ERR(v->base), "map VENC_SYS\n");
	v->c1 = devm_platform_ioremap_resource_byname(pdev, "VENC_C1_SYS");
	if (IS_ERR(v->c1))
		return dev_err_probe(dev, PTR_ERR(v->c1), "map VENC_C1_SYS\n");

	v->clk = devm_clk_get(dev, "venc");
	if (IS_ERR(v->clk))
		return dev_err_probe(dev, PTR_ERR(v->clk), "get venc clk\n");

	/* Keep shared IOMMU runtime-active so unmap/map TLB flushes run. */
	inp = of_parse_phandle(dev->of_node, "iommus", 0);
	ipdev = inp ? of_find_device_by_node(inp) : NULL;
	of_node_put(inp);
	if (ipdev) {
		ret = pm_runtime_get_sync(&ipdev->dev);
		if (ret < 0) {
			dev_warn(dev, "IOMMU runtime PM get failed %d\n", ret);
			put_device(&ipdev->dev);
		} else {
			v->iommu_pm_dev = &ipdev->dev;
		}
	} else {
		dev_warn(dev, "IOMMU device not found for runtime PM\n");
	}

	pm_runtime_enable(dev);
	ret = pm_runtime_resume_and_get(dev);
	if (ret) {
		dev_err(dev, "power domain resume failed %d\n", ret);
		pm_runtime_disable(dev);
		return ret;
	}
	ret = clk_prepare_enable(v->clk);
	if (ret) {
		dev_err(dev, "clk enable failed %d\n", ret);
		pm_runtime_put_sync(dev);
		pm_runtime_disable(dev);
		return ret;
	}

	/* Force-enable all VEN1 clock gates (LARB/VENC/JPGENC/GALS) via set_ofs=0x4. */
	{
		void __iomem *gcon = ioremap(0x17000000, 0x1000);

		if (gcon) {
			writel(0x10000111, gcon + 0x4);
			dev_info(dev, "venc_gcon sta=%#x\n", readl(gcon + 0x0));
			iounmap(gcon);
		}
	}

	/* Power/clock up LARB7 (17010000.smi) and enable IOMMU (F_MMU_EN) ports 0..12. */
	v->larb_dev = bus_find_device_by_name(&platform_bus_type, NULL, "17010000.smi");
	if (v->larb_dev) {
		v->larb_apb = clk_get(v->larb_dev, "apb");
		if (!IS_ERR(v->larb_apb))
			clk_prepare_enable(v->larb_apb);
		else
			v->larb_apb = NULL;
		v->larb_smi = clk_get(v->larb_dev, "smi");
		if (!IS_ERR(v->larb_smi))
			clk_prepare_enable(v->larb_smi);
		else
			v->larb_smi = NULL;
		pm_runtime_get_sync(v->larb_dev);
	}
	{
		void __iomem *larb7 = ioremap(0x17010000, 0x1000);
		u32 val = iommu_get_domain_for_dev(dev) ? 0x1 : 0x0;
		int i;

		if (larb7) {
			for (i = 0; i < 13; i++)
				writel(val, larb7 + 0x380 + i * 4);
			iounmap(larb7);
			dev_info(dev, "LARB7 NON_SEC_CON ports 0..12 = %#x\n", val);
		}
	}

	v->mdev.minor = MISC_DYNAMIC_MINOR;
	v->mdev.name = "venc_h264";
	v->mdev.fops = &venc_fops;
	ret = misc_register(&v->mdev);
	if (ret) {
		dev_err(dev, "misc_register failed %d\n", ret);
		if (v->larb_dev) {
		pm_runtime_put_sync(v->larb_dev);
		if (v->larb_smi) {
			clk_disable_unprepare(v->larb_smi);
			clk_put(v->larb_smi);
		}
		if (v->larb_apb) {
			clk_disable_unprepare(v->larb_apb);
			clk_put(v->larb_apb);
		}
		put_device(v->larb_dev);
		v->larb_dev = NULL;
	}
	clk_disable_unprepare(v->clk);
		pm_runtime_put_sync(dev);
		pm_runtime_disable(dev);
		return ret;
	}

	v->dma_dev = bus_find_device_by_name(&platform_bus_type, NULL, "vcu-dma");
	dev_info(dev, "VENC dma_dev=%s iommu=%p\n",
		 v->dma_dev ? dev_name(v->dma_dev) : "self",
		 v->dma_dev ? iommu_get_domain_for_dev(v->dma_dev) : iommu_get_domain_for_dev(dev));

	g_venc = v;
	platform_set_drvdata(pdev, v);
	dev_info(dev, "VENC ready (/dev/venc_h264): clk=%lu Hz iommu=%p base=%#x/%#x/%#x/%#x\n",
		 clk_get_rate(v->clk),
		 iommu_get_domain_for_dev(dev),
		 readl(v->base + 0x00), readl(v->base + 0x04),
		 readl(v->base + 0x08), readl(v->base + 0x0c));
	return 0;
}

static void mtk_venc_remove(struct platform_device *pdev)
{
	struct mtk_venc *v = platform_get_drvdata(pdev);

	g_venc = NULL;
	misc_deregister(&v->mdev);
	venc_release_bufs(v);
	if (v->dma_dev) {
		put_device(v->dma_dev);
		v->dma_dev = NULL;
	}
	if (v->larb_dev) {
		pm_runtime_put_sync(v->larb_dev);
		if (v->larb_smi) {
			clk_disable_unprepare(v->larb_smi);
			clk_put(v->larb_smi);
		}
		if (v->larb_apb) {
			clk_disable_unprepare(v->larb_apb);
			clk_put(v->larb_apb);
		}
		put_device(v->larb_dev);
		v->larb_dev = NULL;
	}
	clk_disable_unprepare(v->clk);
	pm_runtime_put_sync(v->dev);
	pm_runtime_disable(v->dev);
	if (v->iommu_pm_dev) {
		pm_runtime_put_sync(v->iommu_pm_dev);
		put_device(v->iommu_pm_dev);
		v->iommu_pm_dev = NULL;
	}
}

static const struct of_device_id mtk_venc_of_match[] = {
	{ .compatible = "mediatek,mt6789-vcodec-enc" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_venc_of_match);

static struct platform_driver mtk_venc_driver = {
	.probe = mtk_venc_probe,
	.remove = mtk_venc_remove,
	.driver = {
		.name = "mtk-vcu-venc",
		.of_match_table = mtk_venc_of_match,
	},
};
module_platform_driver(mtk_venc_driver);

MODULE_DESCRIPTION("MT6789 VENC direct H.264 encoder (/dev/venc_h264)");
MODULE_LICENSE("GPL");
