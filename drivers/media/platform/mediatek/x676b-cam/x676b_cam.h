/* SPDX-License-Identifier: GPL-2.0 */
/*
 * X676B (MT6789) camera capture: SENINF + MIPI CSI-2 RX + CAMSV.
 */
#ifndef __X676B_CAM_H__
#define __X676B_CAM_H__

#include <linux/clk.h>
#include <linux/io-pgtable.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/videodev2.h>
#include <media/media-device.h>
#include <media/v4l2-async.h>
#include <media/v4l2-device.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-v4l2.h>

#define XCAM_MAX_CSI_PORTS	3
#define XCAM_MAX_SENINF		6

/* CAMSV IMGO DMA requires 8-byte aligned line stride and XSIZE+1. */
static inline u32 xcam_raw10_stride(u32 width)
{
	return ALIGN(DIV_ROUND_UP(width * 10, 8), 8);
}

/**
 * struct xcam_port - one CSI-2 input of the receiver
 * @csi_port: physical CSI port (0..2) == sink pad index
 * @seninf_id: SENINF instance that samples this port (0..5)
 * @mux: SENINF mux (FIFO) number that the instance feeds (0..7)
 * @cam_mux: CAM_MUX output that carries the mux to CAMSV (0..11)
 * @camsv_id: CAMSV instance used for the DMA (0..7)
 * @lanes: number of MIPI data lanes
 */
struct xcam_port {
	unsigned int csi_port;
	unsigned int seninf_id;
	unsigned int mux;
	unsigned int cam_mux;
	unsigned int camsv_id;
	unsigned int lanes;

	u32 code;
	u32 width;
	u32 height;
	u32 interval_num;
	u32 interval_den;

	struct v4l2_subdev *sensor;
	bool streaming;
};

/**
 * struct xcam_dev - the MT6789 camera capture device
 */
struct xcam_dev {
	struct device *dev;
	struct v4l2_device v4l2_dev;
	struct media_device mdev;
	struct v4l2_async_notifier notifier;
	struct v4l2_subdev sd;
	struct media_pad pads[XCAM_MAX_CSI_PORTS + 1];

	struct video_device vdev;
	struct media_pad vdev_pad;
	struct vb2_queue queue;
	struct mutex lock;

	void __iomem *seninf_top;
	void __iomem *seninf[XCAM_MAX_SENINF];
	void __iomem *mipi_rx;
	void __iomem *camsv;
	void __iomem *larb0;
	void __iomem *larb13;
	void __iomem *larb14;
	void __iomem *camsys;
	void __iomem *smicam0;
	void __iomem *smicam1;
	void __iomem *smidisp;
	void __iomem *iommu;
	void __iomem *iommu2;
	void __iomem *mmsys;

	struct clk_bulk_data *clks;
	int num_clks;

	/* Minimal disp_iommu bank2 setup (legacy fallback, no DT iommus). */
	struct io_pgtable_ops *iop;
	struct io_pgtable_cfg iop_cfg;
	dma_addr_t iop_daddr;
	size_t iop_size;
	bool has_dt_iommu;
	bool use_dt_iommu;

	/* Optional separate 4 KiB frame-header (FH) DMA buffer. */
	void *fh_cpu;
	dma_addr_t fh_dma;

	/* Optional test buffer allocated with dma_alloc_coherent. */
	void *test_cpu;
	dma_addr_t test_dma;
	size_t test_size;

	int irq;
	struct tasklet_struct done_tasklet;

	struct xcam_port ports[XCAM_MAX_CSI_PORTS];
	struct xcam_port *active;

	/* statistics, exposed through debugfs */
	struct {
		u32 frames;
		u32 pass1_done;
		u32 sof;
		u32 errors;
		u32 overrun;
		u32 timeout;
		u32 last_irq;
		u32 irq_count;
		u32 storm;
	} stats;

	/* vb2 bookkeeping */
	struct list_head buf_queue;
	spinlock_t buf_lock;
	struct vb2_v4l2_buffer *cur_buf;
	bool buf_running;
	bool irq_muted;
	u32 sequence;

	bool powered;
};

int xcam_hw_power_on(struct xcam_dev *cam);
void xcam_hw_power_off(struct xcam_dev *cam);

int xcam_hw_port_config(struct xcam_dev *cam, struct xcam_port *port);
void xcam_hw_port_disable(struct xcam_dev *cam, struct xcam_port *port);

void xcam_hw_camsv_config(struct xcam_dev *cam, struct xcam_port *port,
			  dma_addr_t daddr, u32 stride, u32 height);
void xcam_hw_camsv_start(struct xcam_dev *cam);
void xcam_hw_rcnt_sof(struct xcam_dev *cam);
void xcam_hw_kick(struct xcam_dev *cam);
void xcam_hw_testbuf_stats(struct xcam_dev *cam);
bool xcam_hw_start_before_sensor(void);
void xcam_hw_camsv_stop(struct xcam_dev *cam);
void xcam_hw_camsv_set_addr(struct xcam_dev *cam, dma_addr_t daddr);
void xcam_hw_camsv_fbc_reset(struct xcam_dev *cam);

irqreturn_t xcam_irq(int irq, void *data);
void xcam_dump_regs(struct xcam_dev *cam, const char *tag);
void xcam_hw_dump_error(struct xcam_dev *cam);

#endif /* __X676B_CAM_H__ */
