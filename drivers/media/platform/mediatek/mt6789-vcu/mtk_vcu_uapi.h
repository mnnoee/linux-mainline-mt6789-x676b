/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * UAPI for the kernelspace MT6789 VCU/VDEC character device (/dev/mtk-vcu).
 *
 * The controller side (phase 1: vcu_player / test harness; phase 2: the
 * kernel V4L2 M2M frontend internally) uses MTK_VCU_IOC_* to talk to the
 * v3avpud daemon:
 *   - MTK_VCU_IOC_PUT_MSG  enqueue a kernel->daemon IPI message
 *   - MTK_VCU_IOC_GET_MSG  dequeue a daemon->kernel reply (non-blocking,
 *                          returns -EAGAIN when no reply is queued)
 *   - ALLOC/FREE_BUF       page-array buffers mapped through the VDEC
 *                          IOMMU domain (or CMA/PA fallback), addressed
 *                          by handle + IOVA, never by raw PA from user
 *   - CACHE_FLUSH/INVAL    dc cvac/ivac by handle + offset + size
 *   - SET_CODEC            codec_id accepted for c009 (1 H264, 2 HEVC,
 *                          4 VP8, 5 VP9, 8 MPEG12)
 * The daemon keeps using the vendor /dev/vcu ABI (v3avpud unchanged);
 * the driver exposes the same shared memory window (mmap offset
 * 0x80000000) and VDEC MMIO window (0x16000000) for phase 1.
 */
#ifndef _MTK_VCU_UAPI_H
#define _MTK_VCU_UAPI_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define MTK_VCU_MSG_WORDS 22

/* IPI message, same 0x58-byte layout as the vendor /dev/vcu ABI.
 * For PUT_MSG: w[0] = ipi id (1 = VDEC), w[1] = payload length in bytes,
 * w[2..] = payload words.  GET_MSG returns the daemon's PUT buffer. */
struct mtk_vcu_msg {
	__u32 w[MTK_VCU_MSG_WORDS];
};

/* Allocate a DMA buffer: kernel allocates pages, maps them contiguously
 * through the VDEC IOMMU domain and returns the IOVA + handle.  The
 * buffer is mmap()-able using the IOVA as the file offset (the library
 * does the same via its vendor mmap). */
struct mtk_vcu_buf_req {
	__u64 size;
	__u64 iova;	/* out: contiguous IOVA */
	__u32 handle;	/* out: buffer id for free/cache/slot ioctls */
	__u32 flags;	/* bit0: allocate single pages (no huge pages) */
};

/* Cache maintenance is addressed by buffer handle + offset, never by raw
 * physical/IOVA address from userspace. */
struct mtk_vcu_cache_req {
	__u32 handle;
	__u32 reserved;
	__u64 offset;
	__u64 size;
};

/* Decode slot description (phase 2 / future WAIT_FRAME implementation). */
struct mtk_vcu_frame_req {
	__u32 in_handle;
	__u32 in_offset;
	__u32 in_len;
	__u32 out_handle;
	__u32 out_size;
	__u32 map_size;
	__u32 timestamp_lo;
	__u32 timestamp_hi;
	__u64 out_offset;	/* in-plane offset (for planes [1..]) */
};

#define MTK_VCU_IOC_GET_MSG	_IOWR('V', 0x00, struct mtk_vcu_msg)
#define MTK_VCU_IOC_PUT_MSG	_IOW('V', 0x01, struct mtk_vcu_msg)
#define MTK_VCU_IOC_ALLOC_BUF	_IOWR('V', 0x02, struct mtk_vcu_buf_req)
#define MTK_VCU_IOC_FREE_BUF	_IOW('V', 0x03, struct mtk_vcu_buf_req)
#define MTK_VCU_IOC_CACHE_FLUSH	_IOW('V', 0x04, struct mtk_vcu_cache_req)
#define MTK_VCU_IOC_CACHE_INVAL	_IOW('V', 0x05, struct mtk_vcu_cache_req)
#define MTK_VCU_IOC_SET_CODEC	_IOW('V', 0x06, __u32)
#define MTK_VCU_IOC_WAIT_FRAME	_IOWR('V', 0x07, struct mtk_vcu_frame_req)
#define MTK_VCU_IOC_LOG_GET	_IOWR('V', 0x08, char[0x404])
#define MTK_VCU_IOC_LOG_SET	_IOW('V', 0x09, char[0x404])

#endif /* _MTK_VCU_UAPI_H */
