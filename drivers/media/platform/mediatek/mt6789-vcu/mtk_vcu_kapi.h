/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Kernel-internal API exported by mtk_vcu.ko for the V4L2 M2M frontend.
 * The userspace /dev/vcu vendor ABI and /dev/mtk-vcu remain unchanged.
 */
#ifndef _MTK_VCU_KAPI_H
#define _MTK_VCU_KAPI_H

#include <linux/types.h>
#include "mtk_vcu_uapi.h"

struct mtk_vcu;
struct sg_table;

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
void mtk_vcu_kclear_irq(struct mtk_vcu *vcu);
int mtk_vcu_ext_register(struct mtk_vcu *vcu, struct sg_table *sgt,
			 u32 size, u64 *iova_out);
void mtk_vcu_ext_unregister(struct mtk_vcu *vcu, u64 iova);

#endif /* _MTK_VCU_KAPI_H */
