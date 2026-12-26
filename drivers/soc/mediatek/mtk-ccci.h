/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MTK_CCCI_H
#define _MTK_CCCI_H

#include <linux/types.h>

struct device;
struct mtk_md1;

int mtk_ccci_init(struct device *dev, void __iomem *ccism,
		  void __iomem *ccif_ap);
void mtk_ccci_exit(void);
int mtk_ccci_handle_rings(struct device *dev, void __iomem *ccism,
			  void __iomem *ccif_ap, bool *hs2_done);

#endif
