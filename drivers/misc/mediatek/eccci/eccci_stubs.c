// SPDX-License-Identifier: GPL-2.0
/*
 * Platform glue that the stock tree provides from other vendor subsystems
 * (AEE/dump, SPM sleep state, display callbacks).  None of these sits on the
 * HS1/HS2/RPC bootstrap path.  The real port_net/ccmni/udc/dump code is built,
 * so those previously stubbed symbols are gone from here.
 */
#include <linux/kernel.h>
#include <linux/types.h>
#include <linux/skbuff.h>

int mrdump_mini_add_extra_file(unsigned long vaddr, unsigned long paddr,
			       unsigned long size, const char *name)
{
	return 0;
}

unsigned int mt_irq_get_pending(unsigned int irq)
{
	return 0;
}

bool spm_is_md1_sleep(void)
{
	return false;
}

void mtk_disp_mipi_ccci_callback(unsigned int p0, unsigned int p1) { }
void mtk_disp_osc_ccci_callback(unsigned int p0, unsigned int p1) { }
