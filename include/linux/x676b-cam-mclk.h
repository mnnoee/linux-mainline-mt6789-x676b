/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __LINUX_X676B_CAM_MCLK_H
#define __LINUX_X676B_CAM_MCLK_H

int x676b_cam_mclk_select(unsigned int mux);
int x676b_cam_power_on(void);
void x676b_cam_power_off(void);

#endif
