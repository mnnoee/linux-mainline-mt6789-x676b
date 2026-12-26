# SPDX-License-Identifier: GPL-2.0
# MediaTek vendor ECCCI/CCIF stack (ported from the vendor 5.10 tree).
# The vendor tree splits this into modules; here it is built in, one object
# per source file, so the bootstrap (HS1) works before any module loader.
ccflags-y += -I$(srctree)/drivers/misc/mediatek/eccci
ccflags-y += -I$(srctree)/drivers/misc/mediatek/eccci/inc
ccflags-y += -I$(srctree)/drivers/misc/mediatek/eccci/port
ccflags-y += -I$(srctree)/drivers/misc/mediatek/eccci/platform
ccflags-y += -I$(srctree)/drivers/misc/mediatek/eccci/hif
ccflags-y += -I$(srctree)/drivers/misc/mediatek/eccci/fsm
ccflags-y += -I$(srctree)/drivers/misc/mediatek/eccci/udc
ccflags-y += -I$(srctree)/drivers/misc/mediatek/eccci/udc/udc_lib_inc
ccflags-y += -I$(srctree)/drivers/misc/mediatek/ccci_util
ccflags-y += -I$(srctree)/drivers/misc/mediatek/ccmni
ccflags-y += -I$(srctree)/drivers/misc/mediatek/include
ccflags-y += -I$(srctree)/drivers/misc/mediatek/include/mt-plat
ccflags-y += -include $(srctree)/drivers/misc/mediatek/eccci/eccci_compat.h

obj-$(CONFIG_MTK_ECCCI_DRIVER) += ccci_core.o ccci_modem.o ccci_bm.o ccci_rtc.o \
	ccci_md_clk.o ccci_auxadc.o modem_sys1.o
obj-$(CONFIG_MTK_ECCCI_DRIVER) += hif/ccci_hif.o hif/ccci_ringbuf.o \
	hif/ccci_hif_ccif.o
obj-$(CONFIG_MTK_ECCCI_DRIVER) += hif/ccci_hif_dpmaif.o hif/ccci_hif_dpmaif_comm.o \
	hif/ccci_hif_dpmaif_v3.o hif/ccci_hif_dpmaif_v1.o hif/dpmaif_drv.o \
	hif/dpmaif_drv_v3.o hif/dpmaif_drv_v1.o hif/dpmaif_bat.o hif/dpmaif_bat_v3.o \
	hif/dpmaif_debug.o hif/net_speed.o hif/net_pool.o hif/md_spd_dvfs_method.o \
	hif/md_spd_dvfs_fn.o
obj-$(CONFIG_MTK_ECCCI_DRIVER) += fsm/ccci_fsm.o fsm/ccci_fsm_ioctl.o \
	fsm/ccci_fsm_monitor.o fsm/ccci_fsm_poller.o fsm/ccci_fsm_ee.o \
	fsm/ccci_fsm_sys.o fsm/mdee_dumper_v1.o fsm/mdee_dumper_v2.o \
	fsm/mdee_dumper_v3.o fsm/mdee_dumper_v5.o
obj-$(CONFIG_MTK_ECCCI_DRIVER) += port/port_cfg.o port/port_char.o \
	port/port_tty.o port/port_ctlmsg.o port/port_udc.o port/port_ipc.o \
	port/port_net.o port/port_poller.o port/port_proxy.o port/port_rpc.o \
	port/port_smem.o port/port_sysmsg.o port/ccci_swtp.o
obj-$(CONFIG_MTK_ECCCI_DRIVER) += platform/ccci_platform.o \
	platform/ap_md_reg_dump.o platform/md_sys1_platform.o
obj-$(CONFIG_MTK_ECCCI_DRIVER) += udc/udc.o
obj-$(CONFIG_MTK_ECCCI_DRIVER) += eccci_stubs.o md_alive_probe.o
