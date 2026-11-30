# SPDX-License-Identifier: GPL-2.0
#
# The cereus board only differs from the MT6765 reference in its power
# table: build its own imgsensor_cfg_table.c and reuse the platform
# regulator, GPIO and MCLK controls.

IMGSENSOR_PLATFORM_HW := ../../../camera_hw

ccflags-y += -I$(MTK_CUSTOM_PATH)/imgsensor/inc
ccflags-y += -I$(srctree)/$(src)/$(IMGSENSOR_PLATFORM_HW)

obj-y += $(IMGSENSOR_PLATFORM_HW)/regulator/regulator.o
obj-y += $(IMGSENSOR_PLATFORM_HW)/gpio/gpio.o
obj-y += $(IMGSENSOR_PLATFORM_HW)/mclk/mclk.o
obj-y += imgsensor_cfg_table.o
