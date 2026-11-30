# SPDX-License-Identifier: GPL-2.0
#
# Xiaomi Redmi 6 (cereus) camera board.
#
# The parent Makefile builds this directory instead of the platform
# camera_hw/ because camera_hw/ exists here. Build the board power table
# and the sensor drivers of this directory that CUSTOM_KERNEL_IMGSENSOR
# selects.

IMGSENSOR_PROJECT_PATH := $(srctree)/$(src)

obj-y += camera_hw/

define FILTER_PROJECT_DRV
ifneq ($(wildcard $(IMGSENSOR_PROJECT_PATH)/$(1)),)
project_drv += $(1)/
endif
endef

$(foreach drv,$(subst $\",,$(CONFIG_CUSTOM_KERNEL_IMGSENSOR)),$(eval $(call FILTER_PROJECT_DRV,$(drv))))

obj-y += $(project_drv)
