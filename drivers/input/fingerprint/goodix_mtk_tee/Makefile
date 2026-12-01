goodix_mtk_tee-y += gf_spi_tee.o

ifeq ($(CONFIG_FINGERPRINT_GOODIX_MTK_TEE_TEEI_TA),y)
TEEI_DIR := $(srctree)/drivers/tee/teei/$(subst ",,$(CONFIG_MICROTRUST_TEE_VERSION))
ccflags-y += -I$(TEEI_DIR)/common/include -I$(TEEI_DIR)/tz_driver/include
endif

obj-$(CONFIG_FINGERPRINT_GOODIX_MTK_TEE) += goodix_mtk_tee.o
