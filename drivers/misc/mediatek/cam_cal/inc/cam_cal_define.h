/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2019 MediaTek Inc.
 */
#ifndef _CAM_CAL_DATA_H
#define _CAM_CAL_DATA_H

#ifdef CONFIG_COMPAT
/* 64 bit */
#include <linux/fs.h>
#include <linux/compat.h>
#endif

struct CAM_CAL_SENSOR_INFO {
	u32 sensor_id;
};

struct stCAM_CAL_INFO_STRUCT {
	u32 u4Offset;
	u32 u4Length;
	u32 sensorID;
	/*
	 * MAIN = 0x01,
	 * SUB  = 0x02,
	 * MAIN_2 = 0x04,
	 * SUB_2 = 0x08,
	 * MAIN_3 = 0x10,
	 */
	u32 deviceID;
	u8 *pu1Params;
};

/*
 * Module calibration data that a sensor driver reads from the module
 * EEPROM while it powers the sensor during the sensor search, and hands
 * to cam_cal with imgSensorSetEepromData() so that CAM_CALIOC_G_READ can
 * serve it after the sensor has been powered off again.
 */
struct stCAM_CAL_DATAINFO_STRUCT {
	u32 sensorID;
	u32 deviceID;		/* MAIN = 0x01, SUB = 0x02, MAIN_2 = 0x04 */
	u32 dataLength;		/* bytes read from address 0 */
	u32 sensorVendorid;	/* module vendor id in bits 31..24 */
	u8 vendorByte[4];	/* [0]: address of the vendor id byte */
	u8 *dataBuffer;		/* allocated by cam_cal, never freed */
};

enum stCAM_CAL_CHECKSUM_ITEM {
	MODULE_ITEM = 0,
	AWB_ITEM,
	SEGMENT_ITEM,
	AF_ITEM,
	LSC_ITEM,
	PDAF_ITEM,
	DUALCAM_ITEM,
	TOTAL_ITEM,
	MAX_ITEM,
};

/*
 * One checked block of the module data: the byte at flagAddress must be
 * validFlag (not checked when flagAddress == startAddress), and the byte
 * at checksumAddress must be (sum of startAddress..endAddress) % 0xff + 1.
 * A table of blocks ends with an entry whose item is MAX_ITEM.
 */
struct stCAM_CAL_CHECKSUM_STRUCT {
	enum stCAM_CAL_CHECKSUM_ITEM item;
	u32 flagAddress;
	u32 startAddress;
	u32 endAddress;
	u32 checksumAddress;
	u8 validFlag;
};

int imgSensorCheckEepromData(struct stCAM_CAL_DATAINFO_STRUCT *pData,
			     struct stCAM_CAL_CHECKSUM_STRUCT *cData);
int imgSensorReadEepromData(struct stCAM_CAL_DATAINFO_STRUCT *pData,
			    struct stCAM_CAL_CHECKSUM_STRUCT *checkData);
int imgSensorSetEepromData(struct stCAM_CAL_DATAINFO_STRUCT *pData);

#ifdef CONFIG_COMPAT

struct COMPAT_stCAM_CAL_INFO_STRUCT {
	u32 u4Offset;
	u32 u4Length;
	u32 sensorID;
	u32 deviceID;
	compat_uptr_t pu1Params;
};
#endif

#endif/*_CAM_CAL_DATA_H*/
