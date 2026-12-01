// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#include "kd_imgsensor.h"
#include "imgsensor_sensor_list.h"

/* Add Sensor Init function here
 * Note:
 * 1. Add by the resolution from ""large to small"", due to large sensor
 *    will be possible to be main sensor.
 *    This can avoid I2C error during searching sensor.
 * 2. This should be the same as
 *     mediatek\custom\common\hal\imgsensor\src\sensorlist.cpp
 */
struct IMGSENSOR_INIT_FUNC_LIST kdSensorList[MAX_NUM_OF_SUPPORT_SENSOR] = {
	/*
	 * Xiaomi Redmi 6 (cereus): its camera HAL addresses the sensors by
	 * their index in this list, so keep them first and in this order.
	 */
#if defined(CEREUS_OV12A10_OFILM_MIPI_RAW)
	{CEREUS_OV12A10_OFILM_SENSOR_ID,
	SENSOR_DRVNAME_CEREUS_OV12A10_OFILM_MIPI_RAW,
	CEREUS_OV12A10_OFILM_MIPI_RAW_SensorInit},
#endif
#if defined(CACTUS_S5K5E8YX_OFILM_MIPI_RAW)
	{CACTUS_S5K5E8YX_OFILM_SENSOR_ID,
	SENSOR_DRVNAME_CACTUS_S5K5E8YX_OFILM_MIPI_RAW,
	CACTUS_S5K5E8YX_OFILM_MIPI_RAW_SensorInit},
#endif
#if defined(CEREUS_S5K5E8YXAUX_MIPI_RAW)
	{CEREUS_S5K5E8YXAUX_SENSOR_ID,
	SENSOR_DRVNAME_CEREUS_S5K5E8YXAUX_MIPI_RAW,
	CEREUS_S5K5E8YXAUX_MIPI_RAW_SensorInit},
#endif
#if defined(S5K4H7_MIPI_RAW)
	{S5K4H7_SENSOR_ID,
	SENSOR_DRVNAME_S5K4H7_MIPI_RAW,
	S5K4H7_MIPI_RAW_SensorInit},
#endif
#if defined(S5K4H7SUB_MIPI_RAW)
	{S5K4H7SUB_SENSOR_ID,
	SENSOR_DRVNAME_S5K4H7SUB_MIPI_RAW,
	S5K4H7SUB_MIPI_RAW_SensorInit},
#endif
	/*  ADD sensor driver before this line */
	{0, {0}, NULL}, /* end of list */
};
/* e_add new sensor driver here */

